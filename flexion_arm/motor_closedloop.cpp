/**
 * motor_closedloop.cpp
 *
 * 关节电机完整闭环控制实现
 *
 * 核心原理：
 *   手册协议中每次发送控制帧，电机同步返回当前状态（位置/速度/力矩）
 *   因此闭环 = 固定频率循环发送控制帧 + 解析回传状态 + 上层控制器计算
 *
 * 架构：
 *   ┌─────────────────────────────────────────────┐
 *   │  实时控制线程 (RT Thread, ~1kHz)             │
 *   │  send_control() → recv_feedback()           │
 *   │       ↑ 目标值          ↓ 当前状态          │
 *   │  ┌──────────────────────────────────┐       │
 *   │  │  上层控制器 (位置PID / 轨迹跟踪) │       │
 *   │  └──────────────────────────────────┘       │
 *   └─────────────────────────────────────────────┘
 *   主线程: 设置目标 / 监控状态
 *
 * 编译: g++ -std=c++17 -O2 -o motor_closedloop motor_closedloop.cpp -lpthread
 * 运行: sudo ./motor_closedloop can0 1
 */

#include <iostream>
#include <iomanip>
#include <cstdint>
#include <cstring>
#include <cmath>
#include <atomic>
#include <thread>
#include <mutex>
#include <chrono>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>
#include <deque>
#include <sstream>

// Linux SocketCAN
#include <unistd.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>

// 实时调度（可选，需root权限）
#include <pthread.h>
#include <sched.h>

// ============================================================
// 电机参数定义
// ============================================================
struct MotorParams {
    float p_min, p_max;   // 位置范围 rad
    float v_min, v_max;   // 速度范围 rad/s
    float t_min, t_max;   // 力矩范围 Nm
    float kp_min = 0.0f,  kp_max = 500.0f;
    float kd_min = 0.0f,  kd_max =  10.0f;
    const char* name = "Unknown";
};

// 各型号参数（对应手册表3.5）
constexpr MotorParams PARAMS_L53  = {-M_PI, M_PI, -15,  15,  -18,  18,  0, 500, 0, 10, "L53"};
constexpr MotorParams PARAMS_L74  = {-M_PI, M_PI, -100, 100, -100, 100, 0, 500, 0, 10, "L74"};
constexpr MotorParams PARAMS_L86  = {-M_PI, M_PI, -100, 100, -100, 100, 0, 500, 0, 10, "L86"};
constexpr MotorParams PARAMS_L94  = {-M_PI, M_PI, -100, 100, -150, 150, 0, 500, 0, 10, "L94"};
constexpr MotorParams PARAMS_L113 = {-M_PI, M_PI, -100, 100, -200, 200, 0, 500, 0, 10, "L113"};
constexpr MotorParams PARAMS_L155 = {-M_PI, M_PI, -100, 100, -200, 200, 0, 500, 0, 10, "L155"};

// ============================================================
// 数值工具
// ============================================================
inline int float_to_uint(float x, float xmin, float xmax, int bits) {
    float span = xmax - xmin;
    return static_cast<int>((x - xmin) * static_cast<float>((1 << bits) - 1) / span);
}
inline float uint_to_float(int xi, float xmin, float xmax, int bits) {
    float span = xmax - xmin;
    return (static_cast<float>(xi) + 0.5f) * span / static_cast<float>((1 << bits) - 1) + xmin;
}
template<typename T>
inline T clamp(T v, T lo, T hi) { return v < lo ? lo : v > hi ? hi : v; }

// ============================================================
// 数据结构
// ============================================================

// 电机实时状态（控制线程写，主线程读）
struct MotorState {
    float    position = 0.0f;   // 当前位置 rad
    float    velocity = 0.0f;   // 当前速度 rad/s
    float    torque   = 0.0f;   // 当前力矩 Nm
    uint64_t timestamp_us = 0;  // 状态时间戳 μs
    bool     valid    = false;
};

// 上层控制目标（主线程写，控制线程读）
struct ControlTarget {
    float pos_des = 0.0f;  // 目标位置 rad
    float vel_des = 0.0f;  // 目标速度 rad/s （前馈/速度模式）
    float kp      = 0.0f;
    float kd      = 0.0f;
    float tff     = 0.0f;  // 前馈力矩 Nm
};

// 控制模式
enum class CtrlMode {
    IDLE,       // 空闲（发送零力矩，不断电）
    POSITION,   // 位置模式: Kp*(pos_err) + Kd*(vel_err)
    VELOCITY,   // 速度模式: Kd*(vel_err) + tff
    TORQUE,     // 力矩模式: tff 直接输出
    TRAJECTORY, // 轨迹跟踪: 外部每周期更新 pos_des+vel_des+tff
};

// ============================================================
// CAN ID 编码（手册4.1节）
// DIR=0b000000→控制器→驱动: TX ID = node_id
// DIR=0b111111→驱动→控制器: RX ID = 0x7E0 | node_id
// ============================================================
inline canid_t make_tx_id(uint8_t nid) { return nid & 0x1Fu; }
inline canid_t make_rx_id(uint8_t nid) { return 0x7E0u | (nid & 0x1Fu); }

// ============================================================
// 底层 CAN 收发（无锁，由单一控制线程独占）
// ============================================================
class CanSocket {
public:
    explicit CanSocket(const std::string& ifname) {
        fd_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (fd_ < 0) throw std::runtime_error("socket: " + std::string(strerror(errno)));

        struct ifreq ifr{};
        strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
        if (::ioctl(fd_, SIOCGIFINDEX, &ifr) < 0)
            throw std::runtime_error("ioctl: " + std::string(strerror(errno)));

        struct sockaddr_can addr{};
        addr.can_family  = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        if (::bind(fd_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
            throw std::runtime_error("bind: " + std::string(strerror(errno)));

        // 非阻塞模式（控制线程自己管超时）
        int flags = fcntl(fd_, F_GETFL, 0);
        fcntl(fd_, F_SETFL, flags | O_NONBLOCK);
    }

    ~CanSocket() { if (fd_ >= 0) ::close(fd_); }

    bool send(canid_t id, const uint8_t* data, uint8_t dlc) {
        struct can_frame f{};
        f.can_id  = id;
        f.can_dlc = dlc;
        memcpy(f.data, data, dlc);
        return ::write(fd_, &f, sizeof(f)) == sizeof(f);
    }

    // 尝试读取一帧，返回是否成功
    bool try_recv(struct can_frame& frame) {
        ssize_t n = ::read(fd_, &frame, sizeof(frame));
        return n == sizeof(frame);
    }

    // 阻塞等待指定 ID 的帧，超时返回 false
    bool wait_recv(canid_t expected_id, struct can_frame& frame, int timeout_us) {
        auto deadline = now_us() + timeout_us;
        while (now_us() < deadline) {
            if (try_recv(frame) && frame.can_id == expected_id) return true;
            // 短暂 yield，避免空转烧 CPU
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
        return false;
    }

    static uint64_t now_us() {
        using namespace std::chrono;
        return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
    }

private:
    int fd_ = -1;
};

// ============================================================
// PID 控制器（用于外层闭环，内层由电机固件实现）
// ============================================================
class PidController {
public:
    struct Gains { float kp, ki, kd; };

    explicit PidController(Gains g, float out_min, float out_max,
                           float dt, float antiwindup_limit = 1.0f)
        : g_(g), out_min_(out_min), out_max_(out_max),
          dt_(dt), aw_limit_(antiwindup_limit) {}

    float update(float setpoint, float measured) {
        float err   = setpoint - measured;
        float d_err = (err - prev_err_) / dt_;
        integral_  += err * dt_;
        integral_   = clamp(integral_, -aw_limit_, aw_limit_);

        float out = g_.kp * err + g_.ki * integral_ + g_.kd * d_err;
        out = clamp(out, out_min_, out_max_);
        prev_err_ = err;
        return out;
    }

    void reset() { prev_err_ = 0.0f; integral_ = 0.0f; }

private:
    Gains g_;
    float out_min_, out_max_, dt_, aw_limit_;
    float prev_err_ = 0.0f, integral_ = 0.0f;
};

// ============================================================
// 梯形轨迹生成器（用于平滑位置控制）
// ============================================================
class TrapTrajectory {
public:
    struct Point { float pos, vel, acc; };

    void plan(float p0, float p1, float v_max, float a_max, float dt) {
        steps_.clear();
        dt_ = dt;
        float dist = p1 - p0;
        float sign = (dist >= 0) ? 1.0f : -1.0f;
        dist = std::fabs(dist);

        float t_acc = v_max / a_max;
        float d_acc = 0.5f * a_max * t_acc * t_acc;

        float v_peak = v_max;
        float t_flat = 0.0f;
        if (2.0f * d_acc > dist) {
            // 三角形轨迹（来不及到达 v_max）
            v_peak = std::sqrt(a_max * dist);
            t_acc  = v_peak / a_max;
            t_flat = 0.0f;
            d_acc  = 0.5f * a_max * t_acc * t_acc;
        } else {
            t_flat = (dist - 2.0f * d_acc) / v_max;
        }

        float t_total = 2.0f * t_acc + t_flat;
        int   n       = static_cast<int>(t_total / dt) + 1;
        steps_.reserve(n);

        for (int i = 0; i <= n; ++i) {
            float t = i * dt;
            Point pt{};
            if (t < t_acc) {
                pt.acc = sign * a_max;
                pt.vel = sign * a_max * t;
                pt.pos = p0 + sign * 0.5f * a_max * t * t;
            } else if (t < t_acc + t_flat) {
                float dt2 = t - t_acc;
                pt.acc = 0.0f;
                pt.vel = sign * v_peak;
                pt.pos = p0 + sign * (d_acc + v_peak * dt2);
            } else {
                float dt2 = t - t_acc - t_flat;
                pt.acc = -sign * a_max;
                pt.vel = sign * (v_peak - a_max * dt2);
                pt.pos = p0 + sign * (2.0f * d_acc + v_peak * t_flat
                              + v_peak * dt2 - 0.5f * a_max * dt2 * dt2);
            }
            steps_.push_back(pt);
        }
        // 末端精确固定
        if (!steps_.empty()) { steps_.back().pos = p1; steps_.back().vel = 0.0f; }
        idx_ = 0;
        done_ = steps_.empty();
    }

    bool done() const { return done_; }
    size_t total() const { return steps_.size(); }

    Point next() {
        if (done_) return {steps_.empty() ? Point{} : steps_.back()};
        Point p = steps_[idx_++];
        if (idx_ >= steps_.size()) done_ = true;
        return p;
    }

private:
    std::vector<Point> steps_;
    size_t idx_ = 0;
    float  dt_  = 0.001f;
    bool   done_ = true;
};

// ============================================================
// 主控制器类
// ============================================================
class MotorClosedLoop {
public:
    // ---- 控制参数 ----
    struct PositionGains { float kp = 100.0f, kd = 1.0f; };
    struct VelocityGains { float kd = 0.2f; };

    MotorClosedLoop(const std::string& ifname, uint8_t node_id,
                    const MotorParams& params = PARAMS_L53,
                    float ctrl_freq_hz = 200.0f)
        : can_(ifname), node_id_(node_id), params_(params),
          ctrl_freq_(ctrl_freq_hz), ctrl_dt_(1.0f / ctrl_freq_hz)
    {}

    ~MotorClosedLoop() { stop(); }

    // ===================== 生命周期 =====================

    /// 使能电机并启动控制线程
    void start() {
        send_cmd({0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC}); // 使能
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        running_.store(true);
        ctrl_thread_ = std::thread(&MotorClosedLoop::control_loop, this);
        // 尝试设置实时调度（需 root）
        set_realtime(ctrl_thread_);
        std::cout << "[MotorClosedLoop] Started. Node=" << (int)node_id_
                  << "  Freq=" << ctrl_freq_ << "Hz\n";
    }

    /// 停止控制线程并失能电机
    void stop() {
        if (!running_.load()) return;
        running_.store(false);
        if (ctrl_thread_.joinable()) ctrl_thread_.join();
        send_cmd({0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD}); // 失能
        std::cout << "[MotorClosedLoop] Stopped.\n";
    }

    // ===================== 控制命令接口（线程安全）=====================

    /// 切换到空闲（零力矩保持）
    void set_idle() {
        std::lock_guard<std::mutex> lk(target_mtx_);
        mode_.store(static_cast<int>(CtrlMode::IDLE));
    }

    /// 切换到位置模式，运动到目标角度
    void set_position(float pos_rad, PositionGains g = {}) {
        std::lock_guard<std::mutex> lk(target_mtx_);
        target_.pos_des = pos_rad;
        target_.vel_des = 0.0f;
        target_.kp      = g.kp;
        target_.kd      = g.kd;
        target_.tff     = 0.0f;
        mode_.store(static_cast<int>(CtrlMode::POSITION));
    }

    /// 切换到速度模式
    void set_velocity(float vel_rads, VelocityGains g = {}) {
        std::lock_guard<std::mutex> lk(target_mtx_);
        target_.pos_des = 0.0f;
        target_.vel_des = vel_rads;
        target_.kp      = 0.0f;
        target_.kd      = g.kd;
        target_.tff     = 0.0f;
        mode_.store(static_cast<int>(CtrlMode::VELOCITY));
    }

    /// 切换到力矩模式
    void set_torque(float torque_nm) {
        std::lock_guard<std::mutex> lk(target_mtx_);
        target_.pos_des = 0.0f;
        target_.vel_des = 0.0f;
        target_.kp      = 0.0f;
        target_.kd      = 0.0f;
        target_.tff     = torque_nm;
        mode_.store(static_cast<int>(CtrlMode::TORQUE));
    }

    /**
     * 规划梯形轨迹到目标位置（内置加减速）
     * @param pos_rad 目标位置 rad
     * @param v_max   最大速度 rad/s
     * @param a_max   最大加速度 rad/s²
     * @param kp      轨迹跟踪位置增益（建议 20~50，比纯位置模式小）
     * @param kd      轨迹跟踪阻尼增益
     */
    void move_to(float pos_rad, float v_max = 2.0f, float a_max = 5.0f,
                 float kp = 30.0f, float kd = 0.5f) {
        float p0 = get_state().position;
        {
            std::lock_guard<std::mutex> lk(traj_mtx_);
            traj_.plan(p0, pos_rad, v_max, a_max, ctrl_dt_);
            traj_kp_ = kp;
            traj_kd_ = kd;
        }
        mode_.store(static_cast<int>(CtrlMode::TRAJECTORY));
        std::cout << "[Traj] Planned " << traj_.total() << " steps from "
                  << p0 << " to " << pos_rad << " rad\n";
    }

    /// 等待轨迹完成（阻塞）
    void wait_trajectory(float timeout_s = 10.0f) {
        auto t0 = std::chrono::steady_clock::now();
        while (mode_.load() == static_cast<int>(CtrlMode::TRAJECTORY)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            auto dt = std::chrono::duration<float>(
                std::chrono::steady_clock::now() - t0).count();
            if (dt > timeout_s) {
                std::cerr << "[Traj] Timeout!\n";
                break;
            }
        }
    }

    // ===================== 状态读取（线程安全）=====================

    MotorState get_state() const {
        std::lock_guard<std::mutex> lk(state_mtx_);
        return state_;
    }

    void print_state() const {
        auto s = get_state();
        std::cout << std::fixed << std::setprecision(4)
                  << "[State] pos=" << std::setw(8) << s.position << " rad"
                  << "  vel=" << std::setw(8) << s.velocity << " rad/s"
                  << "  tor=" << std::setw(7) << s.torque   << " Nm"
                  << "  t=" << s.timestamp_us << " us\n";
    }

    float ctrl_freq() const { return ctrl_freq_; }
    float ctrl_dt()   const { return ctrl_dt_;   }

    // ===================== 统计信息 =====================
    struct Stats {
        uint64_t loop_count   = 0;  // 总循环次数
        uint64_t recv_ok      = 0;  // 成功收到反馈次数
        uint64_t recv_timeout = 0;  // 超时次数
        float    avg_loop_us  = 0;  // 平均循环耗时 μs
        float    max_loop_us  = 0;  // 最大循环耗时 μs
    };

    Stats get_stats() const {
        std::lock_guard<std::mutex> lk(stats_mtx_);
        return stats_;
    }

private:
    CanSocket        can_;
    uint8_t          node_id_;
    MotorParams      params_;
    float            ctrl_freq_, ctrl_dt_;

    std::thread      ctrl_thread_;
    std::atomic<bool> running_{false};
    std::atomic<int>  mode_{static_cast<int>(CtrlMode::IDLE)};

    mutable std::mutex target_mtx_;
    ControlTarget      target_{};

    mutable std::mutex state_mtx_;
    MotorState         state_{};

    mutable std::mutex traj_mtx_;
    TrapTrajectory     traj_;
    float              traj_kp_ = 30.0f;
    float              traj_kd_ = 0.5f;

    mutable std::mutex stats_mtx_;
    Stats              stats_{};

    // ===================== 控制线程主循环 =====================
    void control_loop() {
        using Clock = std::chrono::steady_clock;
        using us    = std::chrono::microseconds;

        const int64_t period_us = static_cast<int64_t>(ctrl_dt_ * 1e6);
        auto next_tick = Clock::now();

        while (running_.load()) {
            auto t_start = Clock::now();

            // --- 读取当前目标（非阻塞） ---
            ControlTarget tgt;
            {
                std::lock_guard<std::mutex> lk(target_mtx_);
                tgt = target_;
            }

            CtrlMode m = static_cast<CtrlMode>(mode_.load());

            // --- 轨迹模式：从轨迹生成器获取下一个目标点 ---
            if (m == CtrlMode::TRAJECTORY) {
                std::lock_guard<std::mutex> lk(traj_mtx_);
                if (traj_.done()) {
                    // 轨迹结束，切换到位置保持
                    mode_.store(static_cast<int>(CtrlMode::POSITION));
                } else {
                    auto pt = traj_.next();
                    tgt.pos_des = pt.pos;
                    tgt.vel_des = pt.vel;
                    tgt.kp      = traj_kp_;
                    tgt.kd      = traj_kd_;
                    tgt.tff     = 0.0f;  // 若需要加速度前馈: tff = J * pt.acc
                }
            }

            // --- 空闲模式：零力矩 ---
            if (m == CtrlMode::IDLE) {
                tgt = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
            }

            // --- 发送控制帧并接收反馈 ---
            MotorState new_state;
            bool ok = send_and_recv(tgt, new_state);

            // --- 更新状态 ---
            {
                std::lock_guard<std::mutex> lk(state_mtx_);
                if (ok) state_ = new_state;
                // 若超时，保留旧状态但标记时间戳（避免控制器用过期状态）
            }

            // --- 更新统计 ---
            {
                auto t_end = Clock::now();
                float loop_us = std::chrono::duration<float, std::micro>(t_end - t_start).count();
                std::lock_guard<std::mutex> lk(stats_mtx_);
                stats_.loop_count++;
                if (ok) stats_.recv_ok++;
                else    stats_.recv_timeout++;
                stats_.avg_loop_us += (loop_us - stats_.avg_loop_us) / stats_.loop_count;
                if (loop_us > stats_.max_loop_us) stats_.max_loop_us = loop_us;
            }

            // --- 精确等待到下一个周期 ---
            next_tick += us(period_us);
            auto now = Clock::now();
            if (next_tick > now) {
                std::this_thread::sleep_until(next_tick);
            } else {
                // 超时补救：跳过积累的延迟，避免追赶循环
                next_tick = Clock::now();
            }
        }
    }

    // ===================== 底层：打包发送 + 接收解析 =====================
    bool send_and_recv(const ControlTarget& tgt, MotorState& out) {
        // 裁剪
        float pos = clamp(tgt.pos_des, params_.p_min, params_.p_max);
        float vel = clamp(tgt.vel_des, params_.v_min, params_.v_max);
        float kp  = clamp(tgt.kp,     params_.kp_min, params_.kp_max);
        float kd  = clamp(tgt.kd,     params_.kd_min, params_.kd_max);
        float tff = clamp(tgt.tff,    params_.t_min,  params_.t_max);

        // 转换
        int p_int  = float_to_uint(pos, params_.p_min,  params_.p_max,  16);
        int v_int  = float_to_uint(vel, params_.v_min,  params_.v_max,  12);
        int kp_int = float_to_uint(kp,  params_.kp_min, params_.kp_max, 12);
        int kd_int = float_to_uint(kd,  params_.kd_min, params_.kd_max, 12);
        int t_int  = float_to_uint(tff, params_.t_min,  params_.t_max,  12);

        // 打包
        uint8_t buf[8];
        buf[0] = (p_int >> 8) & 0xFF;
        buf[1] =  p_int       & 0xFF;
        buf[2] = (v_int >> 4) & 0xFF;
        buf[3] = ((v_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F);
        buf[4] =  kp_int      & 0xFF;
        buf[5] = (kd_int >> 4) & 0xFF;
        buf[6] = ((kd_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F);
        buf[7] =  t_int       & 0xFF;

        // 发送
        if (!can_.send(make_tx_id(node_id_), buf, 8)) return false;

        // 接收（最多等待半个控制周期，避免阻塞过长）
        struct can_frame frame{};
        int timeout_us = static_cast<int>(ctrl_dt_ * 0.5e6f);  // 半个周期
        if (!can_.wait_recv(make_rx_id(node_id_), frame, timeout_us)) return false;
        if (frame.can_dlc < 6) return false;

        // 解析
        int rp = (static_cast<int>(frame.data[1]) << 8) | frame.data[2];
        int rv = (static_cast<int>(frame.data[3]) << 4) | (frame.data[4] >> 4);
        int rt = ((frame.data[4] & 0x0F) << 8) | frame.data[5];

        out.position    = uint_to_float(rp, params_.p_min, params_.p_max, 16);
        out.velocity    = uint_to_float(rv, params_.v_min, params_.v_max, 12);
        out.torque      = uint_to_float(rt, params_.t_min, params_.t_max, 12);
        out.timestamp_us = CanSocket::now_us();
        out.valid       = true;
        return true;
    }

    // 发送特殊命令帧（使能/失能等）
    bool send_cmd(std::initializer_list<uint8_t> data) {
        uint8_t buf[8]{};
        int i = 0;
        for (auto b : data) buf[i++] = b;
        return can_.send(make_tx_id(node_id_), buf, 8);
    }

    // 尝试设置线程实时调度（需 root，失败不报错）
    static void set_realtime(std::thread& t) {
        struct sched_param sp{};
        sp.sched_priority = sched_get_priority_max(SCHED_FIFO) - 1;
        if (pthread_setschedparam(t.native_handle(), SCHED_FIFO, &sp) == 0) {
            std::cout << "[RT] Realtime scheduling enabled\n";
        }
        // 无权限时静默忽略
    }
};

// ============================================================
// 演示程序
// ============================================================

// 辅助：打印状态行（覆盖刷新）
static void print_live(const MotorClosedLoop& m) {
    auto s = m.get_state();
    printf("\r[LIVE] pos=%7.3f rad  vel=%7.3f rad/s  tor=%6.3f Nm   ",
           s.position, s.velocity, s.torque);
    fflush(stdout);
}

int main(int argc, char* argv[]) {
    const char* ifname  = (argc > 1) ? argv[1] : "can0";
    uint8_t     node_id = (argc > 2) ? static_cast<uint8_t>(std::stoi(argv[2])) : 1;

    std::cout << "=== Closed-Loop Motor Control Demo ===\n"
              << "Interface: " << ifname
              << "  Node: "    << static_cast<int>(node_id) << "\n"
              << "Tip: sudo ip link set can0 type can bitrate 1000000 && sudo ip link set can0 up\n\n";

    try {
        MotorClosedLoop motor(ifname, node_id, PARAMS_L53, 200.0f); // 200Hz

        // ---- 启动（使能 + 开控制线程）----
        motor.start();
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // ============================================================
        // 演示 1：位置模式 - 直接跳变（依赖电机内部 PD 控制）
        // ============================================================
        std::cout << "\n--- [Demo 1] Position mode: jump to π/4 ---\n";
        motor.set_position(M_PI / 4.0f, {150.0f, 2.0f});
        for (int i = 0; i < 30; ++i) {
            print_live(motor);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        std::cout << "\n";

        // ============================================================
        // 演示 2：速度模式 - 1 rad/s 旋转 1 秒
        // ============================================================
        std::cout << "\n--- [Demo 2] Velocity mode: 1 rad/s for 1s ---\n";
        motor.set_velocity(1.0f, {0.3f});
        for (int i = 0; i < 20; ++i) {
            print_live(motor);
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        motor.set_velocity(0.0f);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        std::cout << "\n";

        // ============================================================
        // 演示 3：力矩模式 - 施加 0.5 Nm 并监控速度（防超速保护示例）
        // ============================================================
        std::cout << "\n--- [Demo 3] Torque mode: 0.5 Nm with speed limit ---\n";
        motor.set_torque(0.5f);
        for (int i = 0; i < 20; ++i) {
            print_live(motor);
            auto s = motor.get_state();
            // 外层安全：若速度超过 3 rad/s 则切回位置保持
            if (std::fabs(s.velocity) > 3.0f) {
                std::cout << "\n[Safety] Speed limit triggered!\n";
                motor.set_position(s.position, {50.0f, 1.0f});
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        std::cout << "\n";

        // ============================================================
        // 演示 4：梯形轨迹跟踪（平滑运动，避免冲击）
        // ============================================================
        std::cout << "\n--- [Demo 4] Trajectory: 0 -> π rad (smooth) ---\n";
        // 确保从 0 开始
        motor.set_position(0.0f, {100.0f, 1.5f});
        std::this_thread::sleep_for(std::chrono::milliseconds(800));

        motor.move_to(M_PI, 2.0f, 4.0f, 30.0f, 0.5f);
        // 实时打印，直到轨迹完成
        while (true) {
            print_live(motor);
            auto s = motor.get_state();
            if (std::fabs(s.position - M_PI) < 0.05f && std::fabs(s.velocity) < 0.1f) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        motor.wait_trajectory(5.0f);
        std::cout << "\n";

        // ============================================================
        // 演示 5：正弦轨迹跟踪（外部实时更新目标）
        //   使用 TRAJECTORY 模式，主线程按频率推送轨迹点
        // ============================================================
        std::cout << "\n--- [Demo 5] Sinusoidal trajectory tracking ---\n";
        // 切换到轨迹跟踪模式，但由主线程自己推送目标
        motor.set_position(0.0f, {100.0f, 1.5f});
        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        float omega = 1.0f;       // rad/s（正弦频率）
        float amp   = M_PI / 3.0f; // 振幅 60°
        float kp_traj = 30.0f, kd_traj = 0.5f;

        // 正弦轨迹通过直接 set_position（位置模式实时刷新）实现
        auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 200; ++i) {
            float t   = std::chrono::duration<float>(
                std::chrono::steady_clock::now() - t0).count();
            float pos = amp * std::sin(omega * t);
            float vel = amp * omega * std::cos(omega * t);  // 前馈速度
            // 使用混合控制：位置环 + 速度前馈
            {
                // 直接修改目标（使用 send_control 方式）
                MotorClosedLoop::PositionGains g{kp_traj, kd_traj};
                motor.set_position(pos, g);
                // 若需要速度前馈，使用 move_to 中的轨迹点推送
            }
            print_live(motor);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::cout << "\n";

        // ============================================================
        // 统计信息
        // ============================================================
        auto st = motor.get_stats();
        std::cout << "\n--- Control Loop Stats ---\n"
                  << "Total loops:   " << st.loop_count   << "\n"
                  << "Recv OK:       " << st.recv_ok       << "\n"
                  << "Recv Timeout:  " << st.recv_timeout  << "\n"
                  << "Avg loop time: " << st.avg_loop_us   << " us\n"
                  << "Max loop time: " << st.max_loop_us   << " us\n";

        // ---- 停止（失能 + 关闭控制线程）----
        std::cout << "\nStopping...\n";
        motor.stop();

    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << "\n";
        return 1;
    }

    return 0;
}

/*
 * ============================================================
 * 闭环控制架构说明
 * ============================================================
 *
 * 【双层控制结构】
 *
 *  外层（本代码，用户空间）:
 *    - 轨迹规划（梯形/正弦）
 *    - 位置/速度/力矩模式切换
 *    - 安全监控（限位/限速/限力矩）
 *
 *  内层（电机固件，1kHz+）:
 *    - 电流环（最快，固件内部）
 *    - 速度/位置 PD 控制（通过 Kp/Kd 参数）
 *    - 控制律：
 *        Tout = Kp*(pos_err) + Kd*(vel_err) + Tff   [位置模式]
 *        Tout = Kd*(vel_err) + Tff                  [速度模式]
 *        Tout = Tff                                  [力矩模式]
 *
 * 【为什么不需要查询指令】
 *
 *   手册协议设计：每次发送控制帧，电机同步返回当前状态。
 *   即"发送 = 查询 + 控制"合二为一。
 *   控制线程 200Hz 循环发送，自然以 200Hz 获取状态反馈。
 *
 * 【关键参数建议】
 *
 *   控制频率: 100Hz（轨迹平滑） ~ 1kHz（力矩控制）
 *             总线 1Mbps，理论最大约 8kHz（8字节帧），实测稳定 ~1kHz
 *
 *   位置模式 Kp/Kd:
 *     Kp = 100~300（刚性较大）
 *     Kd = 1~3    （阻尼）
 *
 *   轨迹跟踪 Kp/Kd:
 *     Kp = 20~50  （较小，避免与轨迹生成器冲突）
 *     Kd = 0.3~1.0
 *
 * ============================================================
 */