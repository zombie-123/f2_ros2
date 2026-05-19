/**
 * motor_can_control.cpp
 * 
 * Linux SocketCAN 关节电机控制完整实现
 * 基于 MIT minicheetah 兼容协议
 * 
 * 编译: g++ -std=c++17 -O2 -o motor_can_control motor_can_control.cpp
 * 运行: sudo ./motor_can_control can0
 */

#include <iostream>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cassert>
#include <stdexcept>
#include <string>
#include <vector>
#include <thread>
#include <chrono>
#include <functional>
#include <iomanip>
#include <sstream>

// Linux SocketCAN headers
#include <unistd.h>
#include <fcntl.h>
#include <errno.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>

// ============================================================
// 常量定义 (L53 电机参数，其他型号参照手册表3.5修改)
// ============================================================
namespace L53 {
    constexpr float P_MIN      = -M_PI;   // rad
    constexpr float P_MAX      =  M_PI;
    constexpr float V_MIN      = -15.0f;  // rad/s
    constexpr float V_MAX      =  15.0f;
    constexpr float T_MIN      = -18.0f;  // Nm
    constexpr float T_MAX      =  18.0f;
    constexpr float KP_MIN     =   0.0f;
    constexpr float KP_MAX     = 500.0f;
    constexpr float KD_MIN     =   0.0f;
    constexpr float KD_MAX     =  10.0f;
}

// 通用参数（L74/L86/L94/L113/L155 速度和力矩范围更大，可在此扩展）
struct MotorParams {
    float p_min, p_max;
    float v_min, v_max;
    float t_min, t_max;
    float kp_min, kp_max;
    float kd_min, kd_max;
};

// 预定义各型号参数（位置范围统一为±π）
const MotorParams PARAMS_L53  = {-M_PI, M_PI, -15,  15,  -18,  18,  0, 500, 0, 10};
const MotorParams PARAMS_L74  = {-M_PI, M_PI, -100, 100, -100, 100, 0, 500, 0, 10};
const MotorParams PARAMS_L86  = {-M_PI, M_PI, -100, 100, -100, 100, 0, 500, 0, 10};
const MotorParams PARAMS_L94  = {-M_PI, M_PI, -100, 100, -150, 150, 0, 500, 0, 10};
const MotorParams PARAMS_L113 = {-M_PI, M_PI, -100, 100, -200, 200, 0, 500, 0, 10};
const MotorParams PARAMS_L155 = {-M_PI, M_PI, -100, 100, -200, 200, 0, 500, 0, 10};

// ============================================================
// 数据转换工具函数（附录 I）
// ============================================================

/// 浮点数转无符号整数（范围映射）
inline int float_to_uint(float x, float x_min, float x_max, int bits) {
    float span   = x_max - x_min;
    float offset = x_min;
    return static_cast<int>((x - offset) * static_cast<float>((1 << bits) - 1) / span);
}

/// 无符号整数转浮点数（范围映射）
inline float uint_to_float(int x_int, float x_min, float x_max, int bits) {
    float span   = x_max - x_min;
    float offset = x_min;
    return (static_cast<float>(x_int) + 0.5f) * span / static_cast<float>((1 << bits) - 1) + offset;
}

// ============================================================
// 电机反馈数据结构
// ============================================================
struct MotorFeedback {
    uint8_t can_id    = 0;
    float   position  = 0.0f;  // rad
    float   velocity  = 0.0f;  // rad/s
    float   torque    = 0.0f;  // Nm
    bool    valid     = false;

    void print() const {
        if (!valid) { std::cout << "[Feedback] Invalid\n"; return; }
        std::cout << std::fixed << std::setprecision(4)
                  << "[Feedback] CAN_ID=" << static_cast<int>(can_id)
                  << "  pos=" << position << " rad"
                  << "  vel=" << velocity << " rad/s"
                  << "  tor=" << torque   << " Nm\n";
    }
};

// ============================================================
// 温度反馈
// ============================================================
struct TempFeedback {
    float   mos_temp   = 0.0f;  // 电控板温度 °C
    float   motor_temp = 0.0f;  // 电机绕组温度 °C
    bool    valid      = false;

    void print() const {
        if (!valid) { std::cout << "[Temp] Invalid\n"; return; }
        std::cout << std::fixed << std::setprecision(2)
                  << "[Temp] MOS=" << mos_temp << "°C"
                  << "  Motor=" << motor_temp << "°C\n";
    }
};

// ============================================================
// 温度解算（NTC热敏电阻公式）
// ============================================================
static float decode_mos_temp(uint16_t raw) {
    float mos = 10000.0f / (65536.0f / static_cast<float>(raw + 1) - 1.0f);
    return 1.0f / (1.0f / (273.15f + 25.0f) + (1.0f / 3435.0f) * std::log(std::fabs(mos / 10000.0f))) - 273.15f;
}

static float decode_motor_temp(uint16_t raw) {
    float motor = 10000.0f / (65536.0f / static_cast<float>(raw + 1) - 1.0f);
    return 1.0f / (1.0f / (273.15f + 25.0f) + (1.0f / 3950.0f) * std::log(std::fabs(motor / 10000.0f))) - 273.15f;
}

// ============================================================
// CAN ID 定义
// 11-bit: [bit10..bit5] = DIR flag, [bit4..bit0] = Node ID
// 控制器→驱动器: DIR=0b000000, 发送帧 CAN ID = Node ID (e.g. 0x001)
// 驱动器→控制器: DIR=0b111111, 接收帧 CAN ID = 0x7E0 | Node ID (e.g. 0x7E1)
// ============================================================
inline canid_t tx_can_id(uint8_t node_id) { return static_cast<canid_t>(node_id & 0x1F); }
inline canid_t rx_can_id(uint8_t node_id) { return static_cast<canid_t>(0x7E0 | (node_id & 0x1F)); }

// ============================================================
// MotorController 类
// ============================================================
class MotorController {
public:
    // ----- 构造/析构 -----
    MotorController(const std::string& ifname, uint8_t node_id,
                    const MotorParams& params = PARAMS_L53)
        : ifname_(ifname), node_id_(node_id), params_(params), sock_(-1)
    {
        open_socket();
    }

    ~MotorController() {
        if (sock_ >= 0) ::close(sock_);
    }

    // 禁用拷贝
    MotorController(const MotorController&)            = delete;
    MotorController& operator=(const MotorController&) = delete;

    // ===================== 模式控制 =====================

    /// 使能电机（进入电机模式）
    bool enable() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFC};
        return send_raw(data);
    }

    /// 失能电机（进入空闲模式）
    bool disable() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFD};
        return send_raw(data);
    }

    /// 设置当前位置为零点（仅影响位置模式）
    bool set_zero() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFE};
        return send_raw(data);
    }

    /// 校准（电机开环旋转寻找编码器偏移）
    bool calibrate() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFA};
        return send_raw(data);
    }

    /// 系统复位
    bool reset() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xAA,0xFB};
        return send_raw(data);
    }

    /// 清除警报
    bool clear_warnings() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFB};
        return send_raw(data);
    }

    /// 设置 CAN ID（发送后立即使用新ID通信）
    bool set_can_id(uint8_t new_id) {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0x02, new_id};
        bool ok = send_raw(data);
        if (ok) node_id_ = new_id;  // 本地同步更新
        return ok;
    }

    // ===================== 运动控制 =====================

    /**
     * 通用控制指令（MIT minicheetah 兼容）
     * 控制率:
     *   Kp≠0: Tout = Kp*(POS_ERR) + Kd*(d/dt POS_ERR) + Tff
     *   Kp=0, Kd≠0: Tout = Kd*(SPEED_ERR) + Tff
     *   Kp=0, Kd=0: Tout = Tff
     * 
     * @param pos_des  目标位置 (rad)
     * @param vel_des  目标速度 (rad/s)
     * @param kp       位置环比例增益
     * @param kd       速度环微分增益
     * @param tff      前馈力矩 (Nm)
     * @return 电机反馈数据
     */
    MotorFeedback send_control(float pos_des, float vel_des,
                               float kp, float kd, float tff)
    {
        // 裁剪到范围
        pos_des = clamp(pos_des, params_.p_min, params_.p_max);
        vel_des = clamp(vel_des, params_.v_min, params_.v_max);
        tff     = clamp(tff,     params_.t_min, params_.t_max);
        kp      = clamp(kp,      params_.kp_min, params_.kp_max);
        kd      = clamp(kd,      params_.kd_min, params_.kd_max);

        // 转换为整数参数
        int p_int  = float_to_uint(pos_des, params_.p_min,  params_.p_max,  16);
        int v_int  = float_to_uint(vel_des, params_.v_min,  params_.v_max,  12);
        int kp_int = float_to_uint(kp,      params_.kp_min, params_.kp_max, 12);
        int kd_int = float_to_uint(kd * 2.0f, params_.kd_min, params_.kd_max * 2.0f, 12);
        // 注意: 协议中 Kd = uint_to_float(kd_int,...)*0.5，所以发送时乘2补偿
        // 更严格做法: kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 12) 直接对应手册
        // 以下按手册原始公式：Kd_actual = uint_to_float(kd_int,0,10,12)*0.5
        // 因此要实现目标kd，需 kd_int 满足 uint_to_float(kd_int,0,10,12)*0.5 == kd
        // 即 uint_to_float(kd_int,0,10,12) == 2*kd
        // 直接: kd_int = float_to_uint(kd*2, 0, 10*2, 12) — 但KD_MAX=10，span=10
        // 正确做法（与手册一致）：
        kd_int = float_to_uint(kd, params_.kd_min, params_.kd_max, 12);

        int t_int  = float_to_uint(tff, params_.t_min, params_.t_max, 12);

        // 打包 8 字节
        uint8_t buf[8];
        buf[0] =  (p_int >> 8) & 0xFF;
        buf[1] =   p_int       & 0xFF;
        buf[2] =  (v_int >> 4) & 0xFF;
        buf[3] = ((v_int & 0x0F) << 4) | ((kp_int >> 8) & 0x0F);
        buf[4] =   kp_int      & 0xFF;
        buf[5] =  (kd_int >> 4) & 0xFF;
        buf[6] = ((kd_int & 0x0F) << 4) | ((t_int >> 8) & 0x0F);
        buf[7] =   t_int       & 0xFF;

        if (!send_raw(buf)) return {};
        return recv_feedback();
    }

    /**
     * 位置模式：以 Kp/Kd 控制目标位置
     * @param pos_rad 目标位置 (rad)
     * @param kp      位置增益（建议 100~200）
     * @param kd      阻尼增益（建议 0.5~2.0）
     */
    MotorFeedback set_position(float pos_rad, float kp = 100.0f, float kd = 1.0f) {
        return send_control(pos_rad, 0.0f, kp, kd, 0.0f);
    }

    /**
     * 速度模式：Kp=0, Kd≠0
     * @param vel_rads 目标速度 (rad/s)，正值CCW（出轴端）
     * @param kd       速度增益（建议 0.1~2.0）
     */
    MotorFeedback set_velocity(float vel_rads, float kd = 0.2f) {
        return send_control(0.0f, vel_rads, 0.0f, kd, 0.0f);
    }

    /**
     * 力矩模式：Kp=0, Kd=0, Tout=Tff
     * @param torque_nm 目标力矩 (Nm)
     */
    MotorFeedback set_torque(float torque_nm) {
        return send_control(0.0f, 0.0f, 0.0f, 0.0f, torque_nm);
    }

    // ===================== 读取温度 =====================

    /**
     * 读取电机绕组和电控板温度
     */
    TempFeedback read_temperature() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xAD,0xFB};
        if (!send_raw(data)) return {};
        return recv_temperature();
    }

    // ===================== 读写参数 =====================

    /// 进入设置模式
    bool enter_setup_mode() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0xF9};
        send_raw(data);
        // 接收确认 FF FF FF FF FF FF FF FB
        struct can_frame frame{};
        return recv_frame(frame, 200);
    }

    /**
     * 读取速度积分项 speed_ki (PAR_ID=0x08)
     * 范围 [0, 0.1]
     */
    float read_speed_ki() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0x00,0x08};
        if (!send_raw(data)) return -1.0f;
        struct can_frame frame{};
        if (!recv_frame(frame, 200) || frame.can_dlc < 4) return -1.0f;
        uint16_t param = (static_cast<uint16_t>(frame.data[2]) << 8) | frame.data[3];
        return uint_to_float(param, 0.0f, 0.1f, 16);
    }

    /**
     * 写入速度积分项 speed_ki (PAR_ID=0x08)
     * @param ki 范围 [0, 0.1]
     */
    bool write_speed_ki(float ki) {
        ki = clamp(ki, 0.0f, 0.1f);
        int param = float_to_uint(ki, 0.0f, 0.1f, 16);
        uint8_t par_h = (param >> 8) & 0xFF;
        uint8_t par_l =  param       & 0xFF;
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF, par_h, par_l, 0x01, 0x08};
        return send_raw(data);
    }

    // ===================== 错误回读 =====================

    struct ErrorBits {
        uint32_t raw = 0;
        bool clock_error()        const { return (raw >> 0)  & 1; }
        bool sw_version_error()   const { return (raw >> 1)  & 1; }
        bool storage_corrupt()    const { return (raw >> 3)  & 1; }
        bool mos_overtemp()       const { return (raw >> 10) & 1; }
        bool overvoltage()        const { return (raw >> 11) & 1; }
        bool undervoltage()       const { return (raw >> 12) & 1; }
        bool overcurrent()        const { return (raw >> 13) & 1; }
        bool motor_overtemp()     const { return (raw >> 14) & 1; }
        bool overspeed()          const { return (raw >> 15) & 1; }
        bool position_error()     const { return (raw >> 16) & 1; }
        bool stall()              const { return (raw >> 19) & 1; }
        bool overload()           const { return (raw >> 20) & 1; }
        bool encoder_jump()       const { return (raw >> 21) & 1; }
        bool uvw_phase_error()    const { return (raw >> 27) & 1; }
        bool current_offset_err() const { return (raw >> 28) & 1; }
        bool can_timeout()        const { return (raw >> 29) & 1; }

        void print() const {
            if (raw == 0) { std::cout << "[Error] None\n"; return; }
            std::cout << "[Error] 0x" << std::hex << raw << std::dec << ": ";
            if (clock_error())        std::cout << "ClockError ";
            if (sw_version_error())   std::cout << "SWVersionError ";
            if (storage_corrupt())    std::cout << "StorageCorrupt ";
            if (mos_overtemp())       std::cout << "MOSOvertemp ";
            if (overvoltage())        std::cout << "Overvoltage ";
            if (undervoltage())       std::cout << "Undervoltage ";
            if (overcurrent())        std::cout << "Overcurrent ";
            if (motor_overtemp())     std::cout << "MotorOvertemp ";
            if (overspeed())          std::cout << "Overspeed ";
            if (position_error())     std::cout << "PositionError ";
            if (stall())              std::cout << "Stall ";
            if (overload())           std::cout << "Overload ";
            if (encoder_jump())       std::cout << "EncoderJump ";
            if (uvw_phase_error())    std::cout << "UVWPhaseError ";
            if (current_offset_err()) std::cout << "CurrentOffsetErr ";
            if (can_timeout())        std::cout << "CANTimeout ";
            std::cout << "\n";
        }
    };

    ErrorBits read_errors() {
        uint8_t data[8] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF,0x00,0xFB};
        send_raw(data);
        struct can_frame frame{};
        ErrorBits eb;
        if (recv_frame(frame, 200) && frame.can_dlc >= 5) {
            eb.raw = (static_cast<uint32_t>(frame.data[1]) << 24)
                   | (static_cast<uint32_t>(frame.data[2]) << 16)
                   | (static_cast<uint32_t>(frame.data[3]) <<  8)
                   |  static_cast<uint32_t>(frame.data[4]);
        }
        return eb;
    }

    // ===================== 辅助函数 =====================

    uint8_t node_id() const { return node_id_; }

private:
    std::string  ifname_;
    uint8_t      node_id_;
    MotorParams  params_;
    int          sock_;

    // 打开 SocketCAN
    void open_socket() {
        sock_ = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (sock_ < 0) throw std::runtime_error("socket() failed: " + std::string(strerror(errno)));

        struct ifreq ifr{};
        std::strncpy(ifr.ifr_name, ifname_.c_str(), IFNAMSIZ - 1);
        if (::ioctl(sock_, SIOCGIFINDEX, &ifr) < 0)
            throw std::runtime_error("ioctl SIOCGIFINDEX failed: " + std::string(strerror(errno)));

        struct sockaddr_can addr{};
        addr.can_family  = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (::bind(sock_, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0)
            throw std::runtime_error("bind() failed: " + std::string(strerror(errno)));

        // 设置接收超时 500ms
        struct timeval tv{};
        tv.tv_sec  = 0;
        tv.tv_usec = 500000;
        ::setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    }

    // 发送原始 CAN 帧
    bool send_raw(const uint8_t data[8]) {
        struct can_frame frame{};
        frame.can_id  = tx_can_id(node_id_);
        frame.can_dlc = 8;
        std::memcpy(frame.data, data, 8);

        ssize_t n = ::write(sock_, &frame, sizeof(frame));
        if (n != sizeof(frame)) {
            std::cerr << "[TX Error] write failed: " << strerror(errno) << "\n";
            return false;
        }
        return true;
    }

    // 接收 CAN 帧（带超时）
    bool recv_frame(struct can_frame& frame, int timeout_ms = 500) {
        // 简单循环读取，忽略非目标 ID 的帧（总线上可能有多个设备）
        auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            ssize_t n = ::read(sock_, &frame, sizeof(frame));
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
                return false;
            }
            if (frame.can_id == rx_can_id(node_id_)) return true;
        }
        std::cerr << "[RX Timeout] No response from node " << static_cast<int>(node_id_) << "\n";
        return false;
    }

    // 解析电机运动反馈（6字节上传）
    MotorFeedback recv_feedback() {
        struct can_frame frame{};
        MotorFeedback fb;
        if (!recv_frame(frame) || frame.can_dlc < 6) return fb;

        fb.can_id   = frame.data[0];
        int p_int   = (static_cast<int>(frame.data[1]) << 8) | frame.data[2];
        int v_int   = (static_cast<int>(frame.data[3]) << 4) | (frame.data[4] >> 4);
        int t_int   = ((frame.data[4] & 0x0F) << 8) | frame.data[5];

        fb.position = uint_to_float(p_int, params_.p_min, params_.p_max, 16);
        fb.velocity = uint_to_float(v_int, params_.v_min, params_.v_max, 12);
        fb.torque   = uint_to_float(t_int, params_.t_min, params_.t_max, 12);
        fb.valid    = true;
        return fb;
    }

    // 解析温度反馈（5字节上传：CAN_ID + 2字节MOS + 2字节Motor）
    TempFeedback recv_temperature() {
        struct can_frame frame{};
        TempFeedback tf;
        if (!recv_frame(frame) || frame.can_dlc < 5) return tf;

        uint16_t mos_raw   = (static_cast<uint16_t>(frame.data[1]) << 8) | frame.data[2];
        uint16_t motor_raw = (static_cast<uint16_t>(frame.data[3]) << 8) | frame.data[4];

        tf.mos_temp   = decode_mos_temp(mos_raw);
        tf.motor_temp = decode_motor_temp(motor_raw);
        tf.valid      = true;
        return tf;
    }

    template<typename T>
    static T clamp(T val, T lo, T hi) {
        return (val < lo) ? lo : (val > hi) ? hi : val;
    }
};

// ============================================================
// 辅助：打印十六进制帧（调试用）
// ============================================================
static void print_hex(const char* label, const uint8_t* data, int len) {
    std::cout << label;
    for (int i = 0; i < len; ++i)
        std::cout << std::uppercase << std::hex << std::setw(2) << std::setfill('0')
                  << static_cast<int>(data[i]) << " ";
    std::cout << std::dec << "\n";
}

// ============================================================
// 主函数 — 演示各控制模式
// ============================================================
int main(int argc, char* argv[]) {
    const char* ifname  = (argc > 1) ? argv[1] : "can0";
    uint8_t     node_id = (argc > 2) ? static_cast<uint8_t>(std::stoi(argv[2])) : 1;

    std::cout << "=== Joint Motor CAN Control Demo ===\n"
              << "Interface: " << ifname << "  Node ID: " << static_cast<int>(node_id) << "\n\n";

    // 提示：需要先配置 CAN 接口
    // sudo ip link set can0 type can bitrate 1000000
    // sudo ip link set can0 up

    try {
        MotorController motor(ifname, node_id, PARAMS_L53);

        // ---- 1. 使能电机 ----
        std::cout << "--- [1] Enable motor ---\n";
        if (!motor.enable()) {
            std::cerr << "Enable failed!\n";
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // ---- 2. 读取错误状态 ----
        std::cout << "--- [2] Read errors ---\n";
        motor.read_errors().print();

        // ---- 3. 读取温度 ----
        std::cout << "--- [3] Read temperature ---\n";
        motor.read_temperature().print();

        // // ---- 4. 设置零点 ----
        // std::cout << "--- [4] Set zero position ---\n";
        // motor.set_zero();
        // std::this_thread::sleep_for(std::chrono::milliseconds(100));

        // ---- 5. 位置模式：运动到 0° ----
        std::cout << "--- [5] Position mode: move to 0 rad ---\n";
        {
            auto fb = motor.set_position(0.0f, 100.0f, 1.0f);
            fb.print();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));

        // ---- 6. 位置模式：运动到 90°（π/2 rad）----
        std::cout << "--- [6] Position mode: move to π/2 rad (90°) ---\n";
        {
            auto fb = motor.set_position(M_PI / 2.0f, 100.0f, 1.0f);
            fb.print();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5000));

        // // ---- 7. 速度模式：1 rad/s 逆时针 ----
        // std::cout << "--- [7] Velocity mode: 1 rad/s CCW ---\n";
        // for (int i = 0; i < 10; ++i) {
        //     auto fb = motor.set_velocity(1.0f, 0.2f);
        //     fb.print();
        //     std::this_thread::sleep_for(std::chrono::milliseconds(100));
        // }

        // // ---- 8. 停止（速度归零）----
        // std::cout << "--- [8] Stop velocity ---\n";
        // {
        //     auto fb = motor.set_velocity(0.0f, 0.5f);
        //     fb.print();
        // }
        // std::this_thread::sleep_for(std::chrono::milliseconds(300));

        // // ---- 9. 力矩模式：1 Nm ----
        // std::cout << "--- [9] Torque mode: 1 Nm ---\n";
        // for (int i = 0; i < 5; ++i) {
        //     auto fb = motor.set_torque(1.0f);
        //     fb.print();
        //     std::this_thread::sleep_for(std::chrono::milliseconds(100));
        // }

        // // ---- 10. 混合控制（位置+前馈力矩）----
        // std::cout << "--- [10] Hybrid control: pos=0, kp=50, kd=0.5, tff=0.5 Nm ---\n";
        // {
        //     auto fb = motor.send_control(0.0f, 0.0f, 50.0f, 0.5f, 0.5f);
        //     fb.print();
        // }
        // std::this_thread::sleep_for(std::chrono::milliseconds(500));

        // ---- 11. 再次读取温度 ----
        std::cout << "--- [11] Read temperature again ---\n";
        motor.read_temperature().print();

        // ---- 12. 失能电机 ----
        std::cout << "--- [12] Disable motor ---\n";
        motor.disable();

        std::cout << "\nDemo complete.\n";

    } catch (const std::exception& e) {
        std::cerr << "Fatal: " << e.what() << "\n";
        return 1;
    }

    return 0;
}

/*
 * ===========================================================
 * 使用说明
 * ===========================================================
 * 
 * 1. 配置 CAN 接口（1 Mbps）:
 *    sudo ip link set can0 type can bitrate 1000000
 *    sudo ip link set can0 up
 * 
 * 2. 编译:
 *    g++ -std=c++17 -O2 -o motor_can_control motor_can_control.cpp
 * 
 * 3. 运行（需 root 或 CAN 权限）:
 *    sudo ./motor_can_control can0 1
 *    参数: <CAN接口> <节点ID(1~31)>
 * 
 * 4. 在自己的程序中使用 MotorController 类:
 *    MotorController motor("can0", 1, PARAMS_L53);
 *    motor.enable();
 *    motor.set_position(M_PI / 4.0f);   // 45°
 *    motor.set_velocity(2.0f);           // 2 rad/s
 *    motor.set_torque(0.5f);             // 0.5 Nm
 *    motor.read_temperature().print();
 *    motor.disable();
 * 
 * 5. 切换电机型号（修改 MotorParams）:
 *    MotorController motor("can0", 1, PARAMS_L74);
 * 
 * 注意事项:
 *   - 首次使用需先执行 calibrate() 校准编码器
 *   - 位置模式下 Kp/Kd 不能同时为0
 *   - 速度模式下 Kp=0, Kd≠0
 *   - 力矩模式下 Kp=0, Kd=0
 * ===========================================================
 */