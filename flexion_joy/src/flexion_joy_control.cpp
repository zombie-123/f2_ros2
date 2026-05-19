/**
 * @file robot_arm_hand_controller.cpp
 * @brief 机器人双臂和手部控制器（优化版）
 *
 * 优化要点:
 * 1. 使用异步线程执行含 sleep 的动作序列，避免阻塞 spin 线程
 * 2. 使用互斥锁防止并发动作冲突
 * 3. 统一按钮边沿检测逻辑，消除 static 局部变量
 * 4. 音频播放使用 execvp 替代 system()，更安全
 * 5. 增加动作执行中状态保护，防止重复触发
 * 6. B键：循环挥右手（wave_up→wave_right→wave_left），
 *    松开B键时通过 wave_stop_flag_ 通知挥手线程退出并复位
 *    挥手线程独立于 action_in_progress_ 全局锁，
 *    避免松开信号被锁屏蔽
 */

#include <memory>
#include <chrono>
#include <functional>
#include <string>
#include <map>
#include <thread>
#include <mutex>
#include <atomic>
#include <vector>
#include <condition_variable>
#include <unistd.h>   // execvp, fork
#include <sys/wait.h> // waitpid

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <flexion_msgs/msg/string_cmd.hpp>
#include <std_msgs/msg/string.hpp>

using namespace std::chrono_literals;

// ─────────────────────────────────────────────
//  辅助：安全的非阻塞音频播放（fork+execvp）
// ─────────────────────────────────────────────
static void playAudioFile(const std::string& path)
{
    pid_t pid = fork();
    if (pid == 0) {
        // 子进程：重定向 stderr，然后执行 aplay
        freopen("/dev/null", "w", stderr);
        const char* args[] = {"aplay", path.c_str(), nullptr};
        execvp("aplay", const_cast<char* const*>(args));
        _exit(1); // execvp 失败时退出子进程
    }
    // 父进程不等待，让子进程在后台运行
}

static void killAudioProcesses()
{
    // 只发信号，不阻塞
    system("pkill -SIGTERM aplay 2>/dev/null");
    system("pkill -SIGTERM espeak 2>/dev/null");
}

// ─────────────────────────────────────────────
//  按键索引配置（Xbox / PS4 兼容）
// ─────────────────────────────────────────────
struct ButtonConfig
{
    int a   = 0;  // Xbox:A   / PS4:×
    int b   = 1;  // Xbox:B   / PS4:○
    int x   = 2;  // Xbox:X   / PS4:□
    int y   = 3;  // Xbox:Y   / PS4:△
    int lb  = 4;  // Xbox:LB  / PS4:L1
    int rb  = 5;  // Xbox:RB  / PS4:R1
};

// ─────────────────────────────────────────────
//  主控制节点
// ─────────────────────────────────────────────
class RobotArmHandController : public rclcpp::Node
{
public:
    RobotArmHandController()
    : Node("robot_arm_hand_controller"),
      action_in_progress_(false),
      wave_stop_flag_(false)
    {
        // ── 发布者 ──────────────────────────────────
        arm_action_pub_ = this->create_publisher<flexion_msgs::msg::StringCmd>(
            "/f2/arm/action", 10);

        left_hand_pub_  = this->create_publisher<sensor_msgs::msg::JointState>(
            "/f2/hand/left/target_joint_states", 10);

        right_hand_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            "/f2/hand/right/target_joint_states", 10);

        audio_play_pub_ = this->create_publisher<std_msgs::msg::String>(
            "/audio/play", 10);

        // ── 订阅者 ──────────────────────────────────
        joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
            "/joy", 10,
            std::bind(&RobotArmHandController::joyCallback, this, std::placeholders::_1));

        // ── 按键状态（全部初始化为未按下）──────────
        prev_buttons_.resize(10, 0);

        // ── 音频文件映射 ─────────────────────────────
        audio_files_ = {
            {"custom", "/home/wheeltec/f2_ros2/robot-introduction.wav"},
            // {"complete", "/path/to/complete.wav"},
        };

        RCLCPP_INFO(get_logger(), "=== 机器人双臂和手部控制器已启动 ===");
        RCLCPP_INFO(get_logger(), "  A    : 右臂上/下 + 右手握/开");
        RCLCPP_INFO(get_logger(), "  B    : 循环挥右手 (wave_up→wave_right→wave_left)，松开停止并复位");
        RCLCPP_INFO(get_logger(), "  C    : 播放自定义音频");
        RCLCPP_INFO(get_logger(), "  D    : 停止音频");
        RCLCPP_INFO(get_logger(), "  LB+RB: 双臂同时上/下 + 双手握/开");
    }

private:
    // ────────────────────────────────────────────
    //  游戏手柄回调（仅做边沿检测，动作在子线程执行）
    // ────────────────────────────────────────────
    void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg)
    {
        const int max_idx = std::max({cfg_.a, cfg_.b, cfg_.x, cfg_.y, cfg_.lb, cfg_.rb});
        if (static_cast<int>(msg->buttons.size()) <= max_idx) {
            RCLCPP_WARN_ONCE(get_logger(), "手柄按键数量不足，请检查手柄类型配置");
            return;
        }

        // 扩展 prev_buttons_ 以匹配当前消息
        if (prev_buttons_.size() < msg->buttons.size()) {
            prev_buttons_.resize(msg->buttons.size(), 0);
        }

        // ── 边沿检测 lambda ───────────────────────
        auto rising_edge  = [&](int idx) { return  msg->buttons[idx] && !prev_buttons_[idx]; };
        auto falling_edge = [&](int idx) { return !msg->buttons[idx] &&  prev_buttons_[idx]; };

        // ── LB+RB 组合键（优先处理，避免与单键冲突）
        bool lb = msg->buttons[cfg_.lb];
        bool rb = msg->buttons[cfg_.rb];
        bool lb_rb_now  =  lb &&  rb;
        bool lb_rb_prev = prev_buttons_[cfg_.lb] && prev_buttons_[cfg_.rb];

        if (lb_rb_now && !lb_rb_prev) {
            RCLCPP_INFO(get_logger(), "[LB+RB↓] 同时抬起双臂并握手");
            dispatchAction([this]{ raiseBothArmsAndCloseBothHands(); });
        } else if (!lb_rb_now && lb_rb_prev) {
            RCLCPP_INFO(get_logger(), "[LB+RB↑] 同时放下双臂并松手");
            dispatchAction([this]{ lowerBothArmsAndOpenBothHands(); });
        }
        // ── 仅在非组合键时处理单键 ──────────────
        else {
            // A 按钮 → 右臂
            if (rising_edge(cfg_.a)) {
                RCLCPP_INFO(get_logger(), "[A↓] 抬起右臂并握右手");
                dispatchAction([this]{ raiseArmAndCloseHand(ARM_RIGHT); });
            } else if (falling_edge(cfg_.a)) {
                RCLCPP_INFO(get_logger(), "[A↑] 放下右臂并松右手");
                dispatchAction([this]{ lowerArmAndOpenHand(ARM_RIGHT); });
            }

            // B 按钮 → 循环挥右手
            if (rising_edge(cfg_.b)) {
                RCLCPP_INFO(get_logger(), "[B↓] 开始循环挥右手");
                startWaving();
            } else if (falling_edge(cfg_.b)) {
                RCLCPP_INFO(get_logger(), "[B↑] 停止挥手并复位");
                stopWaving();
            }

            // X 按钮 → 播放音频
            if (rising_edge(cfg_.x)) {
                RCLCPP_INFO(get_logger(), "[C↓] 播放音频");
                playAudio("custom");
            }

            // Y 按钮 → 停止音频（边沿触发，只触发一次）
            if (rising_edge(cfg_.y)) {
                RCLCPP_INFO(get_logger(), "[D↓] 停止音频");
                stopAudio();
            }
        }

        // 保存本帧按键状态
        prev_buttons_.assign(msg->buttons.begin(), msg->buttons.end());
    }

    // ────────────────────────────────────────────
    //  动作派发：在独立线程中执行，带互斥锁防冲突
    // ────────────────────────────────────────────
    void dispatchAction(std::function<void()> action)
    {
        // 若上一个动作仍在执行中，跳过本次（可根据需求改为排队）
        if (action_in_progress_.exchange(true)) {
            RCLCPP_WARN(get_logger(), "动作执行中，忽略新指令");
            return;
        }

        std::thread([this, action]() {
            try {
                action();
            } catch (const std::exception& e) {
                RCLCPP_ERROR(get_logger(), "动作异常: %s", e.what());
            }
            action_in_progress_ = false;
        }).detach();
    }

    // ────────────────────────────────────────────
    //  手臂与手部动作（统一左右臂接口）
    // ────────────────────────────────────────────
    enum ArmSide { ARM_RIGHT = 0, ARM_LEFT = 1 };

    // 构造手部 JointState 消息
    sensor_msgs::msg::JointState makeHandMsg(ArmSide side, bool close)
    {
        sensor_msgs::msg::JointState msg;
        msg.header.stamp    = this->now();
        msg.header.frame_id = (side == ARM_RIGHT) ? "rohand_22" : "lehand_22";
        msg.velocity        = {15000, 25000, 35000, 45000, 55000, 15000};

        // ? std::vector<double>{20000, 65535, 65535, 65535, 65535, 10000}

        msg.position        = close
            ? std::vector<double>{40000, 20000, 20000, 20000, 20000, 50000}
            : std::vector<double>{0, 0, 0, 0, 0, 0};
        return msg;
    }

    // 发布手臂动作命令
    void publishArmCmd(ArmSide side, const std::string& action)
    {
        auto cmd   = flexion_msgs::msg::StringCmd();
        cmd.left   = static_cast<int>(side);
        cmd.action = action;
        arm_action_pub_->publish(cmd);
    }

    void raiseArmAndCloseHand(ArmSide side)
    {
        publishArmCmd(side, "shake_up");
        std::this_thread::sleep_for(100ms); // 等待手臂到位
        auto hand_pub = (side == ARM_RIGHT) ? right_hand_pub_ : left_hand_pub_;
        hand_pub->publish(makeHandMsg(side, true));
    }

    void lowerArmAndOpenHand(ArmSide side)
    {
        auto hand_pub = (side == ARM_RIGHT) ? right_hand_pub_ : left_hand_pub_;
        hand_pub->publish(makeHandMsg(side, false));
        std::this_thread::sleep_for(100ms); // 等待手部松开
        publishArmCmd(side, "shake_down");
    }

    void raiseBothArmsAndCloseBothHands()
    {
        publishArmCmd(ARM_RIGHT, "shake_up");
        publishArmCmd(ARM_LEFT,  "shake_up");
        std::this_thread::sleep_for(100ms);
        right_hand_pub_->publish(makeHandMsg(ARM_RIGHT, true));
        left_hand_pub_ ->publish(makeHandMsg(ARM_LEFT,  true));
    }

    void lowerBothArmsAndOpenBothHands()
    {
        right_hand_pub_->publish(makeHandMsg(ARM_RIGHT, false));
        left_hand_pub_ ->publish(makeHandMsg(ARM_LEFT,  false));
        std::this_thread::sleep_for(100ms);
        publishArmCmd(ARM_RIGHT, "shake_down");
        publishArmCmd(ARM_LEFT,  "shake_down");
    }

    // ────────────────────────────────────────────
    //  B键：循环挥右手
    //
    //  设计要点：
    //  · wave_stop_flag_ 由回调线程写，挥手线程读，用 atomic 保证可见性
    //  · 挥手线程不占用 action_in_progress_，让 A/LB+RB 等其他动作
    //    仍可正常触发（如需互斥可自行开启注释部分）
    //  · 每个 wave 步骤之间用 sleep_for 分隔，每次 sleep 前检查
    //    stop flag，保证响应及时（最多延迟一个步骤间隔）
    // ────────────────────────────────────────────
    void startWaving()
    {
        // 若已在挥手，忽略重复触发
        if (wave_stop_flag_.exchange(false) == false && waving_thread_running_) {
            RCLCPP_WARN(get_logger(), "已在挥手中，忽略重复B键");
            return;
        }

        wave_stop_flag_       = false;
        waving_thread_running_ = true;

        std::thread([this]() {
            // Step1: 抬起右臂到挥手初始位置
            publishArmCmd(ARM_RIGHT, "wave_up");
            interruptibleSleep(800ms);  // 等待手臂到位

            // 循环：wave_right → wave_left，直到收到停止信号
            while (!wave_stop_flag_.load()) {
                publishArmCmd(ARM_RIGHT, "wave_right");
                if (interruptibleSleep(600ms)) break;  // 被中断则退出

                publishArmCmd(ARM_RIGHT, "wave_left");
                if (interruptibleSleep(600ms)) break;
            }

            // 复位：放下右臂
            RCLCPP_INFO(get_logger(), "挥手结束，放下右臂");
            publishArmCmd(ARM_RIGHT, "shake_down");
            waving_thread_running_ = false;
        }).detach();
    }

    void stopWaving()
    {
        wave_stop_flag_ = true;  // 通知挥手线程退出
    }

    /**
     * 可中断的 sleep：每 50ms 检查一次 wave_stop_flag_
     * @return true 表示被中断，false 表示正常睡完
     */
    bool interruptibleSleep(std::chrono::milliseconds total)
    {
        const auto step = 50ms;
        auto elapsed    = 0ms;
        while (elapsed < total) {
            if (wave_stop_flag_.load()) return true;
            std::this_thread::sleep_for(step);
            elapsed += step;
        }
        return wave_stop_flag_.load();
    }

    // ────────────────────────────────────────────
    //  音频功能
    // ────────────────────────────────────────────
    void playAudio(const std::string& audio_type)
    {
        auto it = audio_files_.find(audio_type);
        if (it == audio_files_.end()) {
            RCLCPP_WARN(get_logger(), "未找到音频类型: %s", audio_type.c_str());
            return;
        }

        // 通知音频节点（如存在）
        auto topic_msg  = std_msgs::msg::String();
        topic_msg.data  = it->second;
        audio_play_pub_->publish(topic_msg);

        // 同时用系统命令播放（后台，不阻塞）
        playAudioFile(it->second);

        RCLCPP_INFO(get_logger(), "播放音频: %s", it->second.c_str());
    }

    void stopAudio()
    {
        auto msg  = std_msgs::msg::String();
        msg.data  = "stop";
        audio_play_pub_->publish(msg);
        killAudioProcesses();
        RCLCPP_INFO(get_logger(), "停止音频播放");
    }

    // ────────────────────────────────────────────
    //  成员变量
    // ────────────────────────────────────────────
    // 发布者
    rclcpp::Publisher<flexion_msgs::msg::StringCmd>::SharedPtr  arm_action_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr  left_hand_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr  right_hand_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr         audio_play_pub_;

    // 订阅者
    rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;

    // 按键配置与状态
    ButtonConfig            cfg_;
    std::vector<int>        prev_buttons_;   // 上一帧按键状态（统一边沿检测）

    // 动作互斥
    std::atomic<bool>       action_in_progress_;

    // B键挥手专用状态
    std::atomic<bool>       wave_stop_flag_;        // true = 通知挥手线程退出
    std::atomic<bool>       waving_thread_running_{false};

    // 音频
    std::map<std::string, std::string> audio_files_;
};


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RobotArmHandController>());
    rclcpp::shutdown();
    return 0;
}