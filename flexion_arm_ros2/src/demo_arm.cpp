/**
 * demo_arm.cpp
 *
 * Minimal standalone demo using OpenArm (not raw SocketCAN).
 * - CAN init via OpenArm
 * - Mode switching (enable/disable/set zero)
 * - Use MIT position/velocity/torque styles
 * - Read motor state feedback
 *
 * 中文说明：
 * - 通过 OpenArm 完成 CAN 初始化
 * - 演示使能/置零/失能的模式切换
 * - 演示 MIT 的位置/速度/力矩三种用法
 * - 读取电机状态（位置/速度/力矩）
 */
 
#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <iostream>
 
 #include <openarm/can/socket/openarm.hpp>
 #include <openarm/damiao_motor/dm_motor_constants.hpp>
 
 using namespace std::chrono_literals;
 
static canid_t tx_can_id(uint8_t node_id) {
    return static_cast<canid_t>(node_id & 0x1F);
}

static canid_t rx_can_id(uint8_t node_id) {
    return static_cast<canid_t>(0x7E0 | (node_id & 0x1F));
}

static void init_arm(openarm::can::socket::OpenArm& arm) {
    std::vector<openarm::damiao_motor::MotorType> motor_types = {
        openarm::damiao_motor::MotorType::L53,
        openarm::damiao_motor::MotorType::L53,
        openarm::damiao_motor::MotorType::L53,
        openarm::damiao_motor::MotorType::L53,
        openarm::damiao_motor::MotorType::L53,
    };
    std::vector<uint32_t> send_can_ids = {
        tx_can_id(0x01),
        tx_can_id(0x02),
        tx_can_id(0x03),
        tx_can_id(0x04),
        tx_can_id(0x05),
    };
    std::vector<uint32_t> recv_can_ids = {
        rx_can_id(0x01),
        rx_can_id(0x02),
        rx_can_id(0x03),
        rx_can_id(0x04),
        rx_can_id(0x05),
    };

    arm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);

    arm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);
    arm.enable_all();
    arm.recv_all(2000);
}

[[maybe_unused]] static void control_motors(openarm::can::socket::OpenArm& arm,
                           const std::vector<openarm::damiao_motor::MITParam>& mit_params,
                           int duration_ms,
                           std::chrono::milliseconds step = 20ms) {
    arm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);

    const int motor_count = static_cast<int>(arm.get_arm().get_motors().size());
    if (motor_count <= 0) {
        throw std::runtime_error("No motors initialized.");
    }
    if (static_cast<int>(mit_params.size()) != motor_count) {
        throw std::runtime_error("mit_params size must match motor count.");
    }
    if (duration_ms < 0) {
        duration_ms = 0;
    }
    if (step.count() <= 0) {
        step = 20ms;
    }

    const int steps = duration_ms / static_cast<int>(step.count());
    for (int i = 0; i < steps; ++i) {
        arm.get_arm().mit_control_all(mit_params);
        arm.recv_all(50);
        std::this_thread::sleep_for(step);
    }
    arm.recv_all(200);
}

[[maybe_unused]] static void log_states(openarm::can::socket::OpenArm& arm, const std::string& tag) {
    // 打印所有电机的状态数据
    const auto& motors = arm.get_arm().get_motors();
    for (const auto& motor : motors) {
        std::cout << "[" << tag << "] id=" << motor.get_send_can_id()
                  << " pos=" << motor.get_position()
                  << " vel=" << motor.get_velocity()
                  << " tau=" << motor.get_torque() << "\n";
    }
}

int main(int argc, char** argv) {
    std::string can_iface = (argc > 1) ? argv[1] : "can0";
    int duration_ms = (argc > 2) ? std::stoi(argv[2]) : 2000;
    if (duration_ms < 0) {
        duration_ms = 0;
    }

    std::cout << "CAN interface: " << can_iface
              << "  duration_ms: " << duration_ms
              << "\n";

    openarm::can::socket::OpenArm arm(can_iface, false); // 创建 OpenArm，绑定 CAN 设备
    init_arm(arm);

    // // 1) 置零（可选）
    // arm.set_zero_all();
    // arm.recv_all(1000);

    const int motor_count = static_cast<int>(arm.get_arm().get_motors().size());
    if (motor_count <= 0) {
        std::cerr << "No motors initialized.\n";
        return 1;
    }

    std::vector<openarm::damiao_motor::MITParam> cmd;
    cmd.assign(static_cast<size_t>(motor_count),
               openarm::damiao_motor::MITParam{0.0, 0.0, 0.0, 0.0, 0.0});
    if (motor_count >= 5) {
        cmd[0] = openarm::damiao_motor::MITParam{300, 5, -0.8, 0, 0};
        cmd[1] = openarm::damiao_motor::MITParam{100, 1, 0, 0, 0};
        cmd[2] = openarm::damiao_motor::MITParam{100, 1, 0, 0, 0};
        cmd[3] = openarm::damiao_motor::MITParam{150, 5, -0, 0, 0};
        cmd[4] = openarm::damiao_motor::MITParam{100, 1, -1.5, 0, 0};
    }
    try {
        control_motors(arm, cmd, duration_ms);
    } catch (const std::exception& e) {
        std::cerr << "Control error: " << e.what() << "\n";
        arm.disable_all();
        arm.recv_all(1000);
        return 1;
    }
    log_states(arm, "AfterControl");

    // arm.disable_all();
    // arm.recv_all(1000);

    std::cout << "Demo finished.\n";
    return 0;
}
