// Copyright 2025 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <atomic>
#include <chrono>
#include <csignal>
#include <iostream>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <thread>

#include <fstream>
#include <iomanip>
// #include <chrono>
#include <ctime>
#include <mutex>

// 全局或类成员变量（线程安全）
static std::ofstream data_file;
static std::mutex file_mutex;
static bool file_initialized = false;


canid_t tx_can_id(uint8_t node_id) { 
    return static_cast<canid_t>(node_id & 0x1F); 
}

canid_t rx_can_id(uint8_t node_id) { 
    return static_cast<canid_t>(0x7E0 | (node_id & 0x1F)); 
}


// 初始化文件（在程序开始时调用一次）
void init_data_logging() {
    std::lock_guard<std::mutex> lock(file_mutex);
    if (!file_initialized) {
        // 使用时间戳作为文件名
        auto now = std::chrono::system_clock::now();
        auto time_t_now = std::chrono::system_clock::to_time_t(now);
        std::tm* tm_now = std::localtime(&time_t_now);
        
        std::ostringstream filename;
        filename << "motor_data_" << std::put_time(tm_now, "%Y%m%d_%H%M%S") << ".csv";
        
        data_file.open(filename.str());
        if (data_file.is_open()) {
            // 写入CSV表头
            data_file << "timestamp_s,timestamp_ms,can_id,position_rad,velocity_rad_s,torque_nm,mos_temp_c,rotor_temp_c\n";
            data_file.flush();
            std::cout << "Data logging started: " << filename.str() << std::endl;
        }
        file_initialized = true;
    }
}

// 保存数据到文件的函数
void log_motor_data(
    // uint32_t can_id, 
    uint32_t rec_id, 
    double position, 
    double velocity, 
    double torque
) {
    std::lock_guard<std::mutex> lock(file_mutex);
    if (!file_initialized || !data_file.is_open()) {
        return;
    }
    
    // 获取高精度时间戳
    auto now = std::chrono::system_clock::now();
    auto now_ms = std::chrono::time_point_cast<std::chrono::milliseconds>(now);
    auto epoch = now_ms.time_since_epoch();
    auto timestamp_ms = std::chrono::duration_cast<std::chrono::milliseconds>(epoch).count();
    
    // 获取秒级时间戳（浮点数，包含小数部分）
    auto timestamp_sec = std::chrono::duration<double>(now.time_since_epoch()).count();
    
    // 写入数据行
    data_file << std::fixed << std::setprecision(6) << timestamp_sec << ","
              << timestamp_ms << ","
            //   << std::hex << can_id << std::dec << ","
              << std::setprecision(6) << position << ","
              << std::setprecision(6) << velocity << ","
              << std::setprecision(6) << torque << "\n";
            //   << std::setprecision(2) << 0 << ","
            //   << std::setprecision(2) << 0 << "\n";
    data_file.flush();  // 确保数据写入磁盘
}

// 修改后的主处理代码
void process_can_frame(uint32_t rec_id, double position, double velocity, double torque) {
    // 控制台输出（可选）
    // std::cout << std::fixed << std::setprecision(4)
    //     << "[Feedback] CAN_ID=" << motor_.get_send_can_id()
    //     << "  pos=" << result.position << " rad"
    //     << "  vel=" << result.velocity << " rad/s"
    //     << "  tor=" << result.torque   << " Nm"
    //     << "  mos_temp=" << result.t_mos << " ℃"
    //     << "  rotor_temp=" << result.t_rotor << " ℃\n";
    // // 更新电机状态
    // motor_.update_state(result.position, result.velocity, result.torque,
    //                     result.t_mos, result.t_rotor);
    
    // 保存到文件（添加时间戳）
    log_motor_data(rec_id, position, velocity, torque);
}


int main() {
    try {
        init_data_logging();

        std::cout << "=== OpenArm CAN Example ===" << std::endl;
        std::cout << "This example demonstrates the OpenArm API functionality" << std::endl;

        // Initialize OpenArm with CAN interface and enable CAN-FD
        std::cout << "Initializing OpenArm CAN..." << std::endl;
        openarm::can::socket::OpenArm openarm("can3", false);  // Use CAN-FD on can0 interface

        // Initialize arm motors
        // std::vector<openarm::damiao_motor::MotorType> motor_types = {
        //     openarm::damiao_motor::MotorType::DM4310, openarm::damiao_motor::MotorType::DM4310};
        std::vector<openarm::damiao_motor::MotorType> motor_types = {
            openarm::damiao_motor::MotorType::L53,
            // openarm::damiao_motor::MotorType::L53,
            // openarm::damiao_motor::MotorType::L53,
            // openarm::damiao_motor::MotorType::L53,
            // openarm::damiao_motor::MotorType::L53
            // , openarm::damiao_motor::MotorType::L53
        };
        std::vector<uint32_t> send_can_ids = {
            // tx_can_id(0x01),
            tx_can_id(0x02),
            // tx_can_id(0x03),
            // tx_can_id(0x04),
            // tx_can_id(0x05),
            // 0x02
        };
        std::vector<uint32_t> recv_can_ids = {
            // rx_can_id(0x01),
            rx_can_id(0x02),
            // rx_can_id(0x03),
            // rx_can_id(0x04),
            // rx_can_id(0x05),
            // 0x12
        };
        openarm.init_arm_motors(motor_types, send_can_ids, recv_can_ids);

        // Initialize gripper
        // std::cout << "Initializing gripper..." << std::endl;
        // openarm.init_gripper_motor(openarm::damiao_motor::MotorType::DM4310, 0x08, 0x18);
        // openarm.init_gripper_motor(openarm::damiao_motor::MotorType::L53, 0x08, 0x18);

        // Set callback mode to ignore and enable all motors
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);

        // Enable all motors
        std::cout << "\n=== Enabling Motors ===" << std::endl;
        openarm.enable_all();
        // Allow time (2ms) for the motors to respond for slow operations like enabling
        openarm.recv_all(2000);

        // Set device mode to param and query motor id
        // std::cout << "\n=== Querying Motor Recv IDs ===" << std::endl;
        // openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::PARAM);
        // openarm.query_param_all(static_cast<int>(openarm::damiao_motor::RID::MST_ID));
        // // Allow time (2ms) for the motors to respond for slow operations like querying
        // // parameter from register
        // openarm.recv_all(2000);

        // // Access motors through components
        // for (const auto& motor : openarm.get_arm().get_motors()) {
        //     std::cout << "Arm Motor: " << motor.get_send_can_id() << " ID: "
        //               << motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID))
        //               << std::endl;
        // }
        // for (const auto& motor : openarm.get_gripper().get_motors()) {
        //     std::cout << "Gripper Motor: " << motor.get_send_can_id() << " ID: "
        //               << motor.get_param(static_cast<int>(openarm::damiao_motor::RID::MST_ID))
        //               << std::endl;
        // }

        // Set device mode to state and control motor
        std::cout << "\n=== Controlling Motors ===" << std::endl;
        openarm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);

        // // // Control arm motors with position control
        // openarm.get_arm().mit_control_all({
        //     // openarm::damiao_motor::MITParam{2, 1, 1, 1, 0},
        //     openarm::damiao_motor::MITParam{300, 1, 0.5, 0, 0},
        //     // openarm::damiao_motor::MITParam{80, 1, 0, 0, 0},
        //     // openarm::damiao_motor::MITParam{80, 1, -0.2, 0, 0},
        //     // openarm::damiao_motor::MITParam{40, 8, 0.8, 0, 0},
        //     // openarm::damiao_motor::MITParam{80, 1, 0, 0, 0},
        //     // openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        //     // openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        //     // openarm::damiao_motor::MITParam{2, 1, 0.2, 1, 0},
        //     // openarm::damiao_motor::MITParam{2, 1, 0.2, 1, 0},
        //     // openarm::damiao_motor::MITParam{50, 0.5, 0, 0, 0},
        //     // openarm::damiao_motor::MITParam{0, 0, 0, 0, 0.0}
        // });

        for (int i = 0; i < 500; i++) {
            // float theta = 1.5 * sin(i * 2 * 3.1415926 / 250.f);
            // float d_theta = 1.5 * 2 * 3.1415926 / 250.f * cos(i * 2 * 3.1415926 / 250.f);
            float theta = 3 * sin(i * 2 * 3.1415926 / 250.f);
            float d_theta = 3 * 2 * 3.1415926 / 250.f * cos(i * 2 * 3.1415926 / 250.f);
            std::cout << "theta: " << theta << std::endl;
            openarm.get_arm().mit_control_all({
                openarm::damiao_motor::MITParam{300, 5, theta, d_theta, 0.0}
                // openarm::damiao_motor::MITParam{200, 2, -3, 0, 0}

                // 小电机,如果一直转则使用上位机进行编码器校准
                // openarm::damiao_motor::MITParam{500, 10, theta, d_theta, 0.0} 
            });
            

            std::this_thread::sleep_for(std::chrono::milliseconds(20));

            openarm.refresh_all();
            openarm.recv_all(500);

            auto motors = openarm.get_arm().get_motors();

            for (const auto& val : motors) {
                process_can_frame(
                    val.get_recv_can_id(),
                    val.get_position(),
                    val.get_velocity(),
                    val.get_torque()
                );
            }

        }
        openarm.recv_all(500);

        // // Control arm motors with torque control
        // openarm.get_arm().mit_control_all({
        //     openarm::damiao_motor::MITParam{0, 0, 0, 0, 0.1},
        //     // openarm::damiao_motor::MITParam{0, 0, 0, 0, 0.1}
        // });
        // openarm.recv_all(500);

        // for (int i = 0; i < 10; i++) {
        //     std::this_thread::sleep_for(std::chrono::milliseconds(10));

        //     openarm.refresh_all();
        //     openarm.recv_all(300);

        //     // // Display arm motor states
        //     // for (const auto& motor : openarm.get_arm().get_motors()) {
        //     //     std::cout << "Arm Motor: " << motor.get_send_can_id()
        //     //               << " position: " << motor.get_position() << std::endl;
        //     // }
        //     // // Display gripper state
        //     // for (const auto& motor : openarm.get_gripper().get_motors()) {
        //     //     std::cout << "Gripper Motor: " << motor.get_send_can_id()
        //     //               << " position: " << motor.get_position() << std::endl;
        //     // }
        // }

        // openarm.disable_all();
        openarm.recv_all(1000);

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return -1;
    }

    return 0;
}
