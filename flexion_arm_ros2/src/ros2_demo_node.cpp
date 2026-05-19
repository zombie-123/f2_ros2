#include <cstdio>
#include <chrono>
#include <iostream>
#include <thread>
#include <functional>
#include <memory>
#include <string>
#include <csignal>

#include "rclcpp/rclcpp.hpp"
#include "flexion_msgs/msg/string_cmd.hpp"

#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

using namespace std::chrono_literals;

using std::placeholders::_1;
// using std::placeholders::_2;

enum class ArmType : unsigned char {
    LEFT = 1,
    RIGHT = 0
};

struct ActionParams {
    std::vector<openarm::damiao_motor::MITParam> left;
    std::vector<openarm::damiao_motor::MITParam> right;
};


class ArmController : public rclcpp::Node
{
public:
    ArmController() : Node("hand_controller"), stop_requested_(false)
    {
        // subscription
        action_sub_ = this->create_subscription<flexion_msgs::msg::StringCmd>(
            "/f2/arm/action", 10, std::bind(&ArmController::action_callback, this, _1));

        // 设置信号处理
        std::signal(SIGINT, signalHandler);

        // std::string pkg_share = ament_index_cpp::get_package_share_directory("pkg_drv_hand");
        // std::cout << "pkg_drv_hand路径：" << pkg_share << std::endl;
        // left_arm = AgibotHandO10::createHand(
        //     // 0x01,             // device_id = 1
        //     EHandType::eLeft, // 左手,
        //     pkg_share + "/conf/left_hardware_conf.yaml"
        //   );
        // right_arm = AgibotHandO10::createHand(
        //     // 0x02,             // device_id = 2
        //     EHandType::eRight, // 右手,
        //     pkg_share + "/conf/right_hardware_conf.yaml"
        //   );

        left_arm = std::make_unique<openarm::can::socket::OpenArm>("can0", false);
        init_arm(left_arm);

        right_arm = std::make_unique<openarm::can::socket::OpenArm>("can1", false);
        init_arm(right_arm);

        std::cout << "success..." << std::endl;
    }

private:
    canid_t tx_can_id(uint8_t node_id) { 
        return static_cast<canid_t>(node_id & 0x1F); 
    }

    canid_t rx_can_id(uint8_t node_id) { 
        return static_cast<canid_t>(0x7E0 | (node_id & 0x1F)); 
    }

    void init_arm(std::unique_ptr<openarm::can::socket::OpenArm> &_arm)
    {
        std::vector<openarm::damiao_motor::MotorType> motor_types = {
            openarm::damiao_motor::MotorType::L53,
            openarm::damiao_motor::MotorType::L53,
            openarm::damiao_motor::MotorType::L53,
            openarm::damiao_motor::MotorType::L53,
            openarm::damiao_motor::MotorType::L53
            // , openarm::damiao_motor::MotorType::L53
        };
        std::vector<uint32_t> send_can_ids = {
            tx_can_id(0x01),
            tx_can_id(0x02),
            tx_can_id(0x03),
            tx_can_id(0x04),
            tx_can_id(0x05),
            // 0x02
        };
        std::vector<uint32_t> recv_can_ids = {
            rx_can_id(0x01),
            rx_can_id(0x02),
            rx_can_id(0x03),
            rx_can_id(0x04),
            rx_can_id(0x05),
            // 0x12
        };
        _arm->init_arm_motors(motor_types, send_can_ids, recv_can_ids);

        // Set callback mode to ignore and enable all motors
        _arm->set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);

        // Enable all motors
        std::cout << "\n=== Enabling Motors ===" << std::endl;
        _arm->enable_all();
        // Allow time (2ms) for the motors to respond for slow operations like enabling
        _arm->recv_all(2000);
    }

    void action_callback(const flexion_msgs::msg::StringCmd &msg)
    {
        if (msg.left != static_cast<unsigned char>(ArmType::LEFT) &&
            msg.left != static_cast<unsigned char>(ArmType::RIGHT))
        {
            RCLCPP_ERROR(this->get_logger(), "Received invalid left: %d. Expected 0 or 1.", msg.left);
            return;
        }
        RCLCPP_INFO_STREAM(this->get_logger(), "设置 action...");
        RCLCPP_INFO_STREAM(this->get_logger(), "left: " << static_cast<int>(msg.left));
        RCLCPP_INFO_STREAM(this->get_logger(), "action: " << msg.action << "");

        // std::unordered_map<std::string, std::vector<openarm::damiao_motor::MITParam>> command_map_;
        // command_map_["shake_up"] = {
        //     openarm::damiao_motor::MITParam{40, 1, 0.5, 0, 0},
        //     openarm::damiao_motor::MITParam{40, 1, 0, 0, 0},
        //     openarm::damiao_motor::MITParam{40, 1, 0, 0, 0},
        //     openarm::damiao_motor::MITParam{40, 8, 0.8, 0, 0},
        //     openarm::damiao_motor::MITParam{40, 1, 0, 0, 0},
        // }; // 握手
        // command_map_["shake_down"] = {
        //     openarm::damiao_motor::MITParam{40, 1, 0, 0, 0},
        //     openarm::damiao_motor::MITParam{40, 1, 0, 0, 0},
        //     openarm::damiao_motor::MITParam{40, 1, 0, 0, 0},
        //     openarm::damiao_motor::MITParam{40, 1, 0, 0, 0},
        //     openarm::damiao_motor::MITParam{40, 1, 0, 0, 0},
        // }; // 放下

        // 修改数据结构
        std::unordered_map<std::string, ActionParams> command_map_;

        // 初始化数据
        command_map_["lift_up"] = {
            .left = {
                
            },
            .right = {
                openarm::damiao_motor::MITParam{300, 5, 0.5, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, 1.7, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
            }
        };

        command_map_["lift_forward"] = {
            .left = {
                
            },
            .right = {
                openarm::damiao_motor::MITParam{500, 5, 1.2, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, 0.7, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
            }
        };

        // 挥手 - 抬起
        command_map_["wave_up"] = {
            .left = {
                
            },
            .right = {
                openarm::damiao_motor::MITParam{300, 5, 1.8, 0, 0},
                openarm::damiao_motor::MITParam{100, 5, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, 0.8, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, -1, 0, 0},
            }
        };

        // 挥手 - 右边
        command_map_["wave_right"] = {
            .left = {
                
            },
            .right = {
                openarm::damiao_motor::MITParam{300, 5, 1.8, 0, 0},
                openarm::damiao_motor::MITParam{500, 5, 0.7, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, 0.8, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, -1.2, 0, 0},
            }
        };

        // 挥手 - 左边
        command_map_["wave_left"] = {
            .left = {
                
            },
            .right = {
                openarm::damiao_motor::MITParam{300, 5, 1.8, 0, 0},
                openarm::damiao_motor::MITParam{500, 5, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, 0.8, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, -1.2, 0, 0},
            }
        };

        // 握手
        command_map_["shake_up"] = {
            .left = {
                openarm::damiao_motor::MITParam{300, 5, -0.5, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, -0.8, 0, 0},
                // openarm::damiao_motor::MITParam{40, 8, -0.8, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
            },
            .right = {
                openarm::damiao_motor::MITParam{300, 5, 0.5, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, 0.8, 0, 0},
                // openarm::damiao_motor::MITParam{40, 8, 0.8, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
            }
        };

        command_map_["shake_down"] = {
            .left = {
                openarm::damiao_motor::MITParam{300, 5, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
            },
            .right = {
                openarm::damiao_motor::MITParam{300, 5, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
                openarm::damiao_motor::MITParam{150, 5, 0, 0, 0},
                openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
            }
        };

        auto it = command_map_.find(msg.action);
        if (it != command_map_.end())
        {
            // std::vector<openarm::damiao_motor::MITParam> param = it->second;
            std::cout << "action类型: " << msg.action << std::endl;

            if (msg.left == static_cast<unsigned char>(ArmType::LEFT))
            {
                std::cout << "left action" << std::endl;
                this->SetGesture(left_arm, it->second.left);
            }
            else if (msg.left == static_cast<unsigned char>(ArmType::RIGHT))
            {
                std::cout << "right action" << std::endl;
                this->SetGesture(right_arm, it->second.right);
            }
        }
        else
        {
            RCLCPP_WARN(this->get_logger(), "未识别的指令: %s", msg.action.c_str());
        }
    }

    // 设置手势
    void SetGesture(std::unique_ptr<openarm::can::socket::OpenArm> &_arm, const std::vector<openarm::damiao_motor::MITParam> &mit_params)
    {
        // Set device mode to state and control motor
        std::cout << "\n=== Controlling Motors ===" << std::endl;
        _arm->set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);

        // Control arm motors with position control
        _arm->get_arm().mit_control_all(mit_params);
        _arm->recv_all(500);

        // for (int i = 0; i < 50; i++)
        // {
        //     std::this_thread::sleep_for(std::chrono::milliseconds(20));

        //     _arm->refresh_all();
        //     _arm->recv_all(300);

        //     // // Display arm motor states
        //     // for (const auto& motor : openarm.get_arm().get_motors()) {
        //     //     std::cout << "Arm Motor: " << motor.get_send_can_id()
        //     //               << " position: " << motor.get_position() << std::endl;
        //     // }
        // }
    }

    static void signalHandler(int signal)
    {
        if (signal == SIGINT)
        {
            RCLCPP_INFO(rclcpp::get_logger("global"), "接收到Ctrl+C信号");

            exit(1);
        }
    }

    std::unique_ptr<openarm::can::socket::OpenArm> left_arm;
    std::unique_ptr<openarm::can::socket::OpenArm> right_arm;

    rclcpp::Publisher<flexion_msgs::msg::StringCmd>::SharedPtr action_pub_;

    rclcpp::Subscription<flexion_msgs::msg::StringCmd>::SharedPtr action_sub_;

    rclcpp::TimerBase::SharedPtr timer_;

    std::atomic<bool> stop_requested_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ArmController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
