#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>

using namespace std::chrono_literals;

static canid_t tx_can_id(uint8_t node_id) { return static_cast<canid_t>(node_id & 0x1F); }
static canid_t rx_can_id(uint8_t node_id) { return static_cast<canid_t>(0x7E0 | (node_id & 0x1F)); }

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
    arm.set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
}

static void control_motors(openarm::can::socket::OpenArm& arm,
                           const std::vector<openarm::damiao_motor::MITParam>& mit_params,
                           int duration_ms,
                           std::chrono::milliseconds step = 20ms) {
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

static std::unordered_map<std::string, std::vector<openarm::damiao_motor::MITParam>> build_action_map() {
    std::unordered_map<std::string, std::vector<openarm::damiao_motor::MITParam>> m;

    m["lift_up"] = {
        openarm::damiao_motor::MITParam{300, 5, 0.5, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{150, 5, 1.7, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
    };

    m["lift_forward"] = {
        openarm::damiao_motor::MITParam{500, 5, 1.2, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{150, 5, 0.7, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
    };

    m["wave_up"] = {
        openarm::damiao_motor::MITParam{300, 5, 1.8, 0, 0},
        openarm::damiao_motor::MITParam{100, 5, 0, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{150, 5, 0.8, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, -1, 0, 0},
    };

    m["wave_right"] = {
        openarm::damiao_motor::MITParam{300, 5, 1.8, 0, 0},
        openarm::damiao_motor::MITParam{500, 5, 0.7, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{150, 5, 0.8, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, -1.2, 0, 0},
    };

    m["wave_left"] = {
        openarm::damiao_motor::MITParam{300, 5, 1.8, 0, 0},
        openarm::damiao_motor::MITParam{500, 5, 0, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{150, 5, 0.8, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, -1.2, 0, 0},
    };

    m["shake_up"] = {
        openarm::damiao_motor::MITParam{300, 5, 0.5, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{150, 5, 0.8, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
    };

    m["shake_down"] = {
        openarm::damiao_motor::MITParam{300, 5, 0, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
        openarm::damiao_motor::MITParam{150, 5, 0, 0, 0},
        openarm::damiao_motor::MITParam{100, 1, 0, 0, 0},
    };

    return m;
}

int main(int argc, char** argv) {
    std::string can_iface = (argc > 1) ? argv[1] : "can0";
    std::string action = (argc > 2) ? argv[2] : "lift_up";
    int duration_ms = (argc > 3) ? std::stoi(argv[3]) : 2000;

    std::cout << "can_iface=" << can_iface << " action=" << action << " duration_ms=" << duration_ms << "\n";

    try {
        openarm::can::socket::OpenArm arm(can_iface, false);
        init_arm(arm);

        const auto actions = build_action_map();
        const auto it = actions.find(action);
        if (it == actions.end()) {
            std::cerr << "Unknown action: " << action << "\n";
            arm.disable_all();
            arm.recv_all(1000);
            return 1;
        }

        arm.set_zero_all();
        arm.recv_all(1000);

        control_motors(arm, it->second, duration_ms);

        arm.disable_all();
        arm.recv_all(1000);
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}

