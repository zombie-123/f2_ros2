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

#include <chrono>
#include <cstdint>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include <linux/can.h>
#include <linux/can/raw.h>

#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>

static canid_t tx_can_id(uint8_t node_id) { return static_cast<canid_t>(node_id & 0x1F); }
static canid_t rx_can_id(uint8_t node_id) { return static_cast<canid_t>(0x7E0 | (node_id & 0x1F)); }

static void send_packet(openarm::can::socket::OpenArm& oa, const openarm::damiao_motor::CANPacket& pkt) {
    auto& can_socket = oa.get_master_can_device_collection().get_can_socket();

    if (oa.can_fd_enabled()) {
        canfd_frame frame{};
        frame.can_id = pkt.send_can_id;
        frame.len = static_cast<__u8>(pkt.data.size());
        for (size_t i = 0; i < pkt.data.size() && i < sizeof(frame.data); ++i) {
            frame.data[i] = pkt.data[i];
        }
        can_socket.write_canfd_frame(frame);
    } else {
        can_frame frame{};
        frame.can_id = pkt.send_can_id;
        frame.can_dlc = static_cast<__u8>(pkt.data.size());
        for (size_t i = 0; i < pkt.data.size() && i < sizeof(frame.data); ++i) {
            frame.data[i] = pkt.data[i];
        }
        can_socket.write_can_frame(frame);
    }
}

static void enable_one(openarm::can::socket::OpenArm& oa, int index) {
    auto motor = oa.get_arm().get_motor(index);
    auto pkt = openarm::damiao_motor::CanPacketEncoder::create_enable_command(motor);
    send_packet(oa, pkt);
}

static void disable_one(openarm::can::socket::OpenArm& oa, int index) {
    auto motor = oa.get_arm().get_motor(index);
    auto pkt = openarm::damiao_motor::CanPacketEncoder::create_disable_command(motor);
    send_packet(oa, pkt);
}

static void init_5_motors(openarm::can::socket::OpenArm& oa) {
    std::vector<openarm::damiao_motor::MotorType> motor_types = {
        openarm::damiao_motor::MotorType::L53, openarm::damiao_motor::MotorType::L53,
        openarm::damiao_motor::MotorType::L53, openarm::damiao_motor::MotorType::L53,
        openarm::damiao_motor::MotorType::L53};

    std::vector<uint32_t> send_can_ids = {tx_can_id(0x01), tx_can_id(0x02), tx_can_id(0x03),
                                          tx_can_id(0x04), tx_can_id(0x05)};
    std::vector<uint32_t> recv_can_ids = {rx_can_id(0x01), rx_can_id(0x02), rx_can_id(0x03),
                                          rx_can_id(0x04), rx_can_id(0x05)};

    oa.init_arm_motors(motor_types, send_can_ids, recv_can_ids);
}

static void print_states(openarm::can::socket::OpenArm& oa, const std::string& tag) {
    auto motors = oa.get_arm().get_motors();
    for (const auto& m : motors) {
        std::cout << "[" << tag << "] send_id=" << m.get_send_can_id() << " recv_id=" << m.get_recv_can_id()
                  << " pos=" << m.get_position() << " vel=" << m.get_velocity() << " tau=" << m.get_torque()
                  << "\n";
    }
}

int main(int argc, char** argv) {
    try {
        std::string can_iface = (argc > 1) ? argv[1] : "can0";
        bool enable_fd = false;

        openarm::can::socket::OpenArm oa(can_iface, enable_fd);
        init_5_motors(oa);

        oa.set_callback_mode_all(openarm::damiao_motor::CallbackMode::IGNORE);

        std::cout << "Enable all motors\n";
        oa.enable_all();
        oa.recv_all(2000);

        oa.set_callback_mode_all(openarm::damiao_motor::CallbackMode::STATE);
        oa.refresh_all();
        oa.recv_all(500);
        print_states(oa, "AfterEnableAll");

        std::cout << "Disable one motor (index=2)\n";
        disable_one(oa, 2);
        oa.recv_all(1000);

        std::cout << "Enable one motor (index=2)\n";
        enable_one(oa, 2);
        oa.recv_all(1000);

        // std::cout << "Switch motor[0] to POS_VEL and send pos/vel params\n";
        // oa.get_arm().set_control_mode_one(0, openarm::damiao_motor::ControlMode::POS_VEL);
        // oa.recv_all(1000);
        // oa.get_arm().posvel_control_one(0, openarm::damiao_motor::PosVelParam{0.0, 1.0});
        // oa.recv_all(500);

        // std::cout << "Switch motor[0] to MIT and send MIT params\n";
        // oa.get_arm().set_control_mode_one(0, openarm::damiao_motor::ControlMode::MIT);
        // oa.recv_all(1000);
        // oa.get_arm().mit_control_one(0, openarm::damiao_motor::MITParam{100.0, 1.0, 0.5, 0.0, 0.0});
        // oa.recv_all(500);

        oa.refresh_all();
        oa.recv_all(500);
        print_states(oa, "AfterControl");

        std::cout << "Disable all motors\n";
        oa.disable_all();
        oa.recv_all(2000);

    } catch (const std::exception& e) {
        std::cerr << "Error: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}

