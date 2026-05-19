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

#include <array>
#include <cmath>
#include <cstring>
#include <iostream>
#include <openarm/damiao_motor/dm_motor.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>

namespace openarm::damiao_motor {

// Command creation methods (return data array, can_id handled externally)
CANPacket CanPacketEncoder::create_enable_command(const Motor& motor) {
    return {motor.get_send_can_id(), pack_command_data(0xFC)};
}

CANPacket CanPacketEncoder::create_disable_command(const Motor& motor) {
    return {motor.get_send_can_id(), pack_command_data(0xFD)};
}

CANPacket CanPacketEncoder::create_set_zero_command(const Motor& motor) {
    return {motor.get_send_can_id(), pack_command_data(0xFE)};
}

CANPacket CanPacketEncoder::create_mit_control_command(const Motor& motor,
                                                       const MITParam& mit_param) {
    return {motor.get_send_can_id(), pack_mit_control_data(motor.get_motor_type(), mit_param)};
}

CANPacket CanPacketEncoder::create_posvel_control_command(const Motor& motor,
                                                          const PosVelParam& posvel_param) {
    // // pos vel mode needs extra 0x100
    // return {motor.get_send_can_id() + 0x100,
    //         pack_posvel_control_data(motor.get_motor_type(), posvel_param)};
    return {motor.get_send_can_id(),
            pack_posvel_control_data(motor.get_motor_type(), posvel_param)};
}

CANPacket CanPacketEncoder::create_posforce_control_command(const Motor& motor,
                                                            const PosForceParam& posforce_param) {
    // // pos force mode needs extra 0x300
    // return {motor.get_send_can_id() + 0x300,
    //         pack_posforce_control_data(motor.get_motor_type(), posforce_param)};
    return {motor.get_send_can_id(),
            pack_posforce_control_data(motor.get_motor_type(), posforce_param)};
}

CANPacket CanPacketEncoder::create_query_param_command(const Motor& motor, int RID) {
    return {0x7FF, pack_query_param_data(motor.get_send_can_id(), RID)};
}

CANPacket CanPacketEncoder::create_set_control_mode_command(const Motor& motor, ControlMode mode) {
    uint32_t send_can_id = motor.get_send_can_id();
    return {0x7FF, pack_write_param_data(send_can_id, static_cast<int>(RID::CTRL_MODE), mode)};
}

// CANPacket CanPacketEncoder::create_refresh_command(const Motor& motor) {
//     uint8_t send_can_id = motor.get_send_can_id();
//     std::vector<uint8_t> data = {static_cast<uint8_t>(send_can_id & 0xFF),
//                                  static_cast<uint8_t>((send_can_id >> 8) & 0xFF),
//                                  0xCC,
//                                  0x00,
//                                  0x00,
//                                  0x00,
//                                  0x00,
//                                  0x00};
//     return {0x7FF, data};
// }
// CANPacket CanPacketEncoder::create_refresh_command(const Motor& motor) {
//     const MITParam mit_param {
//         100.0,      // kp
//         1.0,      // kd
//         motor.get_position(),      // q
//         0,      // dq
//         0       // tau
//     };
//     return {motor.get_send_can_id(),
//         pack_mit_control_data(motor.get_motor_type(), mit_param)};
// }
CANPacket CanPacketEncoder::create_refresh_command(const Motor& motor, RefreshMode refresh_mode) {
    if(refresh_mode == RefreshMode::ZERO_TORQUE) {
        // Tout = tff = 0，适合水平关节、无外力场景
        // 等价于达妙 0x7FF+0xCC 查询的行为（无力矩输出）
        // send_mit(m, MITParam{0, 0, 0, 0, 0});
        const MITParam mit_param {
            0,      // kp
            0,      // kd
            0,      // q
            0,      // dq
            0       // tau
        };
        return {
            motor.get_send_can_id(), 
            pack_mit_control_data(motor.get_motor_type(), mit_param)
        };
    }

    if(refresh_mode == RefreshMode::HOLD_POSITION) {
        // 以上次已知位置为目标继续保持，适合垂直关节
        // 注意：首次调用前必须先执行一次 recv_all() 获取初始位置

        // if (m.has_state()) {
        if (motor.get_position() != 0) {
            // MITParam hold;
            // hold.pos_des = m.get_position();
            // hold.vel_des = 0;
            // hold.kp      = 100.0f;  // 保持增益，可按需调整
            // hold.kd      = 1.0f;
            // hold.tff     = 0;
            // send_mit(m, hold);

            const MITParam hold_param {
                100.0,      // kp
                1.0,      // kd
                motor.get_position(),      // q
                0,      // dq
                0       // tau
            };

            return {
                motor.get_send_can_id(), 
                pack_mit_control_data(motor.get_motor_type(), hold_param)
            };
        }

        // 无缓存状态时退化为零力矩
        const MITParam mit_param {
            0,      // kp
            0,      // kd
            0,      // q
            0,      // dq
            0       // tau
        };
        return {
            motor.get_send_can_id(), 
            pack_mit_control_data(motor.get_motor_type(), mit_param)
        };
    }

    if(refresh_mode == RefreshMode::LAST_COMMAND) {
        // 重发上次控制参数，运动行为完全不变，最安全
        // 也是达妙 refresh 语义的最准确替代
        // send_mit(m, m.last_cmd());

        std::cout << "\n=== last_cmd ===" << std::endl;

        return {
            motor.get_send_can_id(), 
            motor.last_cmd()
        };
    }

    // MITParam mit_param{};
    // switch (refresh_mode_) {
    //     case RefreshMode::ZERO_TORQUE:
    //         // Tout = tff = 0，适合水平关节、无外力场景
    //         // 等价于达妙 0x7FF+0xCC 查询的行为（无力矩输出）
    //         // send_mit(m, MITParam{0, 0, 0, 0, 0});
    //         mit_param = MITParam{0, 0, 0, 0, 0};
    //         break;
    //     case RefreshMode::HOLD_POSITION:
    //         // 以上次已知位置为目标继续保持，适合垂直关节
    //         // 注意：首次调用前必须先执行一次 recv_all() 获取初始位置
    //         if (m.has_state()) {
    //             MITParam hold;
    //             // hold.pos_des = m.get_position();
    //             // hold.vel_des = 0;
    //             // hold.kp      = 100.0f;  // 保持增益，可按需调整
    //             // hold.kd      = 1.0f;
    //             // hold.tff     = 0;
    //             // send_mit(m, hold);
    //             hold.q = m.get_position();
    //             hold.dq = 0;
    //             hold.kp      = 100.0f;  // 保持增益，可按需调整
    //             hold.kd      = 1.0f;
    //             hold.tau     = 0;
    //             mit_param = hold;
    //         } else {
    //             // 无缓存状态时退化为零力矩
    //             // send_mit(m, MITParam{0, 0, 0, 0, 0});
    //             mit_param = MITParam{0, 0, 0, 0, 0};
    //         }
    //         break;
    //     case RefreshMode::LAST_COMMAND:
    //     default:
    //         // 重发上次控制参数，运动行为完全不变，最安全
    //         // 也是达妙 refresh 语义的最准确替代
    //         // send_mit(m, m.last_cmd());
    //         // mit_param = m.last_cmd();
    //         // break;
    //     return {motor.get_send_can_id(),
    //             m.last_cmd()
    //         };
    // }
    // return {motor.get_send_can_id(),
    //     pack_mit_control_data(motor.get_motor_type(), mit_param)
    // };
}

// Data interpretation methods (use recv_can_id for received data)

// StateResult CanPacketDecoder::parse_motor_state_data(const Motor& motor,
//                                                      const std::vector<uint8_t>& data) {
//     if (data.size() < 8) {
//         std::cerr << "Warning: Skipping motor state data less than 8 bytes" << std::endl;
//         return {0, 0, 0, 0, 0, false};
//     }
// 
//     // Parse state data
//     uint16_t q_uint = (static_cast<uint16_t>(data[1]) << 8) | data[2];
//     uint16_t dq_uint =
//         (static_cast<uint16_t>(data[3]) << 4) | (static_cast<uint16_t>(data[4]) >> 4);
//     uint16_t tau_uint = (static_cast<uint16_t>(data[4] & 0xf) << 8) | data[5];
// 
//     // MOSFET温度
//     int t_mos = static_cast<int>(data[6]);
//     // 转子温度
//     int t_rotor = static_cast<int>(data[7]);
// 
//     // Convert to physical values
//     LimitParam limits = MOTOR_LIMIT_PARAMS[static_cast<int>(motor.get_motor_type())];
//     // 位置
//     double recv_q = CanPacketDecoder::uint_to_double(q_uint, -limits.pMax, limits.pMax, 16);
//     // 速度
//     double recv_dq = CanPacketDecoder::uint_to_double(dq_uint, -limits.vMax, limits.vMax, 12);
//     // 扭矩
//     double recv_tau = CanPacketDecoder::uint_to_double(tau_uint, -limits.tMax, limits.tMax, 12);
// 
//     return {recv_q, recv_dq, recv_tau, t_mos, t_rotor, true};
// }

StateResult CanPacketDecoder::parse_motor_state_data(const Motor& motor,
                                                     const std::vector<uint8_t>& data) {
    if (data.size() < 6) {
        std::cerr << "Warning: Skipping motor state data less than 8 bytes" << std::endl;
        return {0, 0, 0, 0, 0, false};
    }

    int p_int   = (static_cast<int>(data[1]) << 8) | data[2];
    int v_int   = (static_cast<int>(data[3]) << 4) | (data[4] >> 4);
    int t_int   = ((data[4] & 0x0F) << 8) | data[5];

    int t_mos = 0;
    int t_rotor = 0;

    MotorParams limits = MOTOR_LIMIT_PARAMS_2[static_cast<int>(motor.get_motor_type())];

    double recv_q = CanPacketDecoder::uint_to_float(p_int, limits.p_min, limits.p_max, 16);
    double recv_dq = CanPacketDecoder::uint_to_float(v_int, limits.v_min, limits.v_max, 12);
    double recv_tau = CanPacketDecoder::uint_to_float(t_int, limits.t_min, limits.t_max, 12);

    return {recv_q, recv_dq, recv_tau, t_mos, t_rotor, true};
}

ParamResult CanPacketDecoder::parse_motor_param_data(const std::vector<uint8_t>& data) {
    if (data.size() < 8) return {0, NAN, false};

    if ((data[2] == 0x33 || data[2] == 0x55)) {
        uint8_t RID = data[3];
        double num;
        if (CanPacketDecoder::is_in_ranges(RID)) {
            num = CanPacketDecoder::uint8s_to_uint32(data[4], data[5], data[6], data[7]);
        } else {
            std::array<uint8_t, 4> float_bytes = {data[4], data[5], data[6], data[7]};
            num = CanPacketDecoder::uint8s_to_float(float_bytes);
        }
        return {RID, num, true};
    } else {
        std::cerr << "WARNING: INVALID PARAM DATA" << std::endl;
        return {0, NAN, false};
    }
}

// Data packing utility methods

// std::vector<uint8_t> CanPacketEncoder::pack_mit_control_data(MotorType motor_type,
//                                                              const MITParam& mit_param) {
//     uint16_t kp_uint = double_to_uint(mit_param.kp, 0, 500, 12);
//     uint16_t kd_uint = double_to_uint(mit_param.kd, 0, 5, 12);
// 
//     // Get motor limits based on type
//     LimitParam limits = MOTOR_LIMIT_PARAMS[static_cast<int>(motor_type)];
//     uint16_t q_uint = double_to_uint(mit_param.q, -(double)limits.pMax, (double)limits.pMax, 16);
//     uint16_t dq_uint = double_to_uint(mit_param.dq, -(double)limits.vMax, (double)limits.vMax, 12);
//     uint16_t tau_uint =
//         double_to_uint(mit_param.tau, -(double)limits.tMax, (double)limits.tMax, 12);
// 
//     return {static_cast<uint8_t>((q_uint >> 8) & 0xFF),
//             static_cast<uint8_t>(q_uint & 0xFF),
//             static_cast<uint8_t>(dq_uint >> 4),
//             static_cast<uint8_t>(((dq_uint & 0xF) << 4) | ((kp_uint >> 8) & 0xF)),
//             static_cast<uint8_t>(kp_uint & 0xFF),
//             static_cast<uint8_t>(kd_uint >> 4),
//             static_cast<uint8_t>(((kd_uint & 0xF) << 4) | ((tau_uint >> 8) & 0xF)),
//             static_cast<uint8_t>(tau_uint & 0xFF)};
// }

std::vector<uint8_t> CanPacketEncoder::pack_mit_control_data(MotorType motor_type,
                                                            const MITParam& mit_param) {
    double pos_des = mit_param.q;
    double vel_des = mit_param.dq;
    double kp = mit_param.kp;
    double kd = mit_param.kd; 
    double tff = mit_param.tau;


    MotorParams limits = MOTOR_LIMIT_PARAMS_2[static_cast<int>(motor_type)];

    // 裁剪到范围
    pos_des = clamp(pos_des, static_cast<double>(limits.p_min), static_cast<double>(limits.p_max));
    vel_des = clamp(vel_des, static_cast<double>(limits.v_min), static_cast<double>(limits.v_max));
    tff     = clamp(tff,     static_cast<double>(limits.t_min), static_cast<double>(limits.t_max));
    kp      = clamp(kp,      static_cast<double>(limits.kp_min), static_cast<double>(limits.kp_max));
    kd      = clamp(kd,      static_cast<double>(limits.kd_min), static_cast<double>(limits.kd_max));



    // 转换为整数参数
    int p_int  = double_to_uint(pos_des, limits.p_min,  limits.p_max,  16);
    int v_int  = double_to_uint(vel_des, limits.v_min,  limits.v_max,  12);
    int kp_int = double_to_uint(kp,      limits.kp_min, limits.kp_max, 12);
    int kd_int = double_to_uint(kd * 2.0f, limits.kd_min, limits.kd_max * 2.0f, 12);
    // 注意: 协议中 Kd = uint_to_float(kd_int,...)*0.5，所以发送时乘2补偿
    // 更严格做法: kd_int = float_to_uint(kd, KD_MIN, KD_MAX, 12) 直接对应手册
    // 以下按手册原始公式：Kd_actual = uint_to_float(kd_int,0,10,12)*0.5
    // 因此要实现目标kd，需 kd_int 满足 uint_to_float(kd_int,0,10,12)*0.5 == kd
    // 即 uint_to_float(kd_int,0,10,12) == 2*kd
    // 直接: kd_int = float_to_uint(kd*2, 0, 10*2, 12) — 但KD_MAX=10，span=10
    // 正确做法（与手册一致）：
    kd_int = double_to_uint(kd, limits.kd_min, limits.kd_max, 12);

    int t_int  = double_to_uint(tff, limits.t_min, limits.t_max, 12);

    std::cout << "接收参数 kp:" << mit_param.kp << std::endl;
    std::cout << "裁剪范围后 kp:" << kp << std::endl;
    std::cout << "转换为整数 kp:" << kp_int << std::endl;
    std::cout << "===================" << std::endl;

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




    return {
        buf[0],
        buf[1],
        buf[2],
        buf[3],
        buf[4],
        buf[5],
        buf[6],
        buf[7]
    };
}

// std::vector<uint8_t> CanPacketEncoder::pack_posvel_control_data(
//     [[maybe_unused]] MotorType motor_type, const PosVelParam& posvel_param) {
//     double pos = posvel_param.q;
//     double vel = posvel_param.dq;
// 
//     auto pb = float_to_uint8s(static_cast<float>(pos));
//     auto vb = float_to_uint8s(static_cast<float>(vel));
// 
//     // Pack into 8 bytes: [pos(4)][vel(4)]
//     return {pb[0], pb[1], pb[2], pb[3], vb[0], vb[1], vb[2], vb[3]};
// }
std::vector<uint8_t> CanPacketEncoder::pack_posvel_control_data(
    [[maybe_unused]] MotorType motor_type, const PosVelParam& posvel_param) {
    const MITParam mit_param {
        50.0,      // kp
        0.5,      // kd
        posvel_param.q,      // q
        // posvel_param.dq,      // dq
        0,
        0       // tau
    };
    return pack_mit_control_data(motor_type, mit_param);
}

// std::vector<uint8_t> CanPacketEncoder::pack_posforce_control_data(
//     MotorType motor_type, const PosForceParam& posforce_param) {
//     (void)motor_type;  // Currently unused; reserved for per-motor limits if needed.
// 
//     // P_des: position command in rad (float).
//     // V_des: speed limit in rad/s, scaled by 100 into uint16 (little-endian), range 0-10000
//     // (values above 10000 clamp to 10000), corresponding to 0-100 rad/s.
//     // I_des: torque current limit per-unit value, scaled by 10000 into uint16 (little-endian),
//     // range 0-10000 (values above 10000 clamp to 10000), corresponding to 0-1.0.
//     // Per-unit current value = actual current / max current (Imax printed on power-up).
//     auto pos_bytes = float_to_uint8s(static_cast<float>(posforce_param.q));
// 
//     double vel_scaled = posforce_param.dq * 100.0;
//     uint16_t vel_uint = static_cast<uint16_t>(limit_min_max(vel_scaled, 0.0, 10000.0));
//     double i_scaled = limit_min_max(posforce_param.i, 0.0, 1.0) * 10000.0;
//     uint16_t i_uint = static_cast<uint16_t>(limit_min_max(i_scaled, 0.0, 10000.0));
// 
//     return {pos_bytes[0],
//             pos_bytes[1],
//             pos_bytes[2],
//             pos_bytes[3],
//             static_cast<uint8_t>(vel_uint & 0xFF),
//             static_cast<uint8_t>((vel_uint >> 8) & 0xFF),
//             static_cast<uint8_t>(i_uint & 0xFF),
//             static_cast<uint8_t>((i_uint >> 8) & 0xFF)};
// }
std::vector<uint8_t> CanPacketEncoder::pack_posforce_control_data(
    MotorType motor_type, const PosForceParam& posforce_param) {
    (void)motor_type;  // Currently unused; reserved for per-motor limits if needed.

    const MITParam mit_param {
        50.0,      // kp
        0.5,      // kd
        posforce_param.q,      // q
        posforce_param.dq,      // dq
        posforce_param.i       // tau
    };
    return pack_mit_control_data(motor_type, mit_param);
}

std::vector<uint8_t> CanPacketEncoder::pack_query_param_data(uint32_t send_can_id, int RID) {
    return {static_cast<uint8_t>(send_can_id & 0xFF),
            static_cast<uint8_t>((send_can_id >> 8) & 0xFF),
            0x33,
            static_cast<uint8_t>(RID),
            0x00,
            0x00,
            0x00,
            0x00};
}

std::vector<uint8_t> CanPacketEncoder::pack_command_data(uint8_t cmd) {
    return {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, cmd};
}

// Utility function implementations
double CanPacketEncoder::limit_min_max(double x, double min, double max) {
    return std::max(min, std::min(x, max));
}

// uint16_t CanPacketEncoder::double_to_uint(double x, double x_min, double x_max, int bits) {
//     x = limit_min_max(x, x_min, x_max);
//     double span = x_max - x_min;
//     double data_norm = (x - x_min) / span;
//     return static_cast<uint16_t>(data_norm * ((1 << bits) - 1));
// }

int CanPacketEncoder::double_to_uint(double x, double x_min, double x_max, int bits) {
    double span   = x_max - x_min;
    double offset = x_min;
    return static_cast<int>((x - offset) * static_cast<double>((1 << bits) - 1) / span);
}

std::array<uint8_t, 4> CanPacketEncoder::float_to_uint8s(float value) {
    std::array<uint8_t, 4> bytes{};
    std::memcpy(bytes.data(), &value, sizeof(float));
    return bytes;
}

double CanPacketDecoder::uint_to_double(uint16_t x, double min, double max, int bits) {
    double span = max - min;
    double data_norm = static_cast<double>(x) / ((1 << bits) - 1);
    return data_norm * span + min;
}

/// 无符号整数转浮点数（范围映射）
float CanPacketDecoder::uint_to_float(int x_int, float x_min, float x_max, int bits) {
    float span   = x_max - x_min;
    float offset = x_min;
    return (static_cast<float>(x_int) + 0.5f) * span / static_cast<float>((1 << bits) - 1) + offset;
}

float CanPacketDecoder::uint8s_to_float(const std::array<uint8_t, 4>& bytes) {
    float value;
    std::memcpy(&value, bytes.data(), sizeof(float));
    return value;
}

uint32_t CanPacketDecoder::uint8s_to_uint32(uint8_t byte1, uint8_t byte2, uint8_t byte3,
                                            uint8_t byte4) {
    uint32_t value;
    uint8_t bytes[4] = {byte1, byte2, byte3, byte4};
    std::memcpy(&value, bytes, sizeof(uint32_t));
    return value;
}

bool CanPacketDecoder::is_in_ranges(int number) {
    return (7 <= number && number <= 10) || (13 <= number && number <= 16) ||
           (35 <= number && number <= 36);
}
}  // namespace openarm::damiao_motor
