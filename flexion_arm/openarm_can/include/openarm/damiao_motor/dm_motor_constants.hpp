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

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cmath>

namespace openarm::damiao_motor {
enum class MotorType : uint8_t {
    // DM3507 = 0,
    // DM4310 = 1,
    // DM4310_48V = 2,
    // DM4340 = 3,
    // DM4340_48V = 4,
    // DM6006 = 5,

    L53 = 0,
    L74 = 1,
    L86 = 2,
    L94 = 3,
    L113 = 4,
    L155 = 5,

    
    DM8006 = 6,
    DM8009 = 7,
    DM10010L = 8,
    DM10010 = 9,
    DMH3510 = 10,
    DMH6215 = 11,
    DMG6220 = 12,
    COUNT = 13
};

enum class ControlMode : uint8_t { MIT = 1, POS_VEL = 2, VEL = 3, POS_FORCE = 4 };

enum class RID : uint8_t {
    UV_Value = 0,
    KT_Value = 1,
    OT_Value = 2,
    OC_Value = 3,
    ACC = 4,
    DEC = 5,
    MAX_SPD = 6,
    MST_ID = 7,
    ESC_ID = 8,
    TIMEOUT = 9,
    CTRL_MODE = 10,
    Damp = 11,
    Inertia = 12,
    hw_ver = 13,
    sw_ver = 14,
    SN = 15,
    NPP = 16,
    Rs = 17,
    LS = 18,
    Flux = 19,
    Gr = 20,
    PMAX = 21,
    VMAX = 22,
    TMAX = 23,
    I_BW = 24,
    KP_ASR = 25,
    KI_ASR = 26,
    KP_APR = 27,
    KI_APR = 28,
    OV_Value = 29,
    GREF = 30,
    Deta = 31,
    V_BW = 32,
    IQ_c1 = 33,
    VL_c1 = 34,
    can_br = 35,
    sub_ver = 36,
    u_off = 50,
    v_off = 51,
    k1 = 52,
    k2 = 53,
    m_off = 54,
    dir = 55,
    p_m = 80,
    xout = 81,
    COUNT = 82
};

// Limit parameters structure for different motor types
struct LimitParam {
    double pMax;  // Position limit (rad)
    double vMax;  // Velocity limit (rad/s)
    double tMax;  // Torque limit (Nm)
};
// Limit parameters for each motor type [pMax, vMax, tMax]
inline constexpr std::array<LimitParam, static_cast<std::size_t>(MotorType::COUNT)>
    MOTOR_LIMIT_PARAMS = {{
        {12.5, 50, 5},    // DM3507
        {12.5, 30, 10},   // DM4310
        {12.5, 50, 10},   // DM4310_48V
        {12.5, 8, 28},    // DM4340
        {12.5, 10, 28},   // DM4340_48V
        {12.5, 45, 20},   // DM6006
        {12.5, 45, 40},   // DM8006
        {12.5, 45, 54},   // DM8009
        {12.5, 25, 200},  // DM10010L
        {12.5, 20, 200},  // DM10010
        {12.5, 280, 1},   // DMH3510
        {12.5, 45, 10},   // DMH6215
        {12.5, 45, 10}    // DMG6220
    }};


enum class RefreshMode {
    ZERO_TORQUE,    // 对应达妙 CallbackMode::STATE 的最近似替代（水平）
    HOLD_POSITION,  // 有重力/外力时保持位置（垂直关节推荐）
    LAST_COMMAND,   // 重发上次控制帧（行为最稳定，推荐默认值）
};

struct MotorParams {
    float p_min, p_max;
    float v_min, v_max;
    float t_min, t_max;
    float kp_min, kp_max;
    float kd_min, kd_max;
};

// 预定义各型号参数（位置范围统一为±π）
const MotorParams PARAMS_L53  = {-M_PI, M_PI, -15,  15,  -18,  18,  0, 500, 0, 10};
// const MotorParams PARAMS_L53  = {-M_PI, M_PI, -30,  30,  -18,  18,  0, 500, 0, 10};
const MotorParams PARAMS_L74  = {-M_PI, M_PI, -100, 100, -100, 100, 0, 500, 0, 10};
const MotorParams PARAMS_L86  = {-M_PI, M_PI, -100, 100, -100, 100, 0, 500, 0, 10};
const MotorParams PARAMS_L94  = {-M_PI, M_PI, -100, 100, -150, 150, 0, 500, 0, 10};
const MotorParams PARAMS_L113 = {-M_PI, M_PI, -100, 100, -200, 200, 0, 500, 0, 10};
const MotorParams PARAMS_L155 = {-M_PI, M_PI, -100, 100, -200, 200, 0, 500, 0, 10};

inline constexpr std::array<MotorParams, static_cast<std::size_t>(MotorType::COUNT)>
    MOTOR_LIMIT_PARAMS_2 = {{
        PARAMS_L53,    // L53
        PARAMS_L74,    // L74
        PARAMS_L86,    // L86
        PARAMS_L94,    // L94
        PARAMS_L113,   // L113
        PARAMS_L155,   // L155

        // {12.5, 30, 10},   // DM4310
        // {12.5, 50, 10},   // DM4310_48V
        // {12.5, 8, 28},    // DM4340
        // {12.5, 10, 28},   // DM4340_48V
        // {12.5, 45, 20},   // DM6006
        // {12.5, 45, 40},   // DM8006
        // {12.5, 45, 54},   // DM8009
        // {12.5, 25, 200},  // DM10010L
        // {12.5, 20, 200},  // DM10010
        // {12.5, 280, 1},   // DMH3510
        // {12.5, 45, 10},   // DMH6215
        // {12.5, 45, 10}    // DMG6220
    }};

}  // namespace openarm::damiao_motor
