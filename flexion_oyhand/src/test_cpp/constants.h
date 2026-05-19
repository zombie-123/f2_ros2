#ifndef CONSTANTS_H
#define CONSTANTS_H

#include <cstdint>

// Motor and position constants
constexpr int MAX_MOTOR_CNT = 6;
constexpr int MAX_THUMB_ROOT_POS = 3;
constexpr int MAX_FORCE_ENTRIES = 5 * 12;

// Protocol types
constexpr int HAND_PROTOCOL_UART = 0;
constexpr int HAND_PROTOCOL_I2C = 1;

// Error codes
constexpr uint8_t ERR_PROTOCOL_WRONG_LRC = 0x01;
constexpr uint8_t ERR_COMMAND_INVALID = 0x11;
constexpr uint8_t ERR_COMMAND_INVALID_BYTE_COUNT = 0x12;
constexpr uint8_t ERR_COMMAND_INVALID_DATA = 0x13;
constexpr uint8_t ERR_STATUS_INIT = 0x21;
constexpr uint8_t ERR_STATUS_CALI = 0x22;
constexpr uint8_t ERR_STATUS_STUCK = 0x23;
constexpr uint8_t ERR_OP_FAILED = 0x31;
constexpr uint8_t ERR_SAVE_FAILED = 0x32;

// API return values
constexpr uint8_t HAND_RESP_HAND_ERROR = 0xFF;
constexpr uint8_t HAND_RESP_SUCCESS = 0x00;
constexpr uint8_t HAND_RESP_TIMER_FUNC_NOT_SET = 0x01;
constexpr uint8_t HAND_RESP_INVALID_CONTEXT = 0x02;
constexpr uint8_t HAND_RESP_TIMEOUT = 0x03;
constexpr uint8_t HAND_RESP_INVALID_OUT_BUFFER_SIZE = 0x04;
constexpr uint8_t HAND_RESP_UNMATCHED_ADDR = 0x05;
constexpr uint8_t HAND_RESP_UNMATCHED_CMD = 0x06;
constexpr uint8_t HAND_RESP_DATA_SIZE_TOO_BIG = 0x07;
constexpr uint8_t HAND_RESP_DATA_INVALID = 0x08;

// Sub-commands for HAND_CMD_SET_CUSTOM
constexpr uint8_t SUB_CMD_SET_SPEED = 1 << 0;
constexpr uint8_t SUB_CMD_SET_POS = 1 << 1;
constexpr uint8_t SUB_CMD_SET_ANGLE = 1 << 2;
constexpr uint8_t SUB_CMD_GET_POS = 1 << 3;
constexpr uint8_t SUB_CMD_GET_ANGLE = 1 << 4;
constexpr uint8_t SUB_CMD_GET_CURRENT = 1 << 5;
constexpr uint8_t SUB_CMD_GET_FORCE = 1 << 6;
constexpr uint8_t SUB_CMD_GET_STATUS = 1 << 7;

// Command definitions - Chief GET commands
constexpr uint8_t HAND_CMD_GET_PROTOCOL_VERSION = 0x00;
constexpr uint8_t HAND_CMD_GET_FW_VERSION = 0x01;
constexpr uint8_t HAND_CMD_GET_HW_VERSION = 0x02;
constexpr uint8_t HAND_CMD_GET_CALI_DATA = 0x03;
constexpr uint8_t HAND_CMD_GET_FINGER_PID = 0x04;
constexpr uint8_t HAND_CMD_GET_FINGER_CURRENT_LIMIT = 0x05;
constexpr uint8_t HAND_CMD_GET_FINGER_CURRENT = 0x06;
constexpr uint8_t HAND_CMD_GET_FINGER_FORCE_TARGET = 0x07;
constexpr uint8_t HAND_CMD_GET_FINGER_FORCE = 0x08;
constexpr uint8_t HAND_CMD_GET_FINGER_POS_LIMIT = 0x09;
constexpr uint8_t HAND_CMD_GET_FINGER_POS_ABS = 0x0A;
constexpr uint8_t HAND_CMD_GET_FINGER_POS = 0x0B;
constexpr uint8_t HAND_CMD_GET_FINGER_ANGLE = 0x0C;
constexpr uint8_t HAND_CMD_GET_THUMB_ROOT_POS = 0x0D;
constexpr uint8_t HAND_CMD_GET_FINGER_POS_ABS_ALL = 0x0E;
constexpr uint8_t HAND_CMD_GET_FINGER_POS_ALL = 0x0F;
constexpr uint8_t HAND_CMD_GET_FINGER_ANGLE_ALL = 0x10;
constexpr uint8_t HAND_CMD_GET_FINGER_STOP_PARAMS = 0x11;
constexpr uint8_t HAND_CMD_GET_FINGER_FORCE_PID = 0x12;

// Auxiliary GET commands
constexpr uint8_t HAND_CMD_GET_SELF_TEST_LEVEL = 0x20;
constexpr uint8_t HAND_CMD_GET_BEEP_SWITCH = 0x21;
constexpr uint8_t HAND_CMD_GET_BUTTON_PRESSED_CNT = 0x22;
constexpr uint8_t HAND_CMD_GET_UID = 0x23;
constexpr uint8_t HAND_CMD_GET_BATTERY_VOLTAGE = 0x24;
constexpr uint8_t HAND_CMD_GET_USAGE_STAT = 0x25;
constexpr uint8_t HAND_CMD_GET_SPEED_CTRL_PARAMS = 0x3D;
constexpr uint8_t HAND_CMD_GET_MANUFACTURE_DATA = 0x3E;

// Chief SET commands
constexpr uint8_t HAND_CMD_RESET = 0x40;
constexpr uint8_t HAND_CMD_POWER_OFF = 0x41;
constexpr uint8_t HAND_CMD_SET_NODE_ID = 0x42;
constexpr uint8_t HAND_CMD_CALIBRATE = 0x43;
constexpr uint8_t HAND_CMD_SET_CALI_DATA = 0x44;
constexpr uint8_t HAND_CMD_SET_FINGER_PID = 0x45;
constexpr uint8_t HAND_CMD_SET_FINGER_CURRENT_LIMIT = 0x46;
constexpr uint8_t HAND_CMD_SET_FINGER_FORCE_TARGET = 0x47;
constexpr uint8_t HAND_CMD_SET_FINGER_POS_LIMIT = 0x48;
constexpr uint8_t HAND_CMD_FINGER_START = 0x49;
constexpr uint8_t HAND_CMD_FINGER_STOP = 0x4A;
constexpr uint8_t HAND_CMD_SET_FINGER_POS_ABS = 0x4B;
constexpr uint8_t HAND_CMD_SET_FINGER_POS = 0x4C;
constexpr uint8_t HAND_CMD_SET_FINGER_ANGLE = 0x4D;
constexpr uint8_t HAND_CMD_SET_THUMB_ROOT_POS = 0x4E;
constexpr uint8_t HAND_CMD_SET_FINGER_POS_ABS_ALL = 0x4F;
constexpr uint8_t HAND_CMD_SET_FINGER_POS_ALL = 0x50;
constexpr uint8_t HAND_CMD_SET_FINGER_ANGLE_ALL = 0x51;
constexpr uint8_t HAND_CMD_SET_FINGER_STOP_PARAMS = 0x52;
constexpr uint8_t HAND_CMD_SET_FINGER_FORCE_PID = 0x53;
constexpr uint8_t HAND_CMD_RESET_FORCE = 0x54;
constexpr uint8_t HAND_CMD_SET_CUSTOM = 0x5F;

// Auxiliary SET commands
constexpr uint8_t HAND_CMD_SET_SELF_TEST_LEVEL = 0x60;
constexpr uint8_t HAND_CMD_SET_BEEP_SWITCH = 0x61;
constexpr uint8_t HAND_CMD_BEEP = 0x62;
constexpr uint8_t HAND_CMD_SET_BUTTON_PRESSED_CNT = 0x63;
constexpr uint8_t HAND_CMD_START_INIT = 0x64;
constexpr uint8_t HAND_CMD_SET_MANUFACTURE_DATA = 0x65;
constexpr uint8_t HAND_CMD_SET_SPEED_CTRL_PARAMS = 0x66;

constexpr uint8_t CMD_ERROR_MASK = 1 << 7;

constexpr int MAX_PROTOCOL_DATA_SIZE = 64;

// Data types
enum DataType {
    UINT8_T = 0,
    INT8_T = 1,
    UINT16_T = 2,
    INT16_T = 3
};

#endif // CONSTANTS_H