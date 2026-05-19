#ifndef ROHAND_CAN_PROTOCOL_H
#define ROHAND_CAN_PROTOCOL_H

#include <cstdint>
#include <vector>
#include <string>
#include <mutex>
#include <linux/can.h>

// #include "constants.h"


constexpr uint8_t PROTOCOL_VERSION_MAJOR = 3;
constexpr uint8_t MAX_PROTOCOL_DATA_SIZE = 64;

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
constexpr uint8_t HAND_RESP_SUCCESS = 0x00;
constexpr uint8_t HAND_RESP_HAND_ERROR = 0xFF;
constexpr uint8_t HAND_RESP_TIMEOUT = 0x03;
constexpr uint8_t HAND_RESP_INVALID_CONTEXT = 0x02;
constexpr uint8_t HAND_RESP_DATA_SIZE_TOO_BIG = 0x07;
constexpr uint8_t HAND_RESP_DATA_INVALID = 0x08;
constexpr uint8_t HAND_RESP_UNMATCHED_ADDR = 0x05;
constexpr uint8_t HAND_RESP_UNMATCHED_CMD = 0x06;

// Sub-commands for HAND_CMD_SET_CUSTOM
constexpr uint8_t SUB_CMD_SET_SPEED = (1 << 0);
constexpr uint8_t SUB_CMD_SET_POS = (1 << 1);
constexpr uint8_t SUB_CMD_SET_ANGLE = (1 << 2);
constexpr uint8_t SUB_CMD_GET_POS = (1 << 3);
constexpr uint8_t SUB_CMD_GET_ANGLE = (1 << 4);
constexpr uint8_t SUB_CMD_GET_CURRENT = (1 << 5);
constexpr uint8_t SUB_CMD_GET_FORCE = (1 << 6);
constexpr uint8_t SUB_CMD_GET_STATUS = (1 << 7);

// Commands
constexpr uint8_t HAND_CMD_GET_PROTOCOL_VERSION = 0x00;
constexpr uint8_t HAND_CMD_SET_CUSTOM = 0x5F;
constexpr uint8_t CMD_ERROR_MASK = (1 << 7);

enum DataType {
    UINT8_T = 0,
    INT8_T = 1,
    UINT16_T = 2,
    INT16_T = 3
};

// Protocol states
enum ProtocolState {
    WAIT_ON_HEADER_0 = 0,
    WAIT_ON_HEADER_1,
    WAIT_ON_ADDRESSED_NODE_ID,
    WAIT_ON_OWN_NODE_ID,
    WAIT_ON_COMMAND_ID,
    WAIT_ON_BYTE_COUNT,
    WAIT_ON_DATA,
    WAIT_ON_LRC
};

// Protocol byte positions
constexpr int NODE_ID_BYTE_NUM = 0;
constexpr int OWN_ID_BYTE_NUM = 1;
constexpr int CMD_ID_BYTE_NUM = 2;
constexpr int DATA_CNT_BYTE_NUM = 3;
constexpr int DATA_START_BYTE_NUM = 4;

class OHandContext {
public:
    OHandContext(int can_socket, int timeout_ms, uint8_t address_master);
    ~OHandContext();

    uint8_t send_cmd(uint8_t addr, uint8_t cmd, const std::vector<uint8_t>* data = nullptr);
    uint8_t get_response(uint8_t addr, uint8_t cmd, int timeout_ms, 
                        std::vector<uint8_t>& resp_bytes, uint8_t* remote_err = nullptr);
    
    void acquire_lock();
    void release_lock();

    int timeout_;

private:
    uint8_t calc_lrc(const uint8_t* data, size_t len);
    void on_data(uint8_t byte);
    void reset_decoder();

    int can_socket_;
    uint8_t address_master_;
    bool is_whole_packet_;
    ProtocolState decode_state_;
    std::vector<uint8_t> packet_data_;
    std::vector<uint8_t> send_buf_;
    size_t byte_count_;
    std::mutex lock_;
};

class OHandProtocol {
public:
    OHandProtocol(OHandContext* ctx);
    
    uint8_t get_protocol_version(uint8_t hand_id, uint8_t* major, uint8_t* minor, 
                                 uint8_t* remote_err = nullptr);

    uint8_t set_finger_pos(uint8_t hand_id, uint8_t finger_id, uint16_t pos, uint8_t speed, uint8_t* remote_err = nullptr);

    

    // GET commands
    // uint8_t HAND_Get_ProtocolVersion(uint8_t hand_id, uint8_t& major, uint8_t& minor, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FirmwareVersion(uint8_t hand_id, uint8_t& major, uint8_t& minor, uint16_t& revision, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_HardwareVersion(uint8_t hand_id, uint8_t& hw_type, uint8_t& hw_ver, uint16_t& boot_version, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_CaliData(uint8_t hand_id, uint16_t* end_pos, uint16_t* start_pos, uint8_t& motor_cnt, 
                            uint16_t* thumb_root_pos, uint8_t& thumb_root_pos_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerPID(uint8_t hand_id, uint8_t finger_id, float& p, float& i, float& d, float& g, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerCurrentLimit(uint8_t hand_id, uint8_t finger_id, uint16_t& current_limit, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerCurrent(uint8_t hand_id, uint8_t finger_id, uint16_t& current, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerForceTarget(uint8_t hand_id, uint8_t finger_id, uint16_t& force_target, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerForce(uint8_t hand_id, uint8_t finger_id, uint8_t& force_entry_cnt, uint8_t* force, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerPosLimit(uint8_t hand_id, uint8_t finger_id, uint16_t& low_limit, uint16_t& high_limit, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerPosAbs(uint8_t hand_id, uint8_t finger_id, uint16_t& target_pos, uint16_t& current_pos, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerPos(uint8_t hand_id, uint8_t finger_id, uint16_t& target_pos, uint16_t& current_pos, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerAngle(uint8_t hand_id, uint8_t finger_id, int16_t& target_angle, int16_t& current_angle, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_ThumbRootPos(uint8_t hand_id, uint16_t& raw_encoder, uint8_t& pos, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerPosAbsAll(uint8_t hand_id, uint16_t* target_pos, uint16_t* current_pos, uint8_t& motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerPosAll(uint8_t hand_id, uint16_t* target_pos, uint16_t* current_pos, uint8_t& motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerAngleAll(uint8_t hand_id, int16_t* target_angle, int16_t* current_angle, uint8_t& motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerStopParams(uint8_t hand_id, uint8_t finger_id, uint16_t& speed, uint16_t& stop_current, 
                                     uint16_t& stop_after_period, uint16_t& retry_interval, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerForcePID(uint8_t hand_id, uint8_t finger_id, float& p, float& i, float& d, float& g, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_SelfTestLevel(uint8_t hand_id, uint8_t& self_test_level, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_BeepSwitch(uint8_t hand_id, uint8_t& beep_switch, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_ButtonPressedCnt(uint8_t hand_id, uint8_t& pressed_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_UID(uint8_t hand_id, uint32_t& uid_w0, uint32_t& uid_w1, uint32_t& uid_w2, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_BatteryVoltage(uint8_t hand_id, uint16_t& voltage, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_UsageStat(uint8_t hand_id, uint32_t& total_use_time, uint32_t* total_open_times, uint8_t motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_ManufactureData(uint8_t hand_id, uint8_t& sub_model, uint8_t& hw_revision, 
                                    std::string& serial_number, std::string& customer_tag, uint8_t* remote_err = nullptr);
    uint8_t HAND_Get_FingerSpeedCtrlParams(uint8_t hand_id, uint16_t& brake_distance, uint16_t& accel_distance, 
                                         float& speed_ratio, uint8_t* remote_err = nullptr);
    
    // SET commands
    uint8_t HAND_Reset(uint8_t hand_id, uint8_t mode, uint8_t* remote_err = nullptr);
    uint8_t HAND_PowerOff(uint8_t hand_id, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetID(uint8_t hand_id, uint8_t new_id, uint8_t* remote_err = nullptr);
    uint8_t HAND_Calibrate(uint8_t hand_id, uint16_t key, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetCaliData(uint8_t hand_id, const uint16_t* end_pos, const uint16_t* start_pos, uint8_t motor_cnt,
                            const uint16_t* thumb_root_pos, uint8_t thumb_root_pos_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerPID(uint8_t hand_id, uint8_t finger_id, float p, float i, float d, float g, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerCurrentLimit(uint8_t hand_id, uint8_t finger_id, uint16_t current_limit, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerForceTarget(uint8_t hand_id, uint8_t finger_id, uint16_t force_limit, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerPosLimit(uint8_t hand_id, uint8_t finger_id, uint16_t pos_limit_low, uint16_t pos_limit_high, uint8_t* remote_err = nullptr);
    uint8_t HAND_FingerStart(uint8_t hand_id, uint8_t finger_id_bits, uint8_t* remote_err = nullptr);
    uint8_t HAND_FingerStop(uint8_t hand_id, uint8_t finger_id_bits, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerPosAbs(uint8_t hand_id, uint8_t finger_id, uint16_t raw_pos, uint8_t speed, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerPos(uint8_t hand_id, uint8_t finger_id, uint16_t pos, uint8_t speed, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerAngle(uint8_t hand_id, uint8_t finger_id, int16_t angle, uint8_t speed, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetThumbRootPos(uint8_t hand_id, uint8_t pos, uint8_t speed, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerPosAbsAll(uint8_t hand_id, const uint16_t* raw_pos, const uint8_t* speed, uint8_t motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerPosAll(uint8_t hand_id, const uint16_t* pos, const uint8_t* speed, uint8_t motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerAngleAll(uint8_t hand_id, const int16_t* angle, const uint8_t* speed, uint8_t motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerStopParams(uint8_t hand_id, uint8_t finger_id, uint16_t speed, uint16_t stop_current,
                                     uint16_t stop_after_period, uint16_t retry_interval, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerForcePID(uint8_t hand_id, uint8_t finger_id, float p, float i, float d, float g, uint8_t* remote_err = nullptr);
    uint8_t HAND_ResetForce(uint8_t hand_id, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetCustom(uint8_t hand_id, uint8_t* data, size_t send_data_size, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetSelfTestLevel(uint8_t hand_id, uint8_t self_test_level, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetBeepSwitch(uint8_t hand_id, uint8_t beep_on, uint8_t* remote_err = nullptr);
    uint8_t HAND_Beep(uint8_t hand_id, uint16_t duration, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetButtonPressedCnt(uint8_t hand_id, uint8_t pressed_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_StartInit(uint8_t hand_id, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetManufactureData(uint8_t hand_id, uint16_t key, uint8_t sub_model, uint8_t hw_revision,
                                    const uint8_t* serial_number, const uint8_t* customer_tag, uint8_t* remote_err = nullptr);
    uint8_t HAND_SetFingerSpeedCtrlParams(uint8_t hand_id, uint16_t brake_distance, uint16_t accel_distance, 
                                         float speed_ratio, uint8_t* remote_err = nullptr);

    
    
    uint8_t set_custom(uint8_t hand_id,
                      const std::vector<uint16_t>* speed = nullptr,
                      const std::vector<uint16_t>* position = nullptr,
                      const std::vector<float>* angle = nullptr,
                      uint8_t get_flag = 0x00,
                      std::vector<float>* out_position = nullptr,
                      std::vector<float>* out_angle = nullptr,
                      std::vector<float>* out_current = nullptr,
                      std::vector<float>* out_force = nullptr,
                      std::vector<uint8_t>* out_status = nullptr,
                      uint8_t* remote_err = nullptr);

private:
    OHandContext* ctx_;

    bool match_data_type(int32_t data, DataType type);
    bool match_list_type(const std::vector<int32_t>& data, DataType type);
};

// Helper function
template<typename T>
T clamp(T value, T min_val, T max_val) {
    return std::max(min_val, std::min(value, max_val));
}

#endif // ROHAND_CAN_PROTOCOL_H