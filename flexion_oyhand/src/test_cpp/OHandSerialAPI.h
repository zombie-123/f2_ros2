#ifndef OHAND_SERIAL_API_H
#define OHAND_SERIAL_API_H

#include "constants.h"
#include <cstdint>
#include <string>
#include <vector>
#include <functional>

// Function pointer types
using SendDataFunc = std::function<int(uint8_t addr, const uint8_t* data, size_t length, void* context)>;
using RecvDataFunc = std::function<void(void* context, class OHandSerialAPI* api)>;
using GetMilliSecondsFunc = std::function<uint64_t()>;
using DelayMilliSecondsFunc = std::function<void(uint32_t ms)>;

class OHandSerialAPI {
private:
    void* private_data;
    int protocol;
    uint8_t address_master;
    SendDataFunc send_data_impl;
    RecvDataFunc recv_data_impl;
    uint32_t timeout;
    GetMilliSecondsFunc get_milli_seconds_impl;
    DelayMilliSecondsFunc delay_milli_seconds_impl;
    
    uint8_t packet_data[MAX_PROTOCOL_DATA_SIZE + 5];
    bool is_whole_packet;
    std::string decode_state;
    int byte_count;

    std::string initial_state();
    uint8_t HAND_ProtocolLRC(const uint8_t* lrcBytes, size_t length);
    bool match_data_type(int32_t data, DataType type);
    bool match_list_type(const std::vector<int32_t>& data, DataType type);

public:
    OHandSerialAPI(void* private_data, int protocol, uint8_t address_master, 
                   SendDataFunc send_impl, RecvDataFunc recv_impl = nullptr);
    
    void* get_private_data() { return private_data; }
    
    // Timer functions
    void Set_HAND_TimerFunction(GetMilliSecondsFunc get_ms, DelayMilliSecondsFunc delay_ms);
    uint64_t Get_HAND_Tick();
    void Set_HAND_CommandTimeOut(uint32_t timeout_ms);
    
    // Data handling
    void HAND_OnData(uint8_t data);
    
    // Core communication
    uint8_t HAND_SendCmd(uint8_t addr, uint8_t cmd, const uint8_t* data, size_t nb_data);
    uint8_t Get_HAND_Response(uint8_t addr, uint8_t cmd, uint32_t time_out, 
                             uint8_t* resp_bytes, size_t resp_size, uint8_t* remote_err = nullptr);
    
    // GET commands
    uint8_t Get_HAND_ProtocolVersion(uint8_t hand_id, uint8_t& major, uint8_t& minor, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_FirmwareVersion(uint8_t hand_id, uint8_t& major, uint8_t& minor, uint16_t& revision, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_HardwareVersion(uint8_t hand_id, uint8_t& hw_type, uint8_t& hw_ver, uint16_t& boot_version, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_CaliData(uint8_t hand_id, uint16_t* end_pos, uint16_t* start_pos, uint8_t& motor_cnt, 
                            uint16_t* thumb_root_pos, uint8_t& thumb_root_pos_cnt, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_PID(uint8_t hand_id, uint8_t finger_id, float& p, float& i, float& d, float& g, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_CurrentLimit(uint8_t hand_id, uint8_t finger_id, uint16_t& current_limit, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_Current(uint8_t hand_id, uint8_t finger_id, uint16_t& current, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_ForceTarget(uint8_t hand_id, uint8_t finger_id, uint16_t& force_target, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_Force(uint8_t hand_id, uint8_t finger_id, uint8_t& force_entry_cnt, uint8_t* force, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_PosLimit(uint8_t hand_id, uint8_t finger_id, uint16_t& low_limit, uint16_t& high_limit, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_PosAbs(uint8_t hand_id, uint8_t finger_id, uint16_t& target_pos, uint16_t& current_pos, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_Pos(uint8_t hand_id, uint8_t finger_id, uint16_t& target_pos, uint16_t& current_pos, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_Angle(uint8_t hand_id, uint8_t finger_id, int16_t& target_angle, int16_t& current_angle, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_ThumbRootPos(uint8_t hand_id, uint16_t& raw_encoder, uint8_t& pos, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_PosAbsAll(uint8_t hand_id, uint16_t* target_pos, uint16_t* current_pos, uint8_t& motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_PosAll(uint8_t hand_id, uint16_t* target_pos, uint16_t* current_pos, uint8_t& motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_AngleAll(uint8_t hand_id, int16_t* target_angle, int16_t* current_angle, uint8_t& motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_StopParams(uint8_t hand_id, uint8_t finger_id, uint16_t& speed, uint16_t& stop_current, 
                                     uint16_t& stop_after_period, uint16_t& retry_interval, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_ForcePID(uint8_t hand_id, uint8_t finger_id, float& p, float& i, float& d, float& g, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_SelfTestLevel(uint8_t hand_id, uint8_t& self_test_level, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_BeepSwitch(uint8_t hand_id, uint8_t& beep_switch, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_ButtonPressedCnt(uint8_t hand_id, uint8_t& pressed_cnt, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_UID(uint8_t hand_id, uint32_t& uid_w0, uint32_t& uid_w1, uint32_t& uid_w2, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_BatteryVoltage(uint8_t hand_id, uint16_t& voltage, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_UsageStat(uint8_t hand_id, uint32_t& total_use_time, uint32_t* total_open_times, uint8_t motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_ManufactureData(uint8_t hand_id, uint8_t& sub_model, uint8_t& hw_revision, 
                                    std::string& serial_number, std::string& customer_tag, uint8_t* remote_err = nullptr);
    uint8_t Get_HAND_Finger_SpeedCtrlParams(uint8_t hand_id, uint16_t& brake_distance, uint16_t& accel_distance, 
                                         float& speed_ratio, uint8_t* remote_err = nullptr);
    
    // SET commands
    uint8_t HAND_Reset(uint8_t hand_id, uint8_t mode, uint8_t* remote_err = nullptr);
    uint8_t HAND_PowerOff(uint8_t hand_id, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_ID(uint8_t hand_id, uint8_t new_id, uint8_t* remote_err = nullptr);
    uint8_t HAND_Calibrate(uint8_t hand_id, uint16_t key, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_CaliData(uint8_t hand_id, const uint16_t* end_pos, const uint16_t* start_pos, uint8_t motor_cnt,
                            const uint16_t* thumb_root_pos, uint8_t thumb_root_pos_cnt, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_PID(uint8_t hand_id, uint8_t finger_id, float p, float i, float d, float g, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_CurrentLimit(uint8_t hand_id, uint8_t finger_id, uint16_t current_limit, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_ForceTarget(uint8_t hand_id, uint8_t finger_id, uint16_t force_limit, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_PosLimit(uint8_t hand_id, uint8_t finger_id, uint16_t pos_limit_low, uint16_t pos_limit_high, uint8_t* remote_err = nullptr);
    uint8_t HAND_FingerStart(uint8_t hand_id, uint8_t finger_id_bits, uint8_t* remote_err = nullptr);
    uint8_t HAND_FingerStop(uint8_t hand_id, uint8_t finger_id_bits, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_PosAbs(uint8_t hand_id, uint8_t finger_id, uint16_t raw_pos, uint8_t speed, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_Pos(uint8_t hand_id, uint8_t finger_id, uint16_t pos, uint8_t speed, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_Angle(uint8_t hand_id, uint8_t finger_id, int16_t angle, uint8_t speed, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_ThumbRootPos(uint8_t hand_id, uint8_t pos, uint8_t speed, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_PosAbsAll(uint8_t hand_id, const uint16_t* raw_pos, const uint8_t* speed, uint8_t motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_PosAll(uint8_t hand_id, const uint16_t* pos, const uint8_t* speed, uint8_t motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_AngleAll(uint8_t hand_id, const int16_t* angle, const uint8_t* speed, uint8_t motor_cnt, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_StopParams(uint8_t hand_id, uint8_t finger_id, uint16_t speed, uint16_t stop_current,
                                     uint16_t stop_after_period, uint16_t retry_interval, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_ForcePID(uint8_t hand_id, uint8_t finger_id, float p, float i, float d, float g, uint8_t* remote_err = nullptr);
    uint8_t HAND_ResetForce(uint8_t hand_id, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Custom(uint8_t hand_id, uint8_t* data, size_t send_data_size, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_SelfTestLevel(uint8_t hand_id, uint8_t self_test_level, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_BeepSwitch(uint8_t hand_id, uint8_t beep_on, uint8_t* remote_err = nullptr);
    uint8_t HAND_Beep(uint8_t hand_id, uint16_t duration, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_ButtonPressedCnt(uint8_t hand_id, uint8_t pressed_cnt, uint8_t* remote_err = nullptr);
    uint8_t HAND_StartInit(uint8_t hand_id, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_ManufactureData(uint8_t hand_id, uint16_t key, uint8_t sub_model, uint8_t hw_revision,
                                    const uint8_t* serial_number, const uint8_t* customer_tag, uint8_t* remote_err = nullptr);
    uint8_t Set_HAND_Finger_SpeedCtrlParams(uint8_t hand_id, uint16_t brake_distance, uint16_t accel_distance, 
                                         float speed_ratio, uint8_t* remote_err = nullptr);
};

#endif // OHAND_SERIAL_API_H