#include "OHandSerialAPI.h"
#include <cstring>
#include <thread>
#include <chrono>
#include <algorithm>

// Helper functions
bool OHandSerialAPI::match_data_type(int32_t data, DataType type) {
    switch (type) {
        case UINT8_T:
            return data >= 0x00 && data <= 0xFF;
        case INT8_T:
            return data >= -0x80 && data <= 0x7F;
        case UINT16_T:
            return data >= 0x0000 && data <= 0xFFFF;
        case INT16_T:
            return data >= -0x8000 && data <= 0x7FFF;
        default:
            return false;
    }
}

bool OHandSerialAPI::match_list_type(const std::vector<int32_t>& data, DataType type) {
    for (auto item : data) {
        if (!match_data_type(item, type)) {
            return false;
        }
    }
    return true;
}

std::string OHandSerialAPI::initial_state() {
    if (protocol == HAND_PROTOCOL_UART) {
        return "WAIT_ON_HEADER_0";
    } else if (protocol == HAND_PROTOCOL_I2C) {
        return "WAIT_ON_ADDRESSED_NODE_ID";
    }
    return "WAIT_ON_HEADER_0";
}

uint8_t OHandSerialAPI::HAND_ProtocolLRC(const uint8_t* lrcBytes, size_t length) {
    uint8_t lrc = 0;
    for (size_t i = 0; i < length; i++) {
        lrc ^= lrcBytes[i];
    }
    return lrc;
}

// Constructor
OHandSerialAPI::OHandSerialAPI(void* priv_data, int proto, uint8_t addr_master, 
                               SendDataFunc send_impl, RecvDataFunc recv_impl)
    : private_data(priv_data), protocol(proto), address_master(addr_master),
      send_data_impl(send_impl), recv_data_impl(recv_impl), timeout(255),
      is_whole_packet(false), byte_count(0) {
    
    std::memset(packet_data, 0, sizeof(packet_data));
    decode_state = initial_state();
}

// Timer functions
void OHandSerialAPI::Set_HAND_TimerFunction(GetMilliSecondsFunc get_ms, DelayMilliSecondsFunc delay_ms) {
    get_milli_seconds_impl = get_ms;
    delay_milli_seconds_impl = delay_ms;
}

uint64_t OHandSerialAPI::Get_HAND_Tick() {
    if (get_milli_seconds_impl) {
        return get_milli_seconds_impl();
    }
    return 0;
}

void OHandSerialAPI::Set_HAND_CommandTimeOut(uint32_t timeout_ms) {
    timeout = timeout_ms;
}

// Core communication
uint8_t OHandSerialAPI::HAND_SendCmd(uint8_t addr, uint8_t cmd, const uint8_t* data, size_t nb_data) {
    if (!send_data_impl) {
        return HAND_RESP_INVALID_CONTEXT;
    }
    
    if (!delay_milli_seconds_impl || !get_milli_seconds_impl) {
        return HAND_RESP_TIMER_FUNC_NOT_SET;
    }
    
    if (nb_data >= MAX_PROTOCOL_DATA_SIZE) {
        return HAND_RESP_DATA_SIZE_TOO_BIG;
    }
    
    uint8_t send_buf[7 + MAX_PROTOCOL_DATA_SIZE];
    send_buf[0] = 0x55;
    send_buf[1] = 0xAA;
    send_buf[2] = addr;
    send_buf[3] = address_master;
    send_buf[4] = cmd;
    send_buf[5] = nb_data;
    
    if (data != nullptr && nb_data > 0) {
        std::memcpy(&send_buf[6], data, nb_data);
    }
    
    // Calculate LRC
    uint8_t lrc = 0;
    for (size_t i = 2; i < 6 + nb_data; i++) {
        lrc ^= send_buf[i];
    }
    send_buf[6 + nb_data] = lrc;
    
    if (send_data_impl(addr, send_buf, 7 + nb_data, private_data) != 0) {
        return HAND_RESP_HAND_ERROR;
    }
    
    return HAND_RESP_SUCCESS;
}

uint8_t OHandSerialAPI::Get_HAND_Response(uint8_t addr, uint8_t cmd, uint32_t time_out, 
                                         uint8_t* resp_bytes, size_t resp_size, uint8_t* remote_err) {
    uint64_t wait_start = get_milli_seconds_impl();
    uint64_t wait_timeout = wait_start + time_out;
    
    while (!is_whole_packet) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        
        if (recv_data_impl) {
            recv_data_impl(private_data, this);
        }
        
        if (get_milli_seconds_impl() > wait_timeout) {
            decode_state = initial_state();
            return HAND_RESP_TIMEOUT;
        }
    }
    
    // Validate LRC
    uint8_t lrc = HAND_ProtocolLRC(packet_data, packet_data[3] + 4);
    if (lrc != packet_data[packet_data[3] + 4]) {
        is_whole_packet = false;
        return ERR_PROTOCOL_WRONG_LRC;
    }
    
    // Check if response is error
    if ((packet_data[2] & CMD_ERROR_MASK) != 0) {
        is_whole_packet = false;
        if (remote_err != nullptr) {
            *remote_err = packet_data[4];
        }
        return HAND_RESP_HAND_ERROR;
    }
    
    if (packet_data[1] != addr && addr != 0xFF) {
        is_whole_packet = false;
        return HAND_RESP_UNMATCHED_ADDR;
    }
    
    if (packet_data[2] != cmd) {
        is_whole_packet = false;
        return HAND_RESP_UNMATCHED_CMD;
    }
    
    // Copy response data
    if (resp_bytes && resp_size > 0) {
        uint8_t packet_byte_count = packet_data[3];
        if (packet_byte_count > resp_size) {
            is_whole_packet = false;
            return HAND_RESP_INVALID_OUT_BUFFER_SIZE;
        }
        std::memcpy(resp_bytes, &packet_data[4], packet_byte_count);
    }
    
    is_whole_packet = false;
    return HAND_RESP_SUCCESS;
}

void OHandSerialAPI::HAND_OnData(uint8_t data) {
    if (is_whole_packet) {
        return;
    }
    
    if (decode_state == "WAIT_ON_HEADER_0") {
        if (data == 0x55) {
            decode_state = "WAIT_ON_HEADER_1";
        }
    } else if (decode_state == "WAIT_ON_HEADER_1") {
        if (data == 0xAA) {
            decode_state = "WAIT_ON_ADDRESSED_NODE_ID";
        } else {
            decode_state = "WAIT_ON_HEADER_0";
        }
    } else if (decode_state == "WAIT_ON_ADDRESSED_NODE_ID") {
        packet_data[0] = data;
        decode_state = "WAIT_ON_OWN_NODE_ID";
    } else if (decode_state == "WAIT_ON_OWN_NODE_ID") {
        packet_data[1] = data;
        decode_state = "WAIT_ON_COMMAND_ID";
    } else if (decode_state == "WAIT_ON_COMMAND_ID") {
        packet_data[2] = data;
        decode_state = "WAIT_ON_BYTECOUNT";
    } else if (decode_state == "WAIT_ON_BYTECOUNT") {
        packet_data[3] = data;
        byte_count = data;
        if (byte_count > MAX_PROTOCOL_DATA_SIZE) {
            decode_state = initial_state();
        } else if (byte_count > 0) {
            decode_state = "WAIT_ON_DATA";
        } else {
            decode_state = "WAIT_ON_LRC";
        }
    } else if (decode_state == "WAIT_ON_DATA") {
        int index = 4 + packet_data[3] - byte_count;
        packet_data[index] = data;
        byte_count--;
        if (byte_count == 0) {
            decode_state = "WAIT_ON_LRC";
        }
    } else if (decode_state == "WAIT_ON_LRC") {
        int index = 4 + packet_data[3];
        packet_data[index] = data;
        if (packet_data[0] == address_master) {
            is_whole_packet = true;
        }
        decode_state = initial_state();
    }
}

// GET command implementations
uint8_t OHandSerialAPI::Get_HAND_ProtocolVersion(uint8_t hand_id, uint8_t& major, uint8_t& minor, uint8_t* remote_err) {
    uint8_t out[2];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_PROTOCOL_VERSION, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_PROTOCOL_VERSION, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            minor = out[0];
            major = out[1];
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_FirmwareVersion(uint8_t hand_id, uint8_t& major, uint8_t& minor, 
                                                uint16_t& revision, uint8_t* remote_err) {
    uint8_t out[4];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FW_VERSION, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FW_VERSION, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            revision = out[0] | (out[1] << 8);
            minor = out[2];
            major = out[3];
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_HardwareVersion(uint8_t hand_id, uint8_t& hw_type, uint8_t& hw_ver, 
                                                uint16_t& boot_version, uint8_t* remote_err) {
    uint8_t out[4];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_HW_VERSION, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_HW_VERSION, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            hw_type = out[0];
            hw_ver = out[1];
            boot_version = (out[2] << 8) | out[3];
        }
    }
    return err;
}

// Due to length constraints, I'll create a simplified example showing the pattern
// The remaining GET/SET functions follow the same pattern as shown above

uint8_t OHandSerialAPI::Set_HAND_Finger_Pos(uint8_t hand_id, uint8_t finger_id, uint16_t pos, 
                                          uint8_t speed, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T) || !match_data_type(pos, UINT16_T) || 
        !match_data_type(speed, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[4];
    data[0] = finger_id;
    data[1] = pos & 0xFF;
    data[2] = (pos >> 8) & 0xFF;
    data[3] = speed;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_POS, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_POS, timeout, nullptr, 0, remote_err);
    }
    return err;
}

// Additional GET command implementations
uint8_t OHandSerialAPI::Get_HAND_CaliData(uint8_t hand_id, uint16_t* end_pos, uint16_t* start_pos, 
                                        uint8_t& motor_cnt, uint16_t* thumb_root_pos, 
                                        uint8_t& thumb_root_pos_cnt, uint8_t* remote_err) {
    uint8_t out[2 + 2 * MAX_MOTOR_CNT + 2 * MAX_MOTOR_CNT + 1 + 2 * MAX_THUMB_ROOT_POS];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_CALI_DATA, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_CALI_DATA, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            uint8_t motor_cnt_ret = out[0];
            uint8_t thumb_root_pos_cnt_ret = out[1];
            
            if (motor_cnt < motor_cnt_ret || thumb_root_pos_cnt < thumb_root_pos_cnt_ret) {
                return HAND_RESP_DATA_SIZE_TOO_BIG;
            }
            
            motor_cnt = motor_cnt_ret;
            thumb_root_pos_cnt = thumb_root_pos_cnt_ret;
            
            int idx = 2;
            if (end_pos) {
                for (int i = 0; i < motor_cnt_ret; i++) {
                    end_pos[i] = out[idx] | (out[idx + 1] << 8);
                    idx += 2;
                }
            } else {
                idx += 2 * motor_cnt_ret;
            }
            
            if (start_pos) {
                for (int i = 0; i < motor_cnt_ret; i++) {
                    start_pos[i] = out[idx] | (out[idx + 1] << 8);
                    idx += 2;
                }
            } else {
                idx += 2 * motor_cnt_ret;
            }
            
            if (thumb_root_pos) {
                for (int i = 0; i < thumb_root_pos_cnt_ret; i++) {
                    thumb_root_pos[i] = out[idx] | (out[idx + 1] << 8);
                    idx += 2;
                }
            }
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_PID(uint8_t hand_id, uint8_t finger_id, float& p, float& i, 
                                          float& d, float& g, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[1 + 4 + 4 + 4 + 4];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_PID, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_PID, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            std::memcpy(&p, &out[1], 4);
            std::memcpy(&i, &out[5], 4);
            std::memcpy(&d, &out[9], 4);
            std::memcpy(&g, &out[13], 4);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_CurrentLimit(uint8_t hand_id, uint8_t finger_id, 
                                                   uint16_t& current_limit, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[3];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_CURRENT_LIMIT, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_CURRENT_LIMIT, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            current_limit = out[1] | (out[2] << 8);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_Current(uint8_t hand_id, uint8_t finger_id, 
                                              uint16_t& current, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[3];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_CURRENT, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_CURRENT, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            current = out[1] | (out[2] << 8);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_ForceTarget(uint8_t hand_id, uint8_t finger_id, 
                                                  uint16_t& force_target, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[3];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_FORCE_TARGET, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_FORCE_TARGET, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            force_target = out[1] | (out[2] << 8);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_Force(uint8_t hand_id, uint8_t finger_id, 
                                            uint8_t& force_entry_cnt, uint8_t* force, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[1 + MAX_FORCE_ENTRIES * 2];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_FORCE, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_FORCE, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            if (finger_id != out[0]) {
                err = HAND_RESP_DATA_INVALID;
            } else {
                force_entry_cnt = out[1];
                if (force) {
                    for (int i = 0; i < force_entry_cnt; i++) {
                        force[i] = out[2 + i];
                    }
                }
            }
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_PosLimit(uint8_t hand_id, uint8_t finger_id, 
                                               uint16_t& low_limit, uint16_t& high_limit, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[5];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_POS_LIMIT, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_POS_LIMIT, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            low_limit = out[1] | (out[2] << 8);
            high_limit = out[3] | (out[4] << 8);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_PosAbs(uint8_t hand_id, uint8_t finger_id, 
                                             uint16_t& target_pos, uint16_t& current_pos, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[5];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_POS_ABS, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_POS_ABS, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            target_pos = out[1] | (out[2] << 8);
            current_pos = out[3] | (out[4] << 8);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_Pos(uint8_t hand_id, uint8_t finger_id, 
                                          uint16_t& target_pos, uint16_t& current_pos, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[5];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_POS, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_POS, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            target_pos = out[1] | (out[2] << 8);
            current_pos = out[3] | (out[4] << 8);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_Angle(uint8_t hand_id, uint8_t finger_id, 
                                            int16_t& target_angle, int16_t& current_angle, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[5];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_ANGLE, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_ANGLE, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            target_angle = static_cast<int16_t>(out[1] | (out[2] << 8));
            current_angle = static_cast<int16_t>(out[3] | (out[4] << 8));
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_ThumbRootPos(uint8_t hand_id, uint16_t& raw_encoder, 
                                             uint8_t& pos, uint8_t* remote_err) {
    uint8_t out[3];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_THUMB_ROOT_POS, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_THUMB_ROOT_POS, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            raw_encoder = out[0] | (out[1] << 8);
            pos = out[2];
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_PosAbsAll(uint8_t hand_id, uint16_t* target_pos, 
                                                uint16_t* current_pos, uint8_t& motor_cnt, uint8_t* remote_err) {
    uint8_t out[2 * MAX_MOTOR_CNT * 2];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_POS_ABS_ALL, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_POS_ABS_ALL, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            uint8_t byte_count = packet_data[3];
            uint8_t motor_cnt_ret = byte_count / (2 + 2);
            
            if (motor_cnt < motor_cnt_ret) {
                return HAND_RESP_DATA_SIZE_TOO_BIG;
            }
            
            motor_cnt = motor_cnt_ret;
            
            if (target_pos) {
                for (int i = 0; i < motor_cnt_ret; i++) {
                    target_pos[i] = out[2 * i] | (out[2 * i + 1] << 8);
                }
            }
            
            if (current_pos) {
                for (int i = 0; i < motor_cnt_ret; i++) {
                    current_pos[i] = out[2 * motor_cnt_ret + 2 * i] | (out[2 * motor_cnt_ret + 2 * i + 1] << 8);
                }
            }
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_PosAll(uint8_t hand_id, uint16_t* target_pos, 
                                             uint16_t* current_pos, uint8_t& motor_cnt, uint8_t* remote_err) {
    uint8_t out[2 * MAX_MOTOR_CNT * 2];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_POS_ALL, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_POS_ALL, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            uint8_t byte_count = packet_data[3];
            uint8_t motor_cnt_ret = byte_count / (2 + 2);
            
            if (motor_cnt < motor_cnt_ret) {
                return HAND_RESP_DATA_SIZE_TOO_BIG;
            }
            
            motor_cnt = motor_cnt_ret;
            
            if (target_pos) {
                for (int i = 0; i < motor_cnt_ret; i++) {
                    target_pos[i] = out[2 * i] | (out[2 * i + 1] << 8);
                }
            }
            
            if (current_pos) {
                for (int i = 0; i < motor_cnt_ret; i++) {
                    current_pos[i] = out[2 * motor_cnt_ret + 2 * i] | (out[2 * motor_cnt_ret + 2 * i + 1] << 8);
                }
            }
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_AngleAll(uint8_t hand_id, int16_t* target_angle, 
                                               int16_t* current_angle, uint8_t& motor_cnt, uint8_t* remote_err) {
    uint8_t out[2 * MAX_MOTOR_CNT * 2];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_ANGLE_ALL, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_ANGLE_ALL, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            uint8_t byte_count = packet_data[3];
            uint8_t motor_cnt_ret = byte_count / (2 + 2);
            
            if (motor_cnt < motor_cnt_ret) {
                return HAND_RESP_DATA_SIZE_TOO_BIG;
            }
            
            motor_cnt = motor_cnt_ret;
            
            if (target_angle) {
                for (int i = 0; i < motor_cnt_ret; i++) {
                    target_angle[i] = static_cast<int16_t>(out[2 * i] | (out[2 * i + 1] << 8));
                }
            }
            
            if (current_angle) {
                for (int i = 0; i < motor_cnt_ret; i++) {
                    current_angle[i] = static_cast<int16_t>(out[2 * motor_cnt_ret + 2 * i] | 
                                                            (out[2 * motor_cnt_ret + 2 * i + 1] << 8));
                }
            }
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_StopParams(uint8_t hand_id, uint8_t finger_id, uint16_t& speed, 
                                                 uint16_t& stop_current, uint16_t& stop_after_period, 
                                                 uint16_t& retry_interval, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[9];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_STOP_PARAMS, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_STOP_PARAMS, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            speed = out[1] | (out[2] << 8);
            stop_current = out[3] | (out[4] << 8);
            stop_after_period = out[5] | (out[6] << 8);
            retry_interval = out[7] | (out[8] << 8);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_ForcePID(uint8_t hand_id, uint8_t finger_id, float& p, 
                                               float& i, float& d, float& g, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id};
    uint8_t out[1 + 4 + 4 + 4 + 4];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_FINGER_FORCE_PID, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_FINGER_FORCE_PID, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS && out[0] == finger_id) {
            std::memcpy(&p, &out[1], 4);
            std::memcpy(&i, &out[5], 4);
            std::memcpy(&d, &out[9], 4);
            std::memcpy(&g, &out[13], 4);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_SelfTestLevel(uint8_t hand_id, uint8_t& self_test_level, uint8_t* remote_err) {
    uint8_t out[1];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_SELF_TEST_LEVEL, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_SELF_TEST_LEVEL, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            self_test_level = out[0];
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_BeepSwitch(uint8_t hand_id, uint8_t& beep_switch, uint8_t* remote_err) {
    uint8_t out[1];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_BEEP_SWITCH, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_BEEP_SWITCH, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            beep_switch = out[0];
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_ButtonPressedCnt(uint8_t hand_id, uint8_t& pressed_cnt, uint8_t* remote_err) {
    uint8_t out[1];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_BUTTON_PRESSED_CNT, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_BUTTON_PRESSED_CNT, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            pressed_cnt = out[0];
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_UID(uint8_t hand_id, uint32_t& uid_w0, uint32_t& uid_w1, 
                                   uint32_t& uid_w2, uint8_t* remote_err) {
    uint8_t out[12];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_UID, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_UID, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            uid_w0 = out[0] | (out[1] << 8) | (out[2] << 16) | (out[3] << 24);
            uid_w1 = out[4] | (out[5] << 8) | (out[6] << 16) | (out[7] << 24);
            uid_w2 = out[8] | (out[9] << 8) | (out[10] << 16) | (out[11] << 24);
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_BatteryVoltage(uint8_t hand_id, uint16_t& voltage, uint8_t* remote_err) {
    uint8_t out[2];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_BATTERY_VOLTAGE, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_BATTERY_VOLTAGE, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            voltage = out[0] | (out[1] << 8);
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_UsageStat(uint8_t hand_id, uint32_t& total_use_time, 
                                          uint32_t* total_open_times, uint8_t motor_cnt, uint8_t* remote_err) {
    uint8_t data[1] = {motor_cnt};
    uint8_t out[4 + 4 * MAX_MOTOR_CNT];
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_USAGE_STAT, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_USAGE_STAT, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            total_use_time = out[0] | (out[1] << 8) | (out[2] << 16) | (out[3] << 24);
            
            if (total_open_times) {
                for (int i = 0; i < MAX_MOTOR_CNT; i++) {
                    int idx = 4 + i * 4;
                    total_open_times[i] = out[idx] | (out[idx + 1] << 8) | 
                                         (out[idx + 2] << 16) | (out[idx + 3] << 24);
                }
            }
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_ManufactureData(uint8_t hand_id, uint8_t& sub_model, uint8_t& hw_revision,
                                               std::string& serial_number, std::string& customer_tag, 
                                               uint8_t* remote_err) {
    uint8_t out[26];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_MANUFACTURE_DATA, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_MANUFACTURE_DATA, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            sub_model = out[0];
            hw_revision = out[1];
            
            serial_number.clear();
            for (int i = 2; i < 18; i++) {
                serial_number += std::to_string(out[i]);
            }
            
            customer_tag.clear();
            for (int i = 18; i < 26; i++) {
                customer_tag += std::to_string(out[i]);
            }
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

uint8_t OHandSerialAPI::Get_HAND_Finger_SpeedCtrlParams(uint8_t hand_id, uint16_t& brake_distance, 
                                                      uint16_t& accel_distance, float& speed_ratio, 
                                                      uint8_t* remote_err) {
    uint8_t out[2 + 2 + 4];
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_GET_SPEED_CTRL_PARAMS, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_GET_SPEED_CTRL_PARAMS, timeout, out, sizeof(out), remote_err);
        if (err == HAND_RESP_SUCCESS) {
            brake_distance = out[0] | (out[1] << 8);
            accel_distance = out[2] | (out[3] << 8);
            std::memcpy(&speed_ratio, &out[4], 4);
        } else {
            err = HAND_RESP_DATA_INVALID;
        }
    }
    return err;
}

// SET command implementations
uint8_t OHandSerialAPI::HAND_Reset(uint8_t hand_id, uint8_t mode, uint8_t* remote_err) {
    if (!match_data_type(mode, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {mode};
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_RESET, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_RESET, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::HAND_PowerOff(uint8_t hand_id, uint8_t* remote_err) {
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_POWER_OFF, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_POWER_OFF, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_ID(uint8_t hand_id, uint8_t new_id, uint8_t* remote_err) {
    if (!match_data_type(new_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {new_id};
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_NODE_ID, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_NODE_ID, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::HAND_Calibrate(uint8_t hand_id, uint16_t key, uint8_t* remote_err) {
    uint8_t data[2];
    data[0] = key & 0xFF;
    data[1] = (key >> 8) & 0xFF;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_CALIBRATE, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_CALIBRATE, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_CaliData(uint8_t hand_id, const uint16_t* end_pos, const uint16_t* start_pos,
                                         uint8_t motor_cnt, const uint16_t* thumb_root_pos, 
                                         uint8_t thumb_root_pos_cnt, uint8_t* remote_err) {
    if (!match_data_type(motor_cnt, UINT8_T) || !match_data_type(thumb_root_pos_cnt, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1 + 2 * MAX_MOTOR_CNT + 2 * MAX_MOTOR_CNT + 1 + 2 * MAX_THUMB_ROOT_POS];
    int p_data = 0;
    
    data[p_data++] = motor_cnt;
    
    for (int i = 0; i < motor_cnt; i++) {
        data[p_data++] = end_pos[i] & 0xFF;
        data[p_data++] = (end_pos[i] >> 8) & 0xFF;
    }
    
    for (int i = 0; i < motor_cnt; i++) {
        data[p_data++] = start_pos[i] & 0xFF;
        data[p_data++] = (start_pos[i] >> 8) & 0xFF;
    }
    
    data[p_data++] = thumb_root_pos_cnt;
    
    for (int i = 0; i < thumb_root_pos_cnt; i++) {
        data[p_data++] = thumb_root_pos[i] & 0xFF;
        data[p_data++] = (thumb_root_pos[i] >> 8) & 0xFF;
    }
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_CALI_DATA, data, p_data);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_CALI_DATA, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_PID(uint8_t hand_id, uint8_t finger_id, float p, float i, 
                                          float d, float g, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1 + 4 + 4 + 4 + 4];
    data[0] = finger_id;
    std::memcpy(&data[1], &p, 4);
    std::memcpy(&data[5], &i, 4);
    std::memcpy(&data[9], &d, 4);
    std::memcpy(&data[13], &g, 4);
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_PID, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_PID, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_CurrentLimit(uint8_t hand_id, uint8_t finger_id, 
                                                   uint16_t current_limit, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T) || !match_data_type(current_limit, UINT16_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[3];
    data[0] = finger_id;
    data[1] = current_limit & 0xFF;
    data[2] = (current_limit >> 8) & 0xFF;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_CURRENT_LIMIT, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_CURRENT_LIMIT, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_ForceTarget(uint8_t hand_id, uint8_t finger_id, 
                                                  uint16_t force_limit, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T) || !match_data_type(force_limit, UINT16_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[3];
    data[0] = finger_id;
    data[1] = force_limit & 0xFF;
    data[2] = (force_limit >> 8) & 0xFF;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_FORCE_TARGET, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_FORCE_TARGET, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_PosLimit(uint8_t hand_id, uint8_t finger_id, uint16_t pos_limit_low,
                                               uint16_t pos_limit_high, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T) || !match_data_type(pos_limit_low, UINT16_T) ||
        !match_data_type(pos_limit_high, UINT16_T) || pos_limit_low > pos_limit_high) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[5];
    data[0] = finger_id;
    data[1] = pos_limit_low & 0xFF;
    data[2] = (pos_limit_low >> 8) & 0xFF;
    data[3] = pos_limit_high & 0xFF;
    data[4] = (pos_limit_high >> 8) & 0xFF;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_POS_LIMIT, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_POS_LIMIT, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::HAND_FingerStart(uint8_t hand_id, uint8_t finger_id_bits, uint8_t* remote_err) {
    if (!match_data_type(finger_id_bits, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id_bits};
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_FINGER_START, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_FINGER_START, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::HAND_FingerStop(uint8_t hand_id, uint8_t finger_id_bits, uint8_t* remote_err) {
    if (!match_data_type(finger_id_bits, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {finger_id_bits};
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_FINGER_STOP, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_FINGER_STOP, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_PosAbs(uint8_t hand_id, uint8_t finger_id, uint16_t raw_pos, 
                                             uint8_t speed, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T) || !match_data_type(raw_pos, UINT16_T) || 
        !match_data_type(speed, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[4];
    data[0] = finger_id;
    data[1] = raw_pos & 0xFF;
    data[2] = (raw_pos >> 8) & 0xFF;
    data[3] = speed;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_POS_ABS, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_POS_ABS, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_Angle(uint8_t hand_id, uint8_t finger_id, int16_t angle, 
                                            uint8_t speed, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T) || !match_data_type(angle, INT16_T) || 
        !match_data_type(speed, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[4];
    data[0] = finger_id;
    data[1] = angle & 0xFF;
    data[2] = (angle >> 8) & 0xFF;
    data[3] = speed;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_ANGLE, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_ANGLE, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_ThumbRootPos(uint8_t hand_id, uint8_t pos, uint8_t speed, uint8_t* remote_err) {
    if (!match_data_type(pos, UINT8_T) || !match_data_type(speed, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[2];
    data[0] = pos;
    data[1] = speed;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_THUMB_ROOT_POS, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_THUMB_ROOT_POS, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_PosAbsAll(uint8_t hand_id, const uint16_t* raw_pos, 
                                                const uint8_t* speed, uint8_t motor_cnt, uint8_t* remote_err) {
    if (!match_data_type(motor_cnt, UINT8_T) || motor_cnt > MAX_MOTOR_CNT) {
        return HAND_RESP_DATA_INVALID;
    }
    
    // Validate arrays
    for (int i = 0; i < motor_cnt; i++) {
        if (!match_data_type(raw_pos[i], UINT16_T) || !match_data_type(speed[i], UINT8_T)) {
            return HAND_RESP_DATA_INVALID;
        }
    }
    
    uint8_t data[3 * MAX_MOTOR_CNT];
    int p_data = 0;
    
    for (int i = 0; i < motor_cnt; i++) {
        data[p_data++] = raw_pos[i] & 0xFF;
        data[p_data++] = (raw_pos[i] >> 8) & 0xFF;
        data[p_data++] = speed[i];
    }
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_POS_ABS_ALL, data, p_data);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_POS_ABS_ALL, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_PosAll(uint8_t hand_id, const uint16_t* pos, const uint8_t* speed,
                                             uint8_t motor_cnt, uint8_t* remote_err) {
    if (!match_data_type(motor_cnt, UINT8_T) || motor_cnt > MAX_MOTOR_CNT) {
        return HAND_RESP_DATA_INVALID;
    }
    
    // Validate arrays
    for (int i = 0; i < motor_cnt; i++) {
        if (!match_data_type(pos[i], UINT16_T) || !match_data_type(speed[i], UINT8_T)) {
            return HAND_RESP_DATA_INVALID;
        }
    }
    
    uint8_t data[3 * MAX_MOTOR_CNT];
    int p_data = 0;
    
    for (int i = 0; i < motor_cnt; i++) {
        data[p_data++] = pos[i] & 0xFF;
        data[p_data++] = (pos[i] >> 8) & 0xFF;
        data[p_data++] = speed[i];
    }
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_POS_ALL, data, p_data);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_POS_ALL, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_AngleAll(uint8_t hand_id, const int16_t* angle, const uint8_t* speed,
                                               uint8_t motor_cnt, uint8_t* remote_err) {
    if (!match_data_type(motor_cnt, UINT8_T) || motor_cnt > MAX_MOTOR_CNT) {
        return HAND_RESP_DATA_INVALID;
    }
    
    // Validate arrays
    for (int i = 0; i < motor_cnt; i++) {
        if (!match_data_type(angle[i], INT16_T) || !match_data_type(speed[i], UINT8_T)) {
            return HAND_RESP_DATA_INVALID;
        }
    }
    
    uint8_t data[3 * MAX_MOTOR_CNT];
    int p_data = 0;
    
    for (int i = 0; i < motor_cnt; i++) {
        data[p_data++] = angle[i] & 0xFF;
        data[p_data++] = (angle[i] >> 8) & 0xFF;
        data[p_data++] = speed[i];
    }
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_ANGLE_ALL, data, p_data);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_ANGLE_ALL, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_StopParams(uint8_t hand_id, uint8_t finger_id, uint16_t speed, 
                                                 uint16_t stop_current, uint16_t stop_after_period, 
                                                 uint16_t retry_interval, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T) || !match_data_type(speed, UINT16_T) ||
        !match_data_type(stop_current, UINT16_T) || !match_data_type(stop_after_period, UINT16_T) ||
        !match_data_type(retry_interval, UINT16_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1 + 2 + 2 + 2 + 2];
    data[0] = finger_id;
    data[1] = speed & 0xFF;
    data[2] = (speed >> 8) & 0xFF;
    data[3] = stop_current & 0xFF;
    data[4] = (stop_current >> 8) & 0xFF;
    data[5] = stop_after_period & 0xFF;
    data[6] = (stop_after_period >> 8) & 0xFF;
    data[7] = retry_interval & 0xFF;
    data[8] = (retry_interval >> 8) & 0xFF;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_STOP_PARAMS, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_STOP_PARAMS, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_ForcePID(uint8_t hand_id, uint8_t finger_id, float p, float i,
                                               float d, float g, uint8_t* remote_err) {
    if (!match_data_type(finger_id, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1 + 4 + 4 + 4 + 4];
    data[0] = finger_id;
    std::memcpy(&data[1], &p, 4);
    std::memcpy(&data[5], &i, 4);
    std::memcpy(&data[9], &d, 4);
    std::memcpy(&data[13], &g, 4);
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_FORCE_PID, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_FINGER_FORCE_PID, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::HAND_ResetForce(uint8_t hand_id, uint8_t* remote_err) {
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_RESET_FORCE, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_RESET_FORCE, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Custom(uint8_t hand_id, uint8_t* data, size_t send_data_size, uint8_t* remote_err) {
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_CUSTOM, data, send_data_size);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_CUSTOM, timeout, data, send_data_size, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_SelfTestLevel(uint8_t hand_id, uint8_t self_test_level, uint8_t* remote_err) {
    if (!match_data_type(self_test_level, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {self_test_level};
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_SELF_TEST_LEVEL, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_SELF_TEST_LEVEL, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_BeepSwitch(uint8_t hand_id, uint8_t beep_on, uint8_t* remote_err) {
    if (!match_data_type(beep_on, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {beep_on};
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_BEEP_SWITCH, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_BEEP_SWITCH, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::HAND_Beep(uint8_t hand_id, uint16_t duration, uint8_t* remote_err) {
    if (!match_data_type(duration, UINT16_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[2];
    data[0] = duration & 0xFF;
    data[1] = (duration >> 8) & 0xFF;
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_BEEP, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_BEEP, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_ButtonPressedCnt(uint8_t hand_id, uint8_t pressed_cnt, uint8_t* remote_err) {
    if (!match_data_type(pressed_cnt, UINT8_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[1] = {pressed_cnt};
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_BUTTON_PRESSED_CNT, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_BUTTON_PRESSED_CNT, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::HAND_StartInit(uint8_t hand_id, uint8_t* remote_err) {
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_START_INIT, nullptr, 0);
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_START_INIT, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_ManufactureData(uint8_t hand_id, uint16_t key, uint8_t sub_model, 
                                                uint8_t hw_revision, const uint8_t* serial_number, 
                                                const uint8_t* customer_tag, uint8_t* remote_err) {
    uint8_t data[28];
    data[0] = key & 0xFF;
    data[1] = (key >> 8) & 0xFF;
    data[2] = sub_model;
    data[3] = hw_revision;
    
    std::memcpy(&data[4], serial_number, 16);
    std::memcpy(&data[20], customer_tag, 8);
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_MANUFACTURE_DATA, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_MANUFACTURE_DATA, timeout, nullptr, 0, remote_err);
    }
    return err;
}

uint8_t OHandSerialAPI::Set_HAND_Finger_SpeedCtrlParams(uint8_t hand_id, uint16_t brake_distance, 
                                                      uint16_t accel_distance, float speed_ratio, 
                                                      uint8_t* remote_err) {
    if (!match_data_type(brake_distance, UINT16_T) || !match_data_type(accel_distance, UINT16_T)) {
        return HAND_RESP_DATA_INVALID;
    }
    
    uint8_t data[8];
    data[0] = brake_distance & 0xFF;
    data[1] = (brake_distance >> 8) & 0xFF;
    data[2] = accel_distance & 0xFF;
    data[3] = (accel_distance >> 8) & 0xFF;
    std::memcpy(&data[4], &speed_ratio, 4);
    
    uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_SPEED_CTRL_PARAMS, data, sizeof(data));
    if (err == HAND_RESP_SUCCESS) {
        err = Get_HAND_Response(hand_id, HAND_CMD_SET_SPEED_CTRL_PARAMS, timeout, nullptr, 0, remote_err);
    }
    return err;
}