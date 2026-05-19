#include "rohand_can_protocol.h"
#include <cstring>
#include <chrono>
#include <thread>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>
#include <fcntl.h>

OHandContext::OHandContext(int can_socket, int timeout_ms, uint8_t address_master)
    : can_socket_(can_socket),
      address_master_(address_master),
      timeout_(timeout_ms),
      is_whole_packet_(false),
      decode_state_(WAIT_ON_HEADER_0),
      packet_data_(MAX_PROTOCOL_DATA_SIZE + 5),
      send_buf_(MAX_PROTOCOL_DATA_SIZE + 7),
      byte_count_(0) {
}

OHandContext::~OHandContext() {
    if (can_socket_ >= 0) {
        close(can_socket_);
    }
}

void OHandContext::acquire_lock() {
    lock_.lock();
}

void OHandContext::release_lock() {
    lock_.unlock();
}

uint8_t OHandContext::calc_lrc(const uint8_t* data, size_t len) {
    uint8_t lrc = 0;
    for (size_t i = 0; i < len; i++) {
        lrc ^= data[i];
    }
    return lrc;
}

void OHandContext::reset_decoder() {
    decode_state_ = WAIT_ON_HEADER_0;
    is_whole_packet_ = false;
}

uint8_t OHandContext::send_cmd(uint8_t addr, uint8_t cmd, const std::vector<uint8_t>* data) {
    if (can_socket_ < 0) {
        return HAND_RESP_INVALID_CONTEXT;
    }

    size_t nb_data = 0;
    if (data != nullptr) {
        nb_data = data->size();
        if (nb_data >= MAX_PROTOCOL_DATA_SIZE) {
            return HAND_RESP_DATA_SIZE_TOO_BIG;
        }
    }

    send_buf_[0] = 0x55;
    send_buf_[1] = 0xAA;
    send_buf_[2] = addr;
    send_buf_[3] = address_master_;
    send_buf_[4] = cmd;
    send_buf_[5] = nb_data;

    if (data != nullptr) {
        for (size_t i = 0; i < nb_data; i++) {
            send_buf_[6 + i] = (*data)[i];
        }
    }

    uint8_t lrc = calc_lrc(&send_buf_[2], 4 + nb_data);
    send_buf_[nb_data + 6] = lrc;

    reset_decoder();

    // Send via CAN - split into multiple frames if needed
    struct can_frame frame;
    frame.can_id = addr;
    frame.can_dlc = 8;

    size_t total_len = nb_data + 7;
    size_t offset = 0;

    while (offset < total_len) {
        size_t chunk_size = std::min(size_t(8), total_len - offset);
        frame.can_dlc = chunk_size;
        memcpy(frame.data, &send_buf_[offset], chunk_size);

        if (write(can_socket_, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
            return HAND_RESP_INVALID_CONTEXT;
        }

        offset += chunk_size;
    }

    return HAND_RESP_SUCCESS;
}

void OHandContext::on_data(uint8_t data) {
    if (is_whole_packet_) {
        return;
    }

    switch (decode_state_) {
        case WAIT_ON_HEADER_0:
            if (data == 0x55) {
                decode_state_ = WAIT_ON_HEADER_1;
            }
            break;

        case WAIT_ON_HEADER_1:
            decode_state_ = (data == 0xAA) ? WAIT_ON_ADDRESSED_NODE_ID : WAIT_ON_HEADER_0;
            break;

        case WAIT_ON_ADDRESSED_NODE_ID:
            packet_data_[NODE_ID_BYTE_NUM] = data;
            decode_state_ = WAIT_ON_OWN_NODE_ID;
            break;

        case WAIT_ON_OWN_NODE_ID:
            packet_data_[OWN_ID_BYTE_NUM] = data;
            decode_state_ = WAIT_ON_COMMAND_ID;
            break;

        case WAIT_ON_COMMAND_ID:
            packet_data_[CMD_ID_BYTE_NUM] = data;
            decode_state_ = WAIT_ON_BYTE_COUNT;
            break;

        case WAIT_ON_BYTE_COUNT:
            packet_data_[DATA_CNT_BYTE_NUM] = data;
            byte_count_ = data;

            if (byte_count_ > MAX_PROTOCOL_DATA_SIZE) {
                decode_state_ = WAIT_ON_HEADER_0;
            } else if (byte_count_ > 0) {
                decode_state_ = WAIT_ON_DATA;
            } else {
                decode_state_ = WAIT_ON_LRC;
            }
            break;

        case WAIT_ON_DATA:
            packet_data_[DATA_START_BYTE_NUM + packet_data_[DATA_CNT_BYTE_NUM] - byte_count_] = data;
            byte_count_--;
            if (byte_count_ == 0) {
                decode_state_ = WAIT_ON_LRC;
            }
            break;

        case WAIT_ON_LRC:
            packet_data_[DATA_START_BYTE_NUM + packet_data_[DATA_CNT_BYTE_NUM]] = data;
            if (packet_data_[NODE_ID_BYTE_NUM] == address_master_) {
                is_whole_packet_ = true;
            }
            decode_state_ = WAIT_ON_HEADER_0;
            break;

        default:
            decode_state_ = WAIT_ON_HEADER_0;
            break;
    }
}

uint8_t OHandContext::get_response(uint8_t addr, uint8_t cmd, int timeout_ms, 
                                   std::vector<uint8_t>& resp_bytes, uint8_t* remote_err) {
    if (can_socket_ < 0) {
        return HAND_RESP_INVALID_CONTEXT;
    }

    auto start = std::chrono::steady_clock::now();
    auto timeout = std::chrono::milliseconds(timeout_ms);

    while (!is_whole_packet_) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));

        // Check for CAN data
        struct can_frame frame;
        fd_set readfds;
        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 1000; // 1ms

        FD_ZERO(&readfds);
        FD_SET(can_socket_, &readfds);

        int ret = select(can_socket_ + 1, &readfds, nullptr, nullptr, &tv);
        if (ret > 0 && FD_ISSET(can_socket_, &readfds)) {
            ssize_t nbytes = read(can_socket_, &frame, sizeof(struct can_frame));
            if (nbytes > 0) {
                for (int i = 0; i < frame.can_dlc; i++) {
                    on_data(frame.data[i]);
                }
            }
        }

        if (is_whole_packet_) {
            break;
        }

        auto now = std::chrono::steady_clock::now();
        if (now - start >= timeout) {
            reset_decoder();
            return HAND_RESP_TIMEOUT;
        }
    }

    // Validate LRC
    uint8_t lrc = calc_lrc(packet_data_.data(), packet_data_[DATA_CNT_BYTE_NUM] + 4);
    if (lrc != packet_data_[DATA_START_BYTE_NUM + packet_data_[DATA_CNT_BYTE_NUM]]) {
        is_whole_packet_ = false;
        return ERR_PROTOCOL_WRONG_LRC;
    }

    // Check for error
    if ((packet_data_[CMD_ID_BYTE_NUM] & CMD_ERROR_MASK) != 0) {
        if (remote_err) {
            *remote_err = packet_data_[DATA_START_BYTE_NUM];
        }
        return HAND_RESP_HAND_ERROR;
    }

    // Check address
    if (packet_data_[OWN_ID_BYTE_NUM] != addr && addr != 0xFF) {
        is_whole_packet_ = false;
        return HAND_RESP_UNMATCHED_ADDR;
    }

    // Check command
    if (packet_data_[CMD_ID_BYTE_NUM] != cmd) {
        is_whole_packet_ = false;
        return HAND_RESP_UNMATCHED_CMD;
    }

    // Copy response data
    uint8_t packet_byte_count = packet_data_[DATA_CNT_BYTE_NUM];
    resp_bytes.clear();
    resp_bytes.insert(resp_bytes.end(),
                     packet_data_.begin() + DATA_START_BYTE_NUM,
                     packet_data_.begin() + DATA_START_BYTE_NUM + packet_byte_count);

    is_whole_packet_ = false;
    return HAND_RESP_SUCCESS;
}

OHandProtocol::OHandProtocol(OHandContext* ctx) : ctx_(ctx) {
}

uint8_t OHandProtocol::get_protocol_version(uint8_t hand_id, uint8_t* major, 
                                            uint8_t* minor, uint8_t* remote_err) {
    ctx_->acquire_lock();

    uint8_t err = ctx_->send_cmd(hand_id, HAND_CMD_GET_PROTOCOL_VERSION);

    if (err == HAND_RESP_SUCCESS) {
        std::vector<uint8_t> ver;
        err = ctx_->get_response(hand_id, HAND_CMD_GET_PROTOCOL_VERSION, 
                                ctx_->timeout_, ver, remote_err);

        if (err == HAND_RESP_SUCCESS && ver.size() >= 2) {
            *minor = ver[0];
            *major = ver[1];
        }
    }

    ctx_->release_lock();
    return err;
}


// =================
bool OHandProtocol::match_data_type(int32_t data, DataType type) {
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

bool OHandProtocol::match_list_type(const std::vector<int32_t>& data, DataType type) {
    for (auto item : data) {
        if (!match_data_type(item, type)) {
            return false;
        }
    }
    return true;
}

// uint8_t OHandProtocol::set_finger_pos(uint8_t hand_id, uint8_t finger_id, uint16_t pos, 
//                                           uint8_t speed, uint8_t* remote_err) {
//     if (!match_data_type(finger_id, UINT8_T) || !match_data_type(pos, UINT16_T) || 
//         !match_data_type(speed, UINT8_T)) {
//         return HAND_RESP_DATA_INVALID;
//     }
//     // uint8_t data[4];
//     // data[0] = finger_id;
//     // data[1] = pos & 0xFF;
//     // data[2] = (pos >> 8) & 0xFF;
//     // data[3] = speed;
//     // uint8_t err = HAND_SendCmd(hand_id, HAND_CMD_SET_FINGER_POS, data, sizeof(data));
//     // if (err == HAND_RESP_SUCCESS) {
//     //     err = HAND_GetResponse(hand_id, HAND_CMD_SET_FINGER_POS, timeout, nullptr, 0, remote_err);
//     // }

//     // std::vector<uint8_t> data {
//     //     finger_id,
//     //     (pos & 0xFF),
//     //     (pos >> 8) & 0xFF,
//     //     speed
//     // };

//     std::vector<uint8_t> data {
//         finger_id, 
//         static_cast<uint8_t>(pos & 0xFF), 
//         static_cast<uint8_t>((pos >> 8) & 0xFF), 
//         speed,
//     };

//     ctx_->acquire_lock();

//     uint8_t err = ctx_->send_cmd(hand_id, HAND_CMD_GET_PROTOCOL_VERSION, &data);

//     if (err == HAND_RESP_SUCCESS) {
//         std::vector<uint8_t> ver;
//         err = ctx_->get_response(hand_id, HAND_CMD_GET_PROTOCOL_VERSION, 
//                                 ctx_->timeout_, ver, remote_err);

//         if (err == HAND_RESP_SUCCESS && ver.size() >= 2) {
//             *minor = ver[0];
//             *major = ver[1];
//         }
//     }

//     ctx_->release_lock();
//     return err;
// }
// ===========+++++++++++++======

uint8_t OHandProtocol::set_custom(uint8_t hand_id,
                                  const std::vector<uint16_t>* speed,
                                  const std::vector<uint16_t>* position,
                                  const std::vector<float>* angle,
                                  uint8_t get_flag,
                                  std::vector<float>* out_position,
                                  std::vector<float>* out_angle,
                                  std::vector<float>* out_current,
                                  std::vector<float>* out_force,
                                  std::vector<uint8_t>* out_status,
                                  uint8_t* remote_err) {
    uint8_t data_flag = get_flag;
    std::vector<uint8_t> data;
    data.push_back(0); // Placeholder for flag

    if (speed != nullptr) {
        data_flag |= SUB_CMD_SET_SPEED;
        for (auto val : *speed) {
            uint16_t value = clamp(val, uint16_t(0), uint16_t(65535));
            data.push_back(value & 0xFF);
            data.push_back((value >> 8) & 0xFF);
        }
    }

    if (position != nullptr) {
        data_flag |= SUB_CMD_SET_POS;
        for (auto val : *position) {
            uint16_t value = clamp(val, uint16_t(0), uint16_t(65535));
            data.push_back(value & 0xFF);
            data.push_back((value >> 8) & 0xFF);
        }
    }

    if (angle != nullptr) {
        data_flag |= SUB_CMD_SET_ANGLE;
        for (auto val : *angle) {
            int32_t value = static_cast<int32_t>(val * 100);
            if (value < 0) {
                value += 65536;
            }
            uint16_t uvalue = clamp(static_cast<uint16_t>(value), uint16_t(0), uint16_t(65535));
            data.push_back(uvalue & 0xFF);
            data.push_back((uvalue >> 8) & 0xFF);
        }
    }

    data[0] = data_flag;

    ctx_->acquire_lock();

    uint8_t err = ctx_->send_cmd(hand_id, HAND_CMD_SET_CUSTOM, &data);

    if (err == HAND_RESP_SUCCESS) {
        err = ctx_->get_response(hand_id, HAND_CMD_SET_CUSTOM, ctx_->timeout_, data, remote_err);
    }

    ctx_->release_lock();

    if (err != HAND_RESP_SUCCESS) {
        return err;
    }

    // Parse response
    size_t data_entry = 0;
    if (data_flag & SUB_CMD_GET_POS) data_entry += 2;
    if (data_flag & SUB_CMD_GET_ANGLE) data_entry += 2;
    if (data_flag & SUB_CMD_GET_CURRENT) data_entry += 2;
    if (data_flag & SUB_CMD_GET_FORCE) data_entry += 2;
    if (data_flag & SUB_CMD_GET_STATUS) data_entry += 1;

    if (data_entry == 0) {
        return HAND_RESP_SUCCESS;
    }

    size_t motor_cnt = data.size() / data_entry;
    if (motor_cnt * data_entry != data.size()) {
        return HAND_RESP_DATA_INVALID;
    }

    size_t offset = 0;

    if ((data_flag & SUB_CMD_GET_POS) && out_position) {
        out_position->clear();
        for (size_t i = 0; i < motor_cnt; i++) {
            uint16_t value = data[offset] | (data[offset + 1] << 8);
            out_position->push_back(static_cast<float>(value));
            offset += 2;
        }
    } else if (data_flag & SUB_CMD_GET_POS) {
        offset += motor_cnt * 2;
    }

    if ((data_flag & SUB_CMD_GET_ANGLE) && out_angle) {
        out_angle->clear();
        for (size_t i = 0; i < motor_cnt; i++) {
            uint16_t value = data[offset] | (data[offset + 1] << 8);
            out_angle->push_back(static_cast<float>(value));
            offset += 2;
        }
    } else if (data_flag & SUB_CMD_GET_ANGLE) {
        offset += motor_cnt * 2;
    }

    if ((data_flag & SUB_CMD_GET_CURRENT) && out_current) {
        out_current->clear();
        for (size_t i = 0; i < motor_cnt; i++) {
            uint16_t value = data[offset] | (data[offset + 1] << 8);
            out_current->push_back(static_cast<float>(value));
            offset += 2;
        }
    } else if (data_flag & SUB_CMD_GET_CURRENT) {
        offset += motor_cnt * 2;
    }

    if ((data_flag & SUB_CMD_GET_FORCE) && out_force) {
        out_force->clear();
        for (size_t i = 0; i < motor_cnt; i++) {
            uint16_t value = data[offset] | (data[offset + 1] << 8);
            out_force->push_back(static_cast<float>(value));
            offset += 2;
        }
    } else if (data_flag & SUB_CMD_GET_FORCE) {
        offset += motor_cnt * 2;
    }

    if ((data_flag & SUB_CMD_GET_STATUS) && out_status) {
        out_status->clear();
        for (size_t i = 0; i < motor_cnt; i++) {
            out_status->push_back(data[offset]);
            offset += 1;
        }
    }

    return HAND_RESP_SUCCESS;
}