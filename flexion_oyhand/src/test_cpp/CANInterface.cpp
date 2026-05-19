#include "CANInterface.h"
#include "OHandSerialAPI.h"
#include <iostream>
#include <cstring>
#include <unistd.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <chrono>
#include <thread>
#include <fcntl.h>

// Global start time for timing functions
static auto g_start_time = std::chrono::steady_clock::now();

CANInterface::CANInterface() : socket_fd(-1), baudrate(0) {
    auto now = std::chrono::steady_clock::now();
    start_time_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        now.time_since_epoch()).count();
}

CANInterface::~CANInterface() {
    close();
}

bool CANInterface::init(const std::string& port_name, uint32_t baudrate_val) {
    try {
        // Parse port number
        int port_num = std::stoi(port_name);
        if (port_num < 0 || port_num > 16) {
            std::cerr << "\nError: Invalid port number " << port_name 
                     << ", must be between 0 and 16" << std::endl;
            return false;
        }
        
        // Validate baudrate
        if (baudrate_val != 250000 && baudrate_val != 500000 && baudrate_val != 1000000) {
            std::cerr << "\nError: Unsupported baudrate " << baudrate_val 
                     << ", must be 250000, 500000, or 1000000" << std::endl;
            return false;
        }
        
        device_name = "can" + std::to_string(port_num);
        baudrate = baudrate_val;
        
        // Create socket
        socket_fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (socket_fd < 0) {
            std::cerr << "\nError: Failed to create CAN socket" << std::endl;
            return false;
        }
        
        // Get interface index
        struct ifreq ifr;
        std::strcpy(ifr.ifr_name, device_name.c_str());
        if (ioctl(socket_fd, SIOCGIFINDEX, &ifr) < 0) {
            std::cerr << "\nError: CAN interface " << device_name 
                     << " not found. Make sure it's configured with: sudo ip link set " 
                     << device_name << " up type can bitrate " << baudrate << std::endl;
            ::close(socket_fd);
            socket_fd = -1;
            return false;
        }
        
        // Bind socket
        struct sockaddr_can addr;
        std::memset(&addr, 0, sizeof(addr));
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        
        if (bind(socket_fd, (struct sockaddr*)&addr, sizeof(addr)) < 0) {
            std::cerr << "\nError: Failed to bind CAN socket" << std::endl;
            ::close(socket_fd);
            socket_fd = -1;
            return false;
        }
        
        // Set non-blocking mode
        int flags = fcntl(socket_fd, F_GETFL, 0);
        fcntl(socket_fd, F_SETFL, flags | O_NONBLOCK);
        
        std::cout << "\nCAN bus initialized successfully: port=" << device_name 
                 << ", baudrate=" << baudrate << std::endl;
        return true;
        
    } catch (const std::exception& e) {
        std::cerr << "\nError: Initialization failed: " << e.what() << std::endl;
        return false;
    }
}

void CANInterface::close() {
    if (socket_fd >= 0) {
        ::close(socket_fd);
        socket_fd = -1;
    }
}

int CANInterface::send(uint32_t can_id, const uint8_t* data, size_t length) {
    if (socket_fd < 0) {
        std::cerr << "Error: CAN interface not initialized" << std::endl;
        return -1;
    }
    
    struct can_frame frame;
    std::memset(&frame, 0, sizeof(frame));
    
    frame.can_id = can_id;
    frame.can_dlc = (length > 8) ? 8 : length;
    std::memcpy(frame.data, data, frame.can_dlc);
    
    ssize_t nbytes = write(socket_fd, &frame, sizeof(frame));
    if (nbytes != sizeof(frame)) {
        std::cerr << "CAN send failed" << std::endl;
        return -1;
    }
    
    return 0;
}

bool CANInterface::recv(can_frame& frame, uint32_t timeout_ms) {
    if (socket_fd < 0) {
        return false;
    }
    
    fd_set read_fds;
    FD_ZERO(&read_fds);
    FD_SET(socket_fd, &read_fds);
    
    struct timeval timeout;
    timeout.tv_sec = timeout_ms / 1000;
    timeout.tv_usec = (timeout_ms % 1000) * 1000;
    
    int ret = select(socket_fd + 1, &read_fds, nullptr, nullptr, &timeout);
    if (ret > 0 && FD_ISSET(socket_fd, &read_fds)) {
        ssize_t nbytes = read(socket_fd, &frame, sizeof(frame));
        if (nbytes == sizeof(frame)) {
            return true;
        }
    }
    
    return false;
}

// Implementation of helper functions
int send_data_impl(uint8_t addr, const uint8_t* data, size_t length, void* context) {
    if (!context) {
        std::cerr << "Error: null context" << std::endl;
        return 1;
    }
    
    CANInterface* can_interface = static_cast<CANInterface*>(context);
    if (!can_interface->is_open()) {
        std::cerr << "Error: CAN bus not properly initialized" << std::endl;
        return 1;
    }
    
    try {
        // Send data in frames, max 8 bytes per frame
        for (size_t i = 0; i < length; i += 8) {
            size_t current_size = std::min(size_t(8), length - i);
            
            if (can_interface->send(addr, data + i, current_size) != 0) {
                return 1;
            }
        }
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "Send exception: " << e.what() << std::endl;
        return 1;
    }
}

void recv_data_impl(void* context, OHandSerialAPI* api_instance) {
    if (!context || !api_instance) {
        return;
    }
    
    CANInterface* can_interface = static_cast<CANInterface*>(context);
    if (!can_interface->is_open()) {
        return;
    }
    
    try {
        can_frame frame;
        if (can_interface->recv(frame, 5)) {
            // If the message is sent to the master device (ID 0x01), process it
            if (frame.can_id == 0x01) {
                for (int i = 0; i < frame.can_dlc; i++) {
                    api_instance->HAND_OnData(frame.data[i]);
                }
            }
        }
    } catch (const std::exception& e) {
        std::cerr << "Receive exception: " << e.what() << std::endl;
    }
}

uint64_t get_milli_seconds_impl() {
    auto now = std::chrono::steady_clock::now();
    auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - g_start_time);
    return elapsed.count();
}

void delay_milli_seconds_impl(uint32_t ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}