#ifndef CAN_INTERFACE_H
#define CAN_INTERFACE_H

#include <cstdint>
#include <string>
#include <linux/can.h>
#include <linux/can/raw.h>

class OHandSerialAPI;

class CANInterface {
private:
    int socket_fd;
    std::string device_name;
    uint32_t baudrate;
    uint64_t start_time_ms;

public:
    CANInterface();
    ~CANInterface();
    
    // Initialize CAN interface
    bool init(const std::string& port_name, uint32_t baudrate);
    
    // Close CAN interface
    void close();
    
    // Check if interface is open
    bool is_open() const { return socket_fd >= 0; }
    
    // Send CAN frame
    int send(uint32_t can_id, const uint8_t* data, size_t length);
    
    // Receive CAN frame (non-blocking with timeout)
    bool recv(can_frame& frame, uint32_t timeout_ms = 5);
    
    // Get socket file descriptor
    int get_fd() const { return socket_fd; }
};

// Helper functions for OHandSerialAPI integration
int send_data_impl(uint8_t addr, const uint8_t* data, size_t length, void* context);
void recv_data_impl(void* context, OHandSerialAPI* api_instance);
uint64_t get_milli_seconds_impl();
void delay_milli_seconds_impl(uint32_t ms);

#endif // CAN_INTERFACE_H