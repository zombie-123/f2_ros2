#include "OHandSerialAPI.h"
#include "CANInterface.h"
#include <iostream>
#include <memory>

int main(int argc, char* argv[]) {
    // Parse command line arguments
    std::string port_name = "1";
    uint32_t baudrate = 1000000;
    
    if (argc > 1) {
        port_name = argv[1];
    }
    if (argc > 2) {
        baudrate = std::stoi(argv[2]);
    }
    
    // Initialize CAN interface
    auto can_interface = std::make_unique<CANInterface>();
    if (!can_interface->init(port_name, baudrate)) {
        std::cerr << "Failed to initialize CAN interface" << std::endl;
        return 1;
    }
    
    // Create OHandSerialAPI instance
    const uint8_t ADDRESS_MASTER = 0x01;
    const uint8_t HAND_ID = 0x02;
    
    OHandSerialAPI hand_api(
        can_interface.get(),
        HAND_PROTOCOL_UART,
        ADDRESS_MASTER,
        send_data_impl,
        recv_data_impl
    );
    
    // Set timer functions
    hand_api.Set_HAND_TimerFunction(get_milli_seconds_impl, delay_milli_seconds_impl);
    hand_api.Set_HAND_CommandTimeOut(1000); // 1 second timeout
    
    std::cout << "OHand API initialized successfully" << std::endl;
    
    // Example: Get protocol version
    uint8_t major = 0, minor = 0;
    uint8_t remote_err = 0;
    uint8_t err = hand_api.Get_HAND_ProtocolVersion(HAND_ID, major, minor, &remote_err);
    
    if (err == HAND_RESP_SUCCESS) {
        std::cout << "Protocol Version: " << (int)major << "." << (int)minor << std::endl;
    } else {
        std::cerr << "Failed to get protocol version, error: " << (int)err << std::endl;
        if (err == HAND_RESP_HAND_ERROR) {
            std::cerr << "Remote error code: " << (int)remote_err << std::endl;
        }
    }
    
    // Example: Get firmware version
    uint16_t revision = 0;
    err = hand_api.Get_HAND_FirmwareVersion(HAND_ID, major, minor, revision, &remote_err);
    
    if (err == HAND_RESP_SUCCESS) {
        std::cout << "Firmware Version: " << (int)major << "." << (int)minor 
                  << " (Rev " << revision << ")" << std::endl;
    } else {
        std::cerr << "Failed to get firmware version, error: " << (int)err << std::endl;
    }
    
    // Example: Set finger position
    uint8_t finger_id = 1;
    uint16_t position = 65535; // Middle position
    uint8_t speed = 100;
    
    err = hand_api.Set_HAND_Finger_Pos(HAND_ID, finger_id, position, speed, &remote_err);
    
    if (err == HAND_RESP_SUCCESS) {
        std::cout << "Successfully set finger " << (int)finger_id 
                  << " to position " << position << std::endl;
    } else {
        std::cerr << "Failed to set finger position, error: " << (int)err << std::endl;
    }
    
    // Example: Get finger position
    uint16_t target_pos = 0, current_pos = 0;
    err = hand_api.Get_HAND_Finger_Pos(HAND_ID, finger_id, target_pos, current_pos, &remote_err);
    
    if (err == HAND_RESP_SUCCESS) {
        std::cout << "Finger " << (int)finger_id 
                  << " - Target: " << target_pos 
                  << ", Current: " << current_pos << std::endl;
    } else {
        std::cerr << "Failed to get finger position, error: " << (int)err << std::endl;
    }
    
    std::cout << "\nPress Ctrl+C to exit..." << std::endl;
    
    // Keep running to process CAN messages
    while (true) {
        delay_milli_seconds_impl(100);
        // You can add more operations here
    }
    
    return 0;
}