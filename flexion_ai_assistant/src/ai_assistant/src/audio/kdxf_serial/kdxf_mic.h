#ifndef __KDXF_MIC_H_
#define __KDXF_MIC_H_

#include <string>
#include <iostream>
#include <unistd.h>
#include <serial/serial.h>
#include "jsoncpp/json/json.h"

using namespace std;

#define FRAME_HEADER        0XA5        
#define USER_ID             0X01        
#define TIMEOUT             10.0

enum class MsgType : unsigned char {
    Shake =             0x01,
    AIUI_MSG =          0x04,
    CONTROL =           0x05,
    CONFIRM =           0xFF
};

enum class ServiceType{
    AWAKE_WORD,
    SWITCH_MIC,
    DEVICE_VER
};

struct ServicePacket
{
    unsigned short sid;

    string type;
    string threshold;
    string awake_word;
    string mic_type;

    ServiceType msgType;
};

struct MsgPacket
{
    unsigned char uid;
    unsigned char type;

    unsigned short size;
    unsigned short sid;

    string bytes;
};

class KdxfMic {
public:
	KdxfMic();
	~KdxfMic();
	// void run();
	// void stop();

    serial::Serial MicArr_Serial;

    void initialize_serial();
    bool get_serial_data();

    void set_awake_flag(bool flag){awake_flag = flag;};
    bool get_awake_flag(){return awake_flag;};
    void set_awake_angle(int ang){angle = ang;};
    int get_awake_angle(){return angle;};

private:
    int angle,serial_baud_rate;
    bool process_result;
    bool serial_initialized;
    bool awake_flag = false;
    unsigned char Receive_Data[1024] = {0};
    string device_message,usart_port_name;

    MsgPacket MsgPkg;
    ServicePacket ServicePkg; 

    bool un_pack_msg_packet(const string &content, MsgPacket &data);
    void handle_serial_error();
    int uart_analyse(unsigned char buffer);
    int process_data(const unsigned char *buf, int len);


    string MakeMsgPacket(unsigned short sid, MsgType type, const string &content);
    bool Send_Serial_Data(ServicePacket &pkg);
    bool getDeviceTypeCallback();
    bool setAwakeWordCallback();
    bool switchMicCallback();
};

#endif
