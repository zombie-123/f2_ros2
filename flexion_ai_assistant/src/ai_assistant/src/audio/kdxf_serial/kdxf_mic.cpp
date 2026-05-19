#include <thread>
#include <numeric>
#include <vector>
#include <iostream>

#include "kdxf_mic.h"
#include <esp_log.h>

#define TAG "KdxfMic"

/**************************************
Function: Get the serial port return field
功能: 获取串口返回字段
***************************************/
bool KdxfMic::un_pack_msg_packet(const string &content, MsgPacket &data)
{
	if (content.size() < 7 || ((unsigned char)content.at(0) != FRAME_HEADER))
		return false;

	data.uid = content[1] & 0xff;
	data.type = content[2] & 0xff;
	data.size = (content[3] & 0xff) | ((content[4] << 8 & 0xff00));
	data.sid = (content[5] & 0xff) | ((content[6] << 8 & 0xff00));

	switch ((MsgType)data.type)
	{
	case MsgType::AIUI_MSG:
	{
		string info = content.substr(7, data.size);
		data.bytes = info;
		return true;
	}
	break;
	case MsgType::CONTROL:
	{
		string info = content.substr(7, data.size);
		data.bytes = info;
		return true;
	}
	break;
	default:
		break;
	}
	return false;
}

/**************************************
Function: Verify serial port data and parse information
功能: 校验串口数据并解析信息
***************************************/
int KdxfMic::process_data(const unsigned char *buf, int len)
{
	if (buf[2] == 0xff)
	{
		return -1;
	}

	// 校验码校对
	int sum = std::accumulate(buf, buf + len - 1, 0);
	if (((~sum + 1) & 0xff) != buf[len - 1])
	{
		// cout<<"recv data not crc, drop\n"<<endl;
		return -1;
	}

	if (un_pack_msg_packet(string((char *)buf, len), MsgPkg))
	{
		Json::Reader reader;
		if ((MsgType)MsgPkg.type == MsgType::AIUI_MSG)
		{
			Json::Value Aiui_Msg;
			Json::Value value_iwv;

			if (reader.parse(MsgPkg.bytes, Aiui_Msg))
			{
				// 串口反馈信息显示
				if (Aiui_Msg["type"].asString() == "aiui_event")
				{
					// std_msgs::msg::Int8 awake_msg;
					// awake_msg.data = 1;
					// awake_flag_pub->publish(awake_msg);

					// 设置唤醒标识位
					set_awake_flag(true);

					std::cout << ">>>>>唤醒成功！！" << std::endl;

					Json::Value content = Aiui_Msg["content"];
					if (content["eventType"].asString() == "4")
					{
						std::string iwv_msg = content["info"].asString();
						if (reader.parse(iwv_msg, value_iwv))
						{
							// angle = ;
							int awake_angle = value_iwv["ivw"]["angle"].asInt();
							set_awake_angle(awake_angle);


							// std_msgs::msg::UInt32 angle_msg;
							// angle_msg.data = angle;
							// angle_pub->publish(angle_msg);
							std::cout << ">>>>>唤醒角度为: " << awake_angle << "°" << std::endl;

							// std_msgs::msg::String msg;
							// msg.data = "唤醒";
							// voice_words_pub->publish(msg);
						}
						else
							cout << "reader json fail!" << endl;
					}
				}
				else
				{
					device_message = Aiui_Msg["content"].asString();
					process_result = true;
				}
			}
			return 1;
		}
	}
	return -1;
}

// void KdxfMic::get_awake_flag(bool flag) 
// {
// 	awake_flag = flag;
// }

/**************************************
Function: Receive and filter data
功能: 过滤数据
***************************************/
// int KdxfMic::uart_analyse(unsigned char buffer)
// {
// 	static int count = 0, frame_len = 0;
// 	Receive_Data[count] = buffer;
// 	if (Receive_Data[0] != FRAME_HEADER || (count == 1 && Receive_Data[1] != USER_ID))
// 		count = 0, frame_len = 0;
// 	else
// 		count++;
// 	if (count == 7)
// 	{
// 		frame_len = (Receive_Data[4] << 8 | Receive_Data[3]) + 7 + 1;
// 		if (frame_len > 1024)
// 		{
// 			ESP_LOGE(TAG, "Frame length exceeds buffer size");
// 			count = frame_len = 0;
// 			memset(Receive_Data, 0, sizeof(Receive_Data));
// 			return 0;
// 		}
// 	}
// 	if (count == frame_len && frame_len > 0)
// 	{
// 		int ret = process_data(Receive_Data, frame_len);
// 		count = 0, frame_len = 0;
// 		memset(Receive_Data, 0, 1024);
// 		return ret;
// 	}
// 	return 0;
// }
int KdxfMic::uart_analyse(unsigned char buffer)
{
    static int count = 0, frame_len = 0;
    static bool synced = false;  // 添加同步标志
    Receive_Data[count] = buffer;
    // 状态机方式处理帧同步
    if (!synced)
    {
        // 寻找帧头
        if (count == 0)
        {
            if (buffer != FRAME_HEADER)
            {
                return 0;  // 不是帧头，丢弃
            }
        }
        else if (count == 1)
        {
            if (buffer != USER_ID)
            {
                // USER_ID不匹配，重新寻找帧头
                if (buffer == FRAME_HEADER)
                {
                    Receive_Data[0] = buffer;
                    count = 0;
                }
                else
                {
                    count = 0;
                }
                return 0;
            }
            else
            {
                synced = true;  // 帧头同步成功
            }
        }
    }
    count++;
    if (count == 7 && synced)
    {
        // 计算帧长度 - 注意字节序
        unsigned short data_size = (Receive_Data[4] << 8) | Receive_Data[3];
        frame_len = data_size + 8;  // 数据长度 + 帧头(7字节) + 校验(1字节)
        // 添加详细调试信息
        // ESP_LOGI(TAG, "Frame detected - Size bytes: [3]=0x%02X [4]=0x%02X, data_size=%d, total=%d", 
        //          Receive_Data[3], Receive_Data[4], data_size, frame_len);
        // 合理性检查
        if (frame_len > 1024 || frame_len < 8 || data_size > 1000)
        {
            ESP_LOGE(TAG, "Invalid frame length: %d (data_size: %d)", frame_len, data_size);
            ESP_LOGE(TAG, "Frame dump: %02X %02X %02X %02X %02X %02X %02X", 
                     Receive_Data[0], Receive_Data[1], Receive_Data[2], 
                     Receive_Data[3], Receive_Data[4], Receive_Data[5], Receive_Data[6]);
            // 重置并重新同步
            count = 0;
            frame_len = 0;
            synced = false;
            memset(Receive_Data, 0, sizeof(Receive_Data));
            return 0;
        }
    }
    // 接收完整帧
    if (count == frame_len && frame_len > 0 && synced)
    {
        // ESP_LOGI(TAG, "Complete frame received, length: %d", frame_len);
        int ret = process_data(Receive_Data, frame_len);
        // 重置状态
        count = 0;
        frame_len = 0;
        synced = false;
        memset(Receive_Data, 0, 1024);
        return ret;
    }
    // 防止溢出
    if (count >= 1024)
    {
        ESP_LOGE(TAG, "Buffer overflow, resetting");
        count = 0;
        frame_len = 0;
        synced = false;
        memset(Receive_Data, 0, sizeof(Receive_Data));
    }
    return 0;
}

/**************************************
Function: Receive the information sent by the device
功能: 接收下位机发送的信息
***************************************/
bool KdxfMic::get_serial_data()
{
	if (!serial_initialized)
		return false;

	try
	{
		unsigned char buffer[1] = {0};
		while (MicArr_Serial.available() > 0)
		{
			if (MicArr_Serial.read(buffer, 1))
			{
				if (uart_analyse(buffer[0]))
					return true;
			}
		}
	}
	catch (const serial::IOException &e)
	{
		ESP_LOGE(TAG, "Serial read error: %s", e.what());
		handle_serial_error();
	}
	return false;
}

/**************************************
Function: Handle serial port errors
功能: 处理串口异常
***************************************/
void KdxfMic::handle_serial_error()
{
	serial_initialized = false;
	MicArr_Serial.close();

	ESP_LOGI(TAG, "Attempting to reconnect...");
	for (int i = 0; i < 3; ++i)
	{
		try
		{
			MicArr_Serial.open();
			if (MicArr_Serial.isOpen())
			{
				MicArr_Serial.flush();
				serial_initialized = true;
				ESP_LOGI(TAG, "Reconnected successfully");
				return;
			}
		}
		catch (...)
		{
			std::this_thread::sleep_for(std::chrono::seconds(1));
		}
	}
	ESP_LOGE(TAG, "Failed to reconnect to serial port");
}

/**************************************
功能: 循环获取下位机数据
***************************************/


/**************************************
Function: Initialize serial port with retry
功能: 串口初始化
***************************************/
void KdxfMic::initialize_serial()
{
	const int max_retries = 3;
	serial::Timeout timeout = serial::Timeout::simpleTimeout(1000);
	for (int retry = 0; retry < max_retries; ++retry)
	{
		try
		{
			if (MicArr_Serial.isOpen())
				MicArr_Serial.close();

			MicArr_Serial.setPort(usart_port_name);
			MicArr_Serial.setBaudrate(serial_baud_rate);
			MicArr_Serial.setTimeout(timeout);
			MicArr_Serial.open();

			if (MicArr_Serial.isOpen())
			{
				MicArr_Serial.flush();
				serial_initialized = true;
				ESP_LOGI(TAG, "Serial port initialized successfully");

				// std_msgs::msg::Int8 flag_msg;
				// flag_msg.data = 1;
				// voice_flag_pub->publish(flag_msg);
				cout << ">>>>>成功打开麦克风设备" << endl;
				cout << ">>>>>以降噪板设置的唤醒词为准[默认:小跃小跃] " << endl;
				return;
			}
		}
		catch (const std::exception &e)
		{
			ESP_LOGE(TAG, "Serial init attempt %d failed: %s", retry+1, e.what());
		}
		std::this_thread::sleep_for(std::chrono::seconds(1));
	}
	ESP_LOGW(TAG, "Failed to initialize serial port after %d attempts", max_retries);
	ESP_LOGE(TAG, "Can not open serial port,Please check the serial port cable!");
}

/**************************************
Function: Constructor, executed only once, for initialization
功能: 构造函数, 用于初始化
***************************************/
KdxfMic::KdxfMic()
	: usart_port_name("/dev/f1_mic"), 
	serial_baud_rate(115200),
	serial_initialized(false)
{
	memset(&Receive_Data, 0, sizeof(Receive_Data));

	// setupMicArrayServices();

	initialize_serial();
}

KdxfMic::~KdxfMic()
{
	ESP_LOGI(TAG, "kdxf_mic over!\n");
	MicArr_Serial.close();
}

// int main(int argc, char **argv)
// {
// 	auto mic = std::make_shared<KdxfMic>();
// 	mic->run();
// 	return 0;
// }