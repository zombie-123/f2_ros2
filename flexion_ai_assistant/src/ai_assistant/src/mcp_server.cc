/*
 * MCP Server Implementation
 * Reference: https://modelcontextprotocol.io/specification/2024-11-05
 */

#include "mcp_server.h"
#include <esp_log.h>
// #include <esp_app_desc.h>
#include <algorithm>
#include <cstring>
// #include <esp_pthread.h>

#include "application.h"
// #include "display.h"
// #include "oled_display.h"
// #include "board.h"
// #include "settings.h"
// #include "lvgl_theme.h"
// #include "lvgl_display.h"
#include <unordered_set>
#include <cmath>

#define TAG "MCP"

McpServer::McpServer() {
}

McpServer::~McpServer() {
    for (auto tool : tools_) {
        delete tool;
    }
    tools_.clear();
}

void McpServer::AddCommonTools() {
    // *Important* To speed up the response time, we add the common tools to the beginning of
    // the tools list to utilize the prompt cache.
    // **重要** 为了提升响应速度，我们把常用的工具放在前面，利用 prompt cache 的特性。

    // Backup the original tools list and restore it after adding the common tools.
    auto original_tools = std::move(tools_);
    // auto& board = Board::GetInstance();

    // Do not add custom tools here.
    // Custom tools must be added in the board's InitializeTools function.

    auto& app = Application::GetInstance();

    AddTool("self.get_device_status",
        "Provides the real-time information of the device, including the current status of the audio speaker, screen, battery, network, wake-up angle, etc.\n"
        "Use this tool for: \n"
        "1. Answering questions about current condition (e.g. what is the current volume of the audio speaker?)\n"
        "2. As the first step to control the device (e.g. turn up / down the volume of the audio speaker, etc.)",
        PropertyList(),
        [&app](const PropertyList& properties) -> ReturnValue {
            std::cout << "调用了get_device_status" << std::endl;
            return app.GetDeviceStatusJson();
        });
    
    // 基础移动
    AddTool("self.basic_motion",
        "Basic Motion. The type can be `stop` or `forward` or `backward` or `turnleft ` or `turnright`.",
        PropertyList({
            Property("type", kPropertyTypeString, "stop"),
        }),
        [&app](const PropertyList& properties) -> ReturnValue {
            std::string type = properties["type"].value<std::string>();
            std::cout << "基础运动=======: " << type << std::endl;

            std::unordered_map<std::string, std::tuple<double, double, double, double, double, double>> command_map_ = {
                {"stop", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}},
                {"forward", {0.2, 0.0, 0.0, 0.0, 0.0, 0.0}},
                {"backward", {-0.2, 0.0, 0.0, 0.0, 0.0, 0.0}},
                {"turnleft", {0.0, 0.0, 0.0, 0.0, 0.0, 0.3}},
                {"turnright", {0.0, 0.0, 0.0, 0.0, 0.0, -0.3}},
            };

            auto it = command_map_.find(type);
            if (it != command_map_.end()) {
                auto [linear_x, linear_y, linear_z, angular_x, angular_y, angular_z] = it->second;

                std::string cmd_vel_topic = app.GetTopicFromConfig("cmd_vel");
                if (cmd_vel_topic.empty()) {
                    cmd_vel_topic = "/cmd_vel";  // 默认值
                }
                
                std::stringstream ss;
                ss << "ros2 topic pub -1 " << cmd_vel_topic << " geometry_msgs/msg/Twist "
                << "\"{linear: {x: " << linear_x << ", y: " << linear_y << ", z: " << linear_z 
                << "}, angular: {x: " << angular_x << ", y: " << angular_y << ", z: " << angular_z << "}}\"";
                
                std::string cmd = ss.str();
                system(cmd.c_str());
                
                std::cout << "Executing: " << cmd << std::endl;
                return true;
            } else {
                std::cerr << "Command not found: " << type << std::endl;
                return false;
            }
        });

    // 旋转
    AddTool("self.rotate",
        "Turn to a specific angle. The direction can be `left` or `right`.",
        PropertyList({
            Property("direction", kPropertyTypeString, "right"),
            Property("angle", kPropertyTypeInteger, 30, 0, 360),
        }),
        [&app](const PropertyList& properties) -> ReturnValue {
            std::cout << "向某个方向旋转=======" << std::endl;

            std::string direction = properties["direction"].value<std::string>();
            int angle = properties["angle"].value<int>();

            std::cout << "direction:" << direction << std::endl;
            std::cout << "angle:" << angle << std::endl;

            // std::string agv_topic = app.GetTopicFromConfig("agv_position");
            // if (agv_topic.empty()) {
            //     agv_topic = "/f2/agv/goto";  // 默认值
            // }
            // 
            // std::stringstream ss;
            // ss << "ros2 topic pub -1 " << agv_topic << " flexion_msgs/msg/AgvPosition "
            // << "\"{flag: 2, angle: " << angle << ", speed: 0}\"";

            std::unordered_map<std::string, std::tuple<double, double, double, double, double, double>> command_map_ = {
                {"left", {0.0, 0.0, 0.0, 0.0, 0.0, 0.3}},
                {"right", {0.0, 0.0, 0.0, 0.0, 0.0, -0.3}},
            };

            auto it = command_map_.find(direction);
            if (it != command_map_.end()) {
                auto [linear_x, linear_y, linear_z, angular_x, angular_y, angular_z] = it->second;

                std::string cmd_vel_topic = app.GetTopicFromConfig("cmd_vel");
                if (cmd_vel_topic.empty()) {
                    cmd_vel_topic = "/cmd_vel";  // 默认值
                }
                
                std::stringstream ss;
                ss << "ros2 topic pub -1 " << cmd_vel_topic << " geometry_msgs/msg/Twist "
                << "\"{linear: {x: " << linear_x << ", y: " << linear_y << ", z: " << linear_z 
                << "}, angular: {x: " << angular_x << ", y: " << angular_y << ", z: " << angular_z << "}}\"";
                
                std::string cmd = ss.str();
                system(cmd.c_str());
                
                std::cout << "Executing: " << cmd << std::endl;
                return true;
            } else {
                std::cerr << "Command not found: " << direction << std::endl;
                return false;
            }
        });

    // 跳舞
    AddTool("self.dance",
        "Control your dancing. The type can be `爱的魔力转圈圈` or `一起摇摆` or `摇摆卡农` or `八字回旋`. "
        "The run can be `start` or `stop`."
        "In the case where run is stop, type does not need to be set.",
        PropertyList({
            Property("run", kPropertyTypeString),
            Property("type", kPropertyTypeString, ""),
        }),
        [&app](const PropertyList& properties) -> ReturnValue {
            std::cout << "跳舞=======" << std::endl;

            std::string run = properties["run"].value<std::string>();

            std::cout << "run:" << run << std::endl;
            
            // 创建cJSON对象返回
            cJSON* result = cJSON_CreateObject();
            if (run == "start") {
                std::string type = properties["type"].value<std::string>();
                std::cout << "type:" << type << std::endl;

                // 开启
                cJSON_AddStringToObject(result, "dancing", "true");
                cJSON_AddStringToObject(result, "dance_type", type.c_str());
            } else {
                // 停止
                cJSON_AddStringToObject(result, "dancing", "false");
            }
            return result;
        });

    // 握手
    AddTool("self.hand.do_handshake",
        "Shake hands. The hand_type can be `left` or `right` or `all`. number: number of handshakes",
        PropertyList({
            Property("hand_type", kPropertyTypeString, "right"),
            Property("number", kPropertyTypeInteger, 1, 1, 5)
        }),
        [&app](const PropertyList& properties) -> ReturnValue {
            std::cout << "握手=======" << std::endl;

            // 从配置文件获取相关主题
            std::string awake_angle_topic = app.GetTopicFromConfig("awake_angle");
            if (awake_angle_topic.empty()) {
                awake_angle_topic = "/awake_angle";  // 默认值
            }
            
            std::string motion_topic = app.GetTopicFromConfig("motion_control");
            if (motion_topic.empty()) {
                motion_topic = "/motion_msg";  // 默认值
            }
            
            std::string arm_action_topic = app.GetTopicFromConfig("arm_action");
            if (arm_action_topic.empty()) {
                arm_action_topic = "/f2/arm/action";  // 默认值
            }

            // 旋转到某个角度
            int angle = app.GetWakeAngle();
            std::cout << "angle:" << angle << std::endl;

            std::string cmd = "ros2 topic pub -1 " + awake_angle_topic + " std_msgs/msg/UInt32 \"{data: " + std::to_string(angle) + "}\"";
            system(cmd.c_str());
            std::cout << awake_angle_topic << ":" << angle << std::endl;

            std::this_thread::sleep_for(std::chrono::seconds(1));

            cmd = "ros2 topic pub -1 " + motion_topic + " flexion_mic_msg/msg/MotionControl \"{linear_x: 0, angular_z: 0, cmd_vel_flag: 0, follow_flag: 1}\"";
            system(cmd.c_str());
            std::cout << motion_topic << ":" << angle << std::endl;

			std::this_thread::sleep_for(std::chrono::seconds(1));

            cmd = "ros2 topic pub -1 " + motion_topic + " flexion_mic_msg/msg/MotionControl \"{linear_x: 0, angular_z: 0, cmd_vel_flag: 0, follow_flag: 0}\"";
            system(cmd.c_str());
            std::cout << motion_topic << " stop:" << angle << std::endl;



            // 握手
            auto hand_type = properties["hand_type"].value<std::string>();
            auto number = properties["number"].value<int>();
            
            std::cout << "hand_type:" << hand_type << std::endl;
            std::cout << "number:" << number << std::endl;

            // std::string cmd = "";
            if (hand_type == "left")
            {
                cmd = "ros2 topic pub -1 " + arm_action_topic + " flexion_msgs/msg/StringCmd \"{left: 1, action: 'shake_up'}\"";
            } else {
                cmd = "ros2 topic pub -1 " + arm_action_topic + " flexion_msgs/msg/StringCmd \"{left: 0, action: 'shake_up'}\"";
            }
            system(cmd.c_str());

            std::this_thread::sleep_for(std::chrono::seconds(2));

            if (hand_type == "left")
            {
                cmd = "ros2 topic pub -1 " + arm_action_topic + " flexion_msgs/msg/StringCmd \"{left: 1, action: 'shake_down'}\"";
            } else {
                cmd = "ros2 topic pub -1 " + arm_action_topic + " flexion_msgs/msg/StringCmd \"{left: 0, action: 'shake_down'}\"";
            }
            system(cmd.c_str());

            // std::this_thread::sleep_for(std::chrono::seconds(2));
            return true;
        });

    // 导航
    // 导航到某坐标位置
    AddTool("self.navigation.navigate_to_coordinate",
        "Navigate to a coordinate location. x, y, and z are the coordinate values and are required.",
        PropertyList({
            Property("x", kPropertyTypeDouble),
            Property("y", kPropertyTypeDouble),
            Property("z", kPropertyTypeDouble),
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            std::cout << "导航到坐标点=======" << std::endl;
            double x = properties["x"].value<double>();
            double y = properties["y"].value<double>();
            double z = properties["z"].value<double>();
            
            std::cout << 
            "x: " << x <<
            "y: " << y <<
            "z: " << z << std::endl;

            // std::string agv_topic = app.GetTopicFromConfig("agv_position");
            // if (agv_topic.empty()) {
            //     agv_topic = "/f2/agv/goto";  // 默认值
            // }
            // std::stringstream ss;
            // ss << "ros2 topic pub -1 " << agv_topic << " flexion_msgs/msg/AgvPosition "
            // << "\"{flag: 1, target: " << position << "}\"";
            // 
            // std::string cmd = ss.str();
            // system(cmd.c_str());

            return true;
        });


    // 导航到某命名位置
    AddTool("self.navigation.navigate_to_named_location",
        "Navigate to a named location. The position can be `充电桩` or `办公室` or `会议室` or `A点` or `B点` or `C点` or `D点` or `E点` or `F点`.",
        PropertyList({
            Property("position", kPropertyTypeString),
        }),
        [&app](const PropertyList& properties) -> ReturnValue {
            std::cout << "导航到命名点=======" << std::endl;
            std::string position = properties["position"].value<std::string>();
            
            std::cout << "position: " << position << std::endl;

            std::unordered_set<std::string> positions = {
                "充电桩", "办公室", "会议室", "A点", "B点", "C点", "D点", "E点", "F点"
            };

            // 判断position是否在有效集合中
            if (positions.find(position) == positions.end()) {
                std::cout << "无效的导航位置: " << position << std::endl;
                return false;
            }

            std::string agv_topic = app.GetTopicFromConfig("agv_position");
            if (agv_topic.empty()) {
                agv_topic = "/f2/agv/goto";  // 默认值
            }

            std::stringstream ss;
            ss << "ros2 topic pub -1 " << agv_topic << " flexion_msgs/msg/AgvPosition "
            << "\"{flag: 1, target: " << position << "}\"";
            
            std::string cmd = ss.str();
            system(cmd.c_str());

            return true;
        });

    // 获取起了别名的位置点的信息（名称、坐标）
    // 别名 -> 坐标
    AddTool("self.get_position_info",
            "Get information (coordinates) of a named location. The position can be `充电桩` or `办公室` or `会议室` or `A点` or `B点` or `C点` or `D点` or `E点` or `F点`.",
            PropertyList({
                Property("position", kPropertyTypeString)  // 位置名称，必填，无默认值
            }),
            [&app](const PropertyList& properties) -> ReturnValue {
                std::string position = properties["position"].value<std::string>();
                std::cout << "查询位置信息=======: " << position << std::endl;

                // 预定义的位置点坐标映射
                std::map<std::string, std::map<std::string, double>> position_coordinates = {
                    {"充电桩", {{"x", 10.5}, {"y", 20.3}, {"z", 0.0}}},
                    {"办公室", {{"x", 15.2}, {"y", 25.7}, {"z", 0.0}}},
                    {"会议室", {{"x", 8.0}, {"y", 12.5}, {"z", 0.0}}},
                    {"A点", {{"x", 5.5}, {"y", 8.3}, {"z", 0.0}}},
                    {"B点", {{"x", 12.8}, {"y", 18.1}, {"z", 0.0}}},
                    {"C点", {{"x", 22.3}, {"y", 15.6}, {"z", 0.0}}},
                    {"D点", {{"x", 18.9}, {"y", 30.2}, {"z", 0.0}}},
                    {"E点", {{"x", 25.4}, {"y", 22.7}, {"z", 0.0}}},
                    {"F点", {{"x", 30.1}, {"y", 35.8}, {"z", 0.0}}}
                };

                // 判断position是否在有效集合中
                if (position_coordinates.find(position) == position_coordinates.end()) {
                    std::string error_msg = "无效的位置名称: " + position + "，有效位置为：充电桩、办公室、会议室、A点、B点、C点、D点、E点、F点";
                    std::cout << error_msg << std::endl;
                    return error_msg;
                }

                // 获取坐标信息
                auto coords = position_coordinates[position];
                
                // 创建cJSON对象返回
                cJSON* result = cJSON_CreateObject();
                cJSON_AddStringToObject(result, "name", position.c_str());
                cJSON_AddNumberToObject(result, "x", coords["x"]);
                cJSON_AddNumberToObject(result, "y", coords["y"]);
                cJSON_AddNumberToObject(result, "z", coords["z"]);
                
                // // 添加位置类型描述
                // std::string type_desc;
                // if (position.find("点") != std::string::npos) {
                //     type_desc = "导航点";
                // } else if (position == "充电桩") {
                //     type_desc = "充电设施";
                // } else if (position == "办公室" || position == "会议室") {
                //     type_desc = "功能区";
                // } else {
                //     type_desc = "其他";
                // }
                // cJSON_AddStringToObject(result, "type", type_desc.c_str());
                
                std::cout << "位置 [" << position << "] 的坐标: "
                        << "x=" << coords["x"] << ", "
                        << "y=" << coords["y"] << ", "
                        << "z=" << coords["z"] << std::endl;

                return result;
            });

    // 坐标是否在某个起了别名的位置点附近
    // 坐标 -> 别名
    AddTool("self.find_nearby_position",
            "Check if a coordinate is near any named location. Input x, y coordinates and threshold distance.",
            PropertyList({
                Property("x", kPropertyTypeDouble),                    // x坐标，必填
                Property("y", kPropertyTypeDouble),                    // y坐标，必填
                Property("threshold", kPropertyTypeDouble, 0.2),       // 距离阈值，默认0.2米
                Property("max_results", kPropertyTypeInteger, 5, 1, 10) // 最大返回结果数，默认5，范围1-10
            }),
            [&app](const PropertyList& properties) -> ReturnValue {
                double x = properties["x"].value<double>();
                double y = properties["y"].value<double>();
                double z = 0;

                double threshold = properties["threshold"].value<double>();
                int max_results = properties["max_results"].value<int>();
                
                std::cout << "检查坐标附近的位置点=======: (" << x << ", " << y << "), "
                        << "阈值=" << threshold << "米, 最大返回数=" << max_results << std::endl;

                // 阈值有效性检查
                if (threshold <= 0) {
                    return std::string("阈值必须大于0米");
                }

                // 预定义的位置点坐标映射
                std::map<std::string, std::map<std::string, double>> position_coordinates = {
                    {"充电桩", {{"x", 10.5}, {"y", 20.3}}},
                    {"办公室", {{"x", 15.2}, {"y", 25.7}}},
                    {"会议室", {{"x", 8.0}, {"y", 12.5}}},
                    {"A点", {{"x", 5.5}, {"y", 8.3}}},
                    {"B点", {{"x", 12.8}, {"y", 18.1}}},
                    {"C点", {{"x", 22.3}, {"y", 15.6}}},
                    {"D点", {{"x", 18.9}, {"y", 30.2}}},
                    {"E点", {{"x", 25.4}, {"y", 22.7}}},
                    {"F点", {{"x", 30.1}, {"y", 35.8}}}
                };

                std::vector<std::pair<std::string, double>> nearby_positions;
                
                // 计算到每个位置点的距离
                for (const auto& pos : position_coordinates) {
                    double dx = x - pos.second.at("x");
                    double dy = y - pos.second.at("y");
                    double distance = std::sqrt(dx*dx + dy*dy);
                    
                    if (distance <= threshold) {
                        nearby_positions.push_back({pos.first, distance});
                        std::cout << "找到附近位置: " << pos.first << ", 距离=" << distance << "米" << std::endl;
                    }
                }

                // 按距离排序
                std::sort(nearby_positions.begin(), nearby_positions.end(),
                        [](const auto& a, const auto& b) { return a.second < b.second; });

                // 限制返回数量
                if (nearby_positions.size() > max_results) {
                    nearby_positions.resize(max_results);
                }

                // 创建cJSON对象返回
                cJSON* result = cJSON_CreateObject();
                
                if (!nearby_positions.empty()) {
                    cJSON* positions_array = cJSON_AddArrayToObject(result, "nearby_positions");
                    
                    for (const auto& pos : nearby_positions) {
                        cJSON* position_item = cJSON_CreateObject();
                        cJSON_AddStringToObject(position_item, "name", pos.first.c_str());
                        cJSON_AddNumberToObject(position_item, "distance", pos.second);
                        
                        // 添加距离分类
                        std::string distance_level;
                        if (pos.second < 0.2) {
                            distance_level = "非常近";
                        } else if (pos.second < 1.0) {
                            distance_level = "较近";
                        } else if (pos.second < 3.0) {
                            distance_level = "中等";
                        } else {
                            distance_level = "较远";
                        }
                        cJSON_AddStringToObject(position_item, "distance_level", distance_level.c_str());
                        
                        cJSON_AddItemToArray(positions_array, position_item);
                    }
                    
                    cJSON_AddNumberToObject(result, "count", nearby_positions.size());
                    cJSON_AddNumberToObject(result, "total_found", nearby_positions.size());
                    cJSON_AddStringToObject(result, "status", "success");
                    cJSON_AddNumberToObject(result, "query_x", x);
                    cJSON_AddNumberToObject(result, "query_y", y);
                    cJSON_AddNumberToObject(result, "threshold", threshold);
                    
                    std::cout << "找到 " << nearby_positions.size() << " 个附近位置点" << std::endl;
                } else {
                    cJSON_AddStringToObject(result, "status", "no_positions_found");
                    cJSON_AddStringToObject(result, "message", "附近没有找到任何位置点");
                    cJSON_AddNumberToObject(result, "count", 0);
                    cJSON_AddNumberToObject(result, "query_x", x);
                    cJSON_AddNumberToObject(result, "query_y", y);
                    cJSON_AddNumberToObject(result, "threshold", threshold);
                    
                    std::cout << "附近没有找到任何位置点" << std::endl;
                }

                return result;
            });

    // 控制开启或取消跟随人物
    AddTool("self.toggle_follow_character",
        "Control to enable or cancel following the character. The type can be `start` or `stop`.",
        PropertyList({
            Property("type", kPropertyTypeString, "stop"),
        }),
        [&app](const PropertyList& properties) -> ReturnValue {
            std::cout << "跟随=======" << std::endl;

            auto type = properties["type"].value<std::string>();
            std::cout << "type:" << type << std::endl;

            // // 创建cJSON对象返回
            // cJSON* result = cJSON_CreateObject();
            // cJSON_AddStringToObject(result, "following", "true");
            // return result;

            // std::string cmd = "";
            // if (type == "start")
            // {
            //     cmd = "ros2 topic pub -1 /f2/follow/character flexion_msgs/msg/StringCmd \"{data: 1}\"";
            // } else {
            //     cmd = "ros2 topic pub -1 /f2/follow/character flexion_msgs/msg/StringCmd \"{data: 0}\"";
            // }
            // system(cmd.c_str());
            return true;
        });

    // 设置音量
    AddTool("self.audio_speaker.set_volume", 
        "Set the volume of the audio speaker. If the current volume is unknown, you must call `self.get_device_status` tool first and then call this tool.",
        PropertyList({
            Property("volume", kPropertyTypeInteger, 0, 100)
        }), 
        [&app](const PropertyList& properties) -> ReturnValue {
            // auto codec = board.GetAudioCodec();
            // codec->SetOutputVolume(properties["volume"].value<int>());
            std::cout << "调用set_volume修改音量=======" << std::endl;

            // app.GetVolumeCtrl()->get_volume();
            app.GetVolumeCtrl()->set_volume(properties["volume"].value<int>());
            return true;
        });

    // 调整身体姿态
    AddTool("self.body.set_body_posture", 
        "Adjust your body posture. The type can be `stand_straight` or `reset` or `rise` or `lower`.",
        PropertyList({
            Property("type", kPropertyTypeString)
        }), 
        [&app](const PropertyList& properties) -> ReturnValue {
            std::cout << "调整身体姿态=======" << std::endl;
            std::string type = properties["type"].value<std::string>();
            std::cout << "type:" << type << std::endl;

            std::unordered_map<std::string, std::tuple<int, std::string, double, int, double>> command_map_ = {
                {"stand_straight", {1, "upstrait", 0.0, 10, 0.0}},     // 身体站直
                {"reset", {1, "home", 0.0, 10, 0.0}},         // 身体复位
                {"rise", {1, "lift", 50.0, 5, 0.0}},            // 身体上升
                {"lower", {1, "lift", -50.0, 5, 0.0}},         // 身体下降
            };

            auto it = command_map_.find(type);
            if (it != command_map_.end()) {
                auto [canid, action, value, duration, reserved] = it->second;
                
                std::string cmd_vel_topic = app.GetTopicFromConfig("body_cmd");
                if (cmd_vel_topic.empty()) {
                    cmd_vel_topic = "/f2/body/strcmd";  // 默认值
                }
                
                std::stringstream ss;
                ss << "ros2 topic pub -1 " << cmd_vel_topic << " flexion_msgs/msg/StringCmd '"
                << "{"
                << "\"canid\": " << canid << ", "
                << "\"action\": \"" << action << "\", "
                << "\"value\": " << value << ", "
                << "\"duration\": " << duration << ", "
                << "\"reserved\": " << reserved
                << "}'";
                
                std::string cmd = ss.str();
                system(cmd.c_str());
                
                std::cout << "Executing: " << cmd << std::endl;
                return true;
            } else {
                std::cerr << "Command not found: " << type << std::endl;
                return false;
            }
        });
    
    // AddTool("self.body.set_body_height", 
    //     "Set the body height. If the current body height is unknown, you must call self.get_device_status tool first and then call this tool. Each increment or decrement step is 6000.",
    //     PropertyList({
    //         Property("height", kPropertyTypeInteger, 0, 200000)
    //     }), 
    //     [&app](const PropertyList& properties) -> ReturnValue {
    //         int height = properties["height"].value<int>();
    //         std::cout << "调用set_body_height修改身体高度=======: " << height << std::endl;

    //         return true;
    //     });
    
    AddTool("self.body.set_body_tilt_angle", 
        "Set the body tilt angle. If the current body tilt angle is unknown, you must call self.get_device_status tool first and then call this tool. Each increment or decrement step is 5.",
        PropertyList({
            Property("tilt_angle", kPropertyTypeInteger, 0, 20)
        }), 
        [&app](const PropertyList& properties) -> ReturnValue {
            int tilt_angle = properties["tilt_angle"].value<int>();
            std::cout << "调用set_body_tilt_angle修改身体倾斜角度=======: " << tilt_angle << std::endl;

            return true;
        });

    // 控制头运动
    AddTool("self.body.head_move",
        "Control of head movements."
        "action: 1=抬头, 2=低头, 3=点头, 4=回中心; "
        // "action: 抬头, 低头, 点头, 回中心; "
        // "steps: 动作重复次数(1-10); "
        // "speed: 动作速度(500-1500, 数值越小越快); "
        "angle: 头部转动角度(0-90度)",
        PropertyList({
            Property("action", kPropertyTypeInteger, 3, 1, 4),
            // Property("steps", kPropertyTypeInteger, 1, 1, 10),
            // Property("speed", kPropertyTypeInteger, 1000, 500, 1500),
            Property("angle", kPropertyTypeInteger, 20, 0, 90)
        }),
        [&app](const PropertyList& properties) -> ReturnValue {
            std::cout << "头部运动=======: " << std::endl;

            int action = properties["action"].value<int>();
            // int steps = properties["steps"].value<int>();
            // int speed = properties["speed"].value<int>();
            int angle = properties["angle"].value<int>();

            std::cout << 
            "action:" << action << 
            // " steps:" << steps << 
            // " speed:" << speed << 
            " angle:" << angle << 
            std::endl;

            // 从配置文件获取主题
            std::string ftservo_pos_topic = app.GetTopicFromConfig("ftservo_pos");
            if (ftservo_pos_topic.empty()) {
                ftservo_pos_topic = "/f2/ftservo/pos";  // 默认值
            }
            std::string ftservo_action_topic = app.GetTopicFromConfig("ftservo_action");
            if (ftservo_action_topic.empty()) {
                ftservo_action_topic = "/f2/ftservo/action";  // 默认值
            }

            std::unordered_map<int, std::string> action_map = {
                {1, "ros2 topic pub -1 " + ftservo_pos_topic + 
                    " flexion_msgs/msg/PositionCmd \"{abs: 1, q: 70}\""},  // 抬头
                
                {2, "ros2 topic pub -1 " + ftservo_pos_topic + 
                    " flexion_msgs/msg/PositionCmd \"{abs: 1, q: 20}\""},  // 低头
                
                {3, "ros2 topic pub -1 " + ftservo_action_topic + 
                    " std_msgs/msg/String \"{data: 'nod'}\""},  // 点头
                
                {4, "ros2 topic pub -1 " + ftservo_pos_topic + 
                    " flexion_msgs/msg/PositionCmd \"{abs: 1, q: 40}\""}  // 回中心
            };

            // 查找并执行对应的命令
            auto it = action_map.find(action);
            if (it != action_map.end()) {
                int ret = system(it->second.c_str());
                if (ret != 0) {
                    // 处理命令执行失败的情况
                    ESP_LOGE(TAG, "Failed to execute action %d, return code: %d", action, ret);
                    return false;
                }
                return true;
            } else {
                // 处理未知的动作编号
                ESP_LOGE(TAG, "Unknown action number: %d", action);
                return false;
            }
        });

    AddTool("self.battery.get_level", 
        "获取机器人电池电量和充电状态", 
        PropertyList(),
        [&app](const PropertyList& properties) -> ReturnValue {
            // auto& board = Board::GetInstance();
            int level = 50;
            bool charging = false;
            // bool discharging = false;
            // board.GetBatteryLevel(level, charging, discharging);

            std::string status =
                "{\"level\":" + std::to_string(level) +
                ",\"charging\":" + (charging ? "true" : "false") + "}";
            return status;
        });
    
    // auto backlight = board.GetBacklight();
    // if (backlight) {
    //     AddTool("self.screen.set_brightness",
    //         "Set the brightness of the screen.",
    //         PropertyList({
    //             Property("brightness", kPropertyTypeInteger, 0, 100)
    //         }),
    //         [backlight](const PropertyList& properties) -> ReturnValue {
    //             uint8_t brightness = static_cast<uint8_t>(properties["brightness"].value<int>());
    //             backlight->SetBrightness(brightness, true);
    //             return true;
    //         });
    // }

// #ifdef HAVE_LVGL
//     auto display = board.GetDisplay();
//     if (display && display->GetTheme() != nullptr) {
//         AddTool("self.screen.set_theme",
//             "Set the theme of the screen. The theme can be `light` or `dark`.",
//             PropertyList({
//                 Property("theme", kPropertyTypeString)
//             }),
//             [display](const PropertyList& properties) -> ReturnValue {
//                 auto theme_name = properties["theme"].value<std::string>();
//                 auto& theme_manager = LvglThemeManager::GetInstance();
//                 auto theme = theme_manager.GetTheme(theme_name);
//                 if (theme != nullptr) {
//                     display->SetTheme(theme);
//                     return true;
//                 }
//                 return false;
//             });
//     }

//     auto camera = board.GetCamera();
//     if (camera) {
//         AddTool("self.camera.take_photo",
//             "Take a photo and explain it. Use this tool after the user asks you to see something.\n"
//             "Args:\n"
//             "  `question`: The question that you want to ask about the photo.\n"
//             "Return:\n"
//             "  A JSON object that provides the photo information.",
//             PropertyList({
//                 Property("question", kPropertyTypeString)
//             }),
//             [camera](const PropertyList& properties) -> ReturnValue {
//                 // Lower the priority to do the camera capture
//                 TaskPriorityReset priority_reset(1);
// 
//                 if (!camera->Capture()) {
//                     throw std::runtime_error("Failed to capture photo");
//                 }
//                 auto question = properties["question"].value<std::string>();
//                 return camera->Explain(question);
//             });
//     }
// #endif

    // Restore the original tools list to the end of the tools list
    tools_.insert(tools_.end(), original_tools.begin(), original_tools.end());
}

void McpServer::AddUserOnlyTools() {
    // System tools
    // AddUserOnlyTool("self.get_system_info",
    //     "Get the system information",
    //     PropertyList(),
    //     [this](const PropertyList& properties) -> ReturnValue {
    //         auto& board = Board::GetInstance();
    //         return board.GetSystemInfoJson();
    //     });

    AddUserOnlyTool("self.reboot", "Reboot the system",
        PropertyList(),
        [this](const PropertyList& properties) -> ReturnValue {
            auto& app = Application::GetInstance();
            app.Schedule([&app]() {
                ESP_LOGW(TAG, "User requested reboot");
                // vTaskDelay(pdMS_TO_TICKS(1000));

                app.Reboot();
            });
            return true;
        });

    // // Firmware upgrade
    // AddUserOnlyTool("self.upgrade_firmware", "Upgrade firmware from a specific URL. This will download and install the firmware, then reboot the device.",
    //     PropertyList({
    //         Property("url", kPropertyTypeString, "The URL of the firmware binary file to download and install")
    //     }),
    //     [this](const PropertyList& properties) -> ReturnValue {
    //         auto url = properties["url"].value<std::string>();
    //         ESP_LOGI(TAG, "User requested firmware upgrade from URL: %s", url.c_str());
    // 
    //         auto& app = Application::GetInstance();
    //         app.Schedule([url, &app]() {
    //             bool success = app.UpgradeFirmware(url);
    //             if (!success) {
    //                 ESP_LOGE(TAG, "Firmware upgrade failed");
    //             }
    //         });
    // 
    //         return true;
    //     });

//     // Display control
// #ifdef HAVE_LVGL
//     auto display = dynamic_cast<LvglDisplay*>(Board::GetInstance().GetDisplay());
//     if (display) {
//         AddUserOnlyTool("self.screen.get_info", "Information about the screen, including width, height, etc.",
//             PropertyList(),
//             [display](const PropertyList& properties) -> ReturnValue {
//                 cJSON *json = cJSON_CreateObject();
//                 cJSON_AddNumberToObject(json, "width", display->width());
//                 cJSON_AddNumberToObject(json, "height", display->height());
//                 if (dynamic_cast<OledDisplay*>(display)) {
//                     cJSON_AddBoolToObject(json, "monochrome", true);
//                 } else {
//                     cJSON_AddBoolToObject(json, "monochrome", false);
//                 }
//                 return json;
//             });

// #if CONFIG_LV_USE_SNAPSHOT
//         AddUserOnlyTool("self.screen.snapshot", "Snapshot the screen and upload it to a specific URL",
//             PropertyList({
//                 Property("url", kPropertyTypeString),
//                 Property("quality", kPropertyTypeInteger, 80, 1, 100)
//             }),
//             [display](const PropertyList& properties) -> ReturnValue {
//                 auto url = properties["url"].value<std::string>();
//                 auto quality = properties["quality"].value<int>();

//                 std::string jpeg_data;
//                 if (!display->SnapshotToJpeg(jpeg_data, quality)) {
//                     throw std::runtime_error("Failed to snapshot screen");
//                 }

//                 ESP_LOGI(TAG, "Upload snapshot %u bytes to %s", jpeg_data.size(), url.c_str());
                
//                 // 构造multipart/form-data请求体
//                 std::string boundary = "----ESP32_SCREEN_SNAPSHOT_BOUNDARY";
                
//                 auto http = Board::GetInstance().GetNetwork()->CreateHttp(3);
//                 http->SetHeader("Content-Type", "multipart/form-data; boundary=" + boundary);
//                 if (!http->Open("POST", url)) {
//                     throw std::runtime_error("Failed to open URL: " + url);
//                 }
//                 {
//                     // 文件字段头部
//                     std::string file_header;
//                     file_header += "--" + boundary + "\r\n";
//                     file_header += "Content-Disposition: form-data; name=\"file\"; filename=\"screenshot.jpg\"\r\n";
//                     file_header += "Content-Type: image/jpeg\r\n";
//                     file_header += "\r\n";
//                     http->Write(file_header.c_str(), file_header.size());
//                 }

//                 // JPEG数据
//                 http->Write((const char*)jpeg_data.data(), jpeg_data.size());

//                 {
//                     // multipart尾部
//                     std::string multipart_footer;
//                     multipart_footer += "\r\n--" + boundary + "--\r\n";
//                     http->Write(multipart_footer.c_str(), multipart_footer.size());
//                 }
//                 http->Write("", 0);

//                 if (http->GetStatusCode() != 200) {
//                     throw std::runtime_error("Unexpected status code: " + std::to_string(http->GetStatusCode()));
//                 }
//                 std::string result = http->ReadAll();
//                 http->Close();
//                 ESP_LOGI(TAG, "Snapshot screen result: %s", result.c_str());
//                 return true;
//             });
        
//         AddUserOnlyTool("self.screen.preview_image", "Preview an image on the screen",
//             PropertyList({
//                 Property("url", kPropertyTypeString)
//             }),
//             [display](const PropertyList& properties) -> ReturnValue {
//                 auto url = properties["url"].value<std::string>();
//                 auto http = Board::GetInstance().GetNetwork()->CreateHttp(3);

//                 if (!http->Open("GET", url)) {
//                     throw std::runtime_error("Failed to open URL: " + url);
//                 }
//                 int status_code = http->GetStatusCode();
//                 if (status_code != 200) {
//                     throw std::runtime_error("Unexpected status code: " + std::to_string(status_code));
//                 }

//                 size_t content_length = http->GetBodyLength();
//                 char* data = (char*)heap_caps_malloc(content_length, MALLOC_CAP_8BIT);
//                 if (data == nullptr) {
//                     throw std::runtime_error("Failed to allocate memory for image: " + url);
//                 }
//                 size_t total_read = 0;
//                 while (total_read < content_length) {
//                     int ret = http->Read(data + total_read, content_length - total_read);
//                     if (ret < 0) {
//                         heap_caps_free(data);
//                         throw std::runtime_error("Failed to download image: " + url);
//                     }
//                     if (ret == 0) {
//                         break;
//                     }
//                     total_read += ret;
//                 }
//                 http->Close();

//                 auto image = std::make_unique<LvglAllocatedImage>(data, content_length);
//                 display->SetPreviewImage(std::move(image));
//                 return true;
//             });
// #endif // CONFIG_LV_USE_SNAPSHOT
//     }
// #endif // HAVE_LVGL

    // Assets download url
    // auto& assets = Assets::GetInstance();
    // if (assets.partition_valid()) {
    //     AddUserOnlyTool("self.assets.set_download_url", "Set the download url for the assets",
    //         PropertyList({
    //             Property("url", kPropertyTypeString)
    //         }),
    //         [](const PropertyList& properties) -> ReturnValue {
    //             auto url = properties["url"].value<std::string>();
    //             Settings settings("assets", true);
    //             settings.SetString("download_url", url);
    //             return true;
    //         });
    // }
}

void McpServer::AddTool(McpTool* tool) {
    // Prevent adding duplicate tools
    if (std::find_if(tools_.begin(), tools_.end(), [tool](const McpTool* t) { return t->name() == tool->name(); }) != tools_.end()) {
        ESP_LOGW(TAG, "Tool %s already added", tool->name().c_str());
        return;
    }

    ESP_LOGI(TAG, "Add tool: %s%s", tool->name().c_str(), tool->user_only() ? " [user]" : "");
    tools_.push_back(tool);
}

void McpServer::AddTool(const std::string& name, const std::string& description, const PropertyList& properties, std::function<ReturnValue(const PropertyList&)> callback) {
    AddTool(new McpTool(name, description, properties, callback));
}

void McpServer::AddUserOnlyTool(const std::string& name, const std::string& description, const PropertyList& properties, std::function<ReturnValue(const PropertyList&)> callback) {
    auto tool = new McpTool(name, description, properties, callback);
    tool->set_user_only(true);
    AddTool(tool);
}

void McpServer::ParseMessage(const std::string& message) {
    cJSON* json = cJSON_Parse(message.c_str());
    if (json == nullptr) {
        ESP_LOGE(TAG, "Failed to parse MCP message: %s", message.c_str());
        return;
    }
    ParseMessage(json);
    cJSON_Delete(json);
}

void McpServer::ParseCapabilities(const cJSON* capabilities) {
    auto vision = cJSON_GetObjectItem(capabilities, "vision");
    if (cJSON_IsObject(vision)) {
        auto url = cJSON_GetObjectItem(vision, "url");
        auto token = cJSON_GetObjectItem(vision, "token");
        if (cJSON_IsString(url)) {
            // auto camera = Board::GetInstance().GetCamera();
            // if (camera) {
            //     std::string url_str = std::string(url->valuestring);
            //     std::string token_str;
            //     if (cJSON_IsString(token)) {
            //         token_str = std::string(token->valuestring);
            //     }
            //     camera->SetExplainUrl(url_str, token_str);
            // }
        }
    }
}

void McpServer::ParseMessage(const cJSON* json) {
    // Check JSONRPC version
    auto version = cJSON_GetObjectItem(json, "jsonrpc");
    if (version == nullptr || !cJSON_IsString(version) || strcmp(version->valuestring, "2.0") != 0) {
        ESP_LOGE(TAG, "Invalid JSONRPC version: %s", version ? version->valuestring : "null");
        return;
    }
    
    // Check method
    auto method = cJSON_GetObjectItem(json, "method");
    if (method == nullptr || !cJSON_IsString(method)) {
        ESP_LOGE(TAG, "Missing method");
        return;
    }
    
    auto method_str = std::string(method->valuestring);
    if (method_str.find("notifications") == 0) {
        return;
    }
    
    // Check params
    auto params = cJSON_GetObjectItem(json, "params");
    if (params != nullptr && !cJSON_IsObject(params)) {
        ESP_LOGE(TAG, "Invalid params for method: %s", method_str.c_str());
        return;
    }

    auto id = cJSON_GetObjectItem(json, "id");
    if (id == nullptr || !cJSON_IsNumber(id)) {
        ESP_LOGE(TAG, "Invalid id for method: %s", method_str.c_str());
        return;
    }
    auto id_int = id->valueint;
    
    if (method_str == "initialize") {
        if (cJSON_IsObject(params)) {
            auto capabilities = cJSON_GetObjectItem(params, "capabilities");
            if (cJSON_IsObject(capabilities)) {
                ParseCapabilities(capabilities);
            }
        }
        // auto app_desc = esp_app_get_description();
        // std::string message = "{\"protocolVersion\":\"2024-11-05\",\"capabilities\":{\"tools\":{}},\"serverInfo\":{\"name\":\"" BOARD_NAME "\",\"version\":\"";
        // message += app_desc->version;
        std::string message = "{\"protocolVersion\":\"2024-11-05\",\"capabilities\":{\"tools\":{}},\"serverInfo\":{\"name\":\"aa_board\",\"version\":\"";
        message += "";
        message += "\"}}";

        
        ReplyResult(id_int, message);
    } else if (method_str == "tools/list") {
        std::string cursor_str = "";
        bool list_user_only_tools = false;
        if (params != nullptr) {
            auto cursor = cJSON_GetObjectItem(params, "cursor");
            if (cJSON_IsString(cursor)) {
                cursor_str = std::string(cursor->valuestring);
            }
            auto with_user_tools = cJSON_GetObjectItem(params, "withUserTools");
            if (cJSON_IsBool(with_user_tools)) {
                list_user_only_tools = with_user_tools->valueint == 1;
            }
        }
        GetToolsList(id_int, cursor_str, list_user_only_tools);
    } else if (method_str == "tools/call") {
        if (!cJSON_IsObject(params)) {
            ESP_LOGE(TAG, "tools/call: Missing params");
            ReplyError(id_int, "Missing params");
            return;
        }
        auto tool_name = cJSON_GetObjectItem(params, "name");
        if (!cJSON_IsString(tool_name)) {
            ESP_LOGE(TAG, "tools/call: Missing name");
            ReplyError(id_int, "Missing name");
            return;
        }
        auto tool_arguments = cJSON_GetObjectItem(params, "arguments");
        if (tool_arguments != nullptr && !cJSON_IsObject(tool_arguments)) {
            ESP_LOGE(TAG, "tools/call: Invalid arguments");
            ReplyError(id_int, "Invalid arguments");
            return;
        }
        DoToolCall(id_int, std::string(tool_name->valuestring), tool_arguments);
    } else {
        ESP_LOGE(TAG, "Method not implemented: %s", method_str.c_str());
        ReplyError(id_int, "Method not implemented: " + method_str);
    }
}

void McpServer::ReplyResult(int id, const std::string& result) {
    std::string payload = "{\"jsonrpc\":\"2.0\",\"id\":";
    payload += std::to_string(id) + ",\"result\":";
    payload += result;
    payload += "}";
    Application::GetInstance().SendMcpMessage(payload);
}

void McpServer::ReplyError(int id, const std::string& message) {
    std::string payload = "{\"jsonrpc\":\"2.0\",\"id\":";
    payload += std::to_string(id);
    payload += ",\"error\":{\"message\":\"";
    payload += message;
    payload += "\"}}";
    Application::GetInstance().SendMcpMessage(payload);
}

void McpServer::GetToolsList(int id, const std::string& cursor, bool list_user_only_tools) {
    const int max_payload_size = 8000;
    std::string json = "{\"tools\":[";
    
    bool found_cursor = cursor.empty();
    auto it = tools_.begin();
    std::string next_cursor = "";
    
    while (it != tools_.end()) {
        // 如果我们还没有找到起始位置，继续搜索
        if (!found_cursor) {
            if ((*it)->name() == cursor) {
                found_cursor = true;
            } else {
                ++it;
                continue;
            }
        }

        if (!list_user_only_tools && (*it)->user_only()) {
            ++it;
            continue;
        }
        
        // 添加tool前检查大小
        std::string tool_json = (*it)->to_json() + ",";
        if (json.length() + tool_json.length() + 30 > max_payload_size) {
            // 如果添加这个tool会超出大小限制，设置next_cursor并退出循环
            next_cursor = (*it)->name();
            break;
        }
        
        json += tool_json;
        ++it;
    }
    
    if (json.back() == ',') {
        json.pop_back();
    }
    
    if (json.back() == '[' && !tools_.empty()) {
        // 如果没有添加任何tool，返回错误
        ESP_LOGE(TAG, "tools/list: Failed to add tool %s because of payload size limit", next_cursor.c_str());
        ReplyError(id, "Failed to add tool " + next_cursor + " because of payload size limit");
        return;
    }

    if (next_cursor.empty()) {
        json += "]}";
    } else {
        json += "],\"nextCursor\":\"" + next_cursor + "\"}";
    }
    
    ReplyResult(id, json);
}

void McpServer::DoToolCall(int id, const std::string& tool_name, const cJSON* tool_arguments) {
    auto tool_iter = std::find_if(tools_.begin(), tools_.end(), 
                                 [&tool_name](const McpTool* tool) { 
                                     return tool->name() == tool_name; 
                                 });
    
    if (tool_iter == tools_.end()) {
        ESP_LOGE(TAG, "tools/call: Unknown tool: %s", tool_name.c_str());
        ReplyError(id, "Unknown tool: " + tool_name);
        return;
    }

    PropertyList arguments = (*tool_iter)->properties();
    try {
        for (auto& argument : arguments) {
            bool found = false;
            if (cJSON_IsObject(tool_arguments)) {
                auto value = cJSON_GetObjectItem(tool_arguments, argument.name().c_str());
                if (argument.type() == kPropertyTypeBoolean && cJSON_IsBool(value)) {
                    argument.set_value<bool>(value->valueint == 1);
                    found = true;
                } else if (argument.type() == kPropertyTypeInteger && cJSON_IsNumber(value)) {
                    argument.set_value<int>(value->valueint);
                    found = true;
                } else if (argument.type() == kPropertyTypeDouble && cJSON_IsNumber(value)) {
                    argument.set_value<double>(value->valuedouble);
                    found = true;
                } else if (argument.type() == kPropertyTypeString && cJSON_IsString(value)) {
                    argument.set_value<std::string>(value->valuestring);
                    found = true;
                }
            }

            if (!argument.has_default_value() && !found) {
                ESP_LOGE(TAG, "tools/call: Missing valid argument: %s", argument.name().c_str());
                ReplyError(id, "Missing valid argument: " + argument.name());
                return;
            }
        }
    } catch (const std::exception& e) {
        ESP_LOGE(TAG, "tools/call: %s", e.what());
        ReplyError(id, e.what());
        return;
    }

    // Use main thread to call the tool
    auto& app = Application::GetInstance();
    app.Schedule([this, id, tool_iter, arguments = std::move(arguments)]() {
        try {
            ReplyResult(id, (*tool_iter)->Call(arguments));
        } catch (const std::exception& e) {
            ESP_LOGE(TAG, "tools/call: %s", e.what());
            ReplyError(id, e.what());
        }
    });
}
