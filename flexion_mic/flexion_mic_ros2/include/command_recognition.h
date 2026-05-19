#ifndef __CALL_COMMAND_RECOGNITION_H_
#define __CALL_COMMAND_RECOGNITION_H_

#include <iostream>
#include <vector>
#include <unistd.h>
#include <inttypes.h>
#include <play_path.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/int8.hpp>
#include <std_msgs/msg/int32.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include "flexion_mic_msg/msg/motion_control.hpp"
#include "flexion_msgs/msg/position_cmd.hpp"
#include "flexion_msgs/msg/agv_position.hpp"
#include "flexion_msgs/msg/agv_state.hpp"
#include <algorithm>
#include "audio/audio_controller.h"
#include "audio/audio_feedback.h"

using namespace std;
using std::placeholders::_1;
using std::placeholders::_2;

const string AGV_TOPIC = "/f1/agv/goto";
const string AGV_STATE_TOPIC = "/f1/agv/state";
const string FTSERVO_POS_TOPIC = "/f1/ftservo/pos";
const string FTSERVO_ACTION_TOPIC = "/f1/ftservo/action";

// const string EYOU_TOPIC = "/f1/eyou/pos";
// const string LD2_TOPIC = "/f1/ld2/pos";
const string BODY_TOPIC = "/f1/body/pos";

const uint32_t POS_STEP_LD2 = 10000;  //滑轨每次移动步进值 10000
const uint32_t POS_STEP_EYOU = 10;  //摆臂每次移动步进值 10
const uint32_t ANGLE_STEP_FTSERVO = 1; //舵机每次移动步进值 1度
const uint32_t ANGLE_STEP_EYOU = 10;  //亿佑电机每次移动步进值 10度

namespace RobotCommand {
    constexpr const char* CMD_START_NAV = "开始巡检";
    constexpr const char* CMD_STOP_NAV = "停止巡检";
    constexpr const char* CMD_POINT_START = "回到出品点";
    constexpr const char* CMD_POINT_CHARGE = "去充电";
    constexpr const char* CMD_POINT_CHARGE_2 = "回去充电";
    constexpr const char* CMD_POINT_CHARGE_3 = "充电";
    constexpr const char* CMD_POINT_A = "去A点";
    constexpr const char* CMD_POINT_A_2 = "A点";
    constexpr const char* CMD_POINT_B = "去B点";
    constexpr const char* CMD_POINT_B_2 = "B点";

    constexpr const char* CMD_POINT_C = "去C点";
    constexpr const char* CMD_POINT_C_2 = "C点";
    constexpr const char* CMD_POINT_D = "去D点";
    constexpr const char* CMD_POINT_D_2 = "D点";
    
    constexpr const char* CMD_POINT_E = "去E点";
    constexpr const char* CMD_POINT_E_2 = "E点";
    constexpr const char* CMD_POINT_F = "去F点";
    constexpr const char* CMD_POINT_F_2 = "F点";

    constexpr const char* CMD_SHOW_HAND = "展示手势";

    constexpr const char* CMD_TO_OFFICE = "去办公室";
    constexpr const char* CMD_TO_MEETING_ROOM = "去会议室";
    constexpr const char* CMD_COME_HERE = "过来";
    constexpr const char* CMD_SLEEP = "休眠";
    constexpr const char* CMD_WAKEUP = "唤醒";
    constexpr const char* CMD_FOLLOW_ON = "开始跟随";
    constexpr const char* CMD_FOLLOW_OFF = "停止跟随";

    constexpr const char* CMD_FAIL_5 = "失败5次";
    constexpr const char* CMD_FAIL_10 = "失败10次";
    constexpr const char* CMD_OBSTACLE = "遇到障碍物";
    constexpr const char* CMD_BATTERY_REMAIN = "剩余电量";
    constexpr const char* CMD_ACTION_OPEN_DOOR = "去开门";
    constexpr const char* CMD_ACTION_POUR_WATER = "倒水";
    constexpr const char* CMD_ACTION_BODY_UP = "身体上升";
    constexpr const char* CMD_ACTION_BODY_DOWN = "身体下降";
    constexpr const char* CMD_ACTION_BODY_FORWARD = "身体前倾";
    constexpr const char* CMD_ACTION_BODY_BACKWARD = "身体后仰";
    constexpr const char* CMD_ACTION_CAMERA_FORWARD = "摄像头前倾";
    constexpr const char* CMD_ACTION_CAMERA_BACKWARD = "摄像头后仰";
    constexpr const char* CMD_ACTION_VOLUME_UP = "调高音量";
    constexpr const char* CMD_ACTION_VOLUME_DOWN = "调低音量";
    constexpr const char* CMD_ACTION_VOLUME_MUTE = "设置静音";
    constexpr const char* CMD_ACTION_VOLUME_UNMUTE = "取消静音";
    constexpr const char* CMD_NOD = "点点头";
    constexpr const char* CMD_NOD_2 = "点头";
    
    constexpr const char* CMD_STOP = "停下";
    
    constexpr const char* CMD_FOWRARD = "前进";
    constexpr const char* CMD_BACKWARD = "后退";
    constexpr const char* CMD_LEFT_TURN = "左转";
    constexpr const char* CMD_RIGHT_TURN = "右转";
    constexpr const char* CMD_LEFT_SHIFT = "左移";
    constexpr const char* CMD_RIGHT_SHIFT = "右移";

    constexpr const char* CMD_REMAINING_BATTERY = "剩余电量";
    constexpr const char* CMD_SYSTEM_STATE = "系统状态";
}

class Command : public rclcpp::Node{
public:
	using ClientT = nav2_msgs::action::NavigateToPose;
	using GoalHandle_ = rclcpp_action::ClientGoalHandle<ClientT>;
	Command(const std::string &node_name,
         const rclcpp::NodeOptions &options);
	~Command();
	void run();

private:
	int voice_flag = 0;
	bool if_akm;
	float line_vel_x,ang_vel_z,turn_line_vel_x;
	float A_position_x,A_position_y,A_orientation_z,A_orientation_w;
	float B_position_x,B_position_y,B_orientation_z,B_orientation_w;
	float C_position_x,C_position_y,C_orientation_z,C_orientation_w;
	vector<float> point;
	string sw = "on";
	
	flexion_mic_msg::msg::MotionControl motion_;

	rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr awake_flag_pub,laser_follow_flag_pub;
    rclcpp::Publisher<flexion_mic_msg::msg::MotionControl>::SharedPtr motion_msg_pub;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_nav_pub;

    rclcpp::Subscription<std_msgs::msg::Int8>::SharedPtr voice_flag_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr voice_words_sub;

    //发布各种主题，驱动相关电机运动
	rclcpp::Publisher<flexion_msgs::msg::PositionCmd>::SharedPtr body_pub;
	rclcpp::Publisher<flexion_msgs::msg::PositionCmd>::SharedPtr ftservo_pos_pub;
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr ftservo_action_pub;
	rclcpp::Publisher<flexion_msgs::msg::AgvPosition>::SharedPtr agv_pub;

    rclcpp_action::Client<ClientT>::SharedPtr goal_client;

	uint32_t pos_ftservo, pos_eyou, pos_ld2;

    int node_kill(const char* progress);

    void voice_flag_Callback(const std_msgs::msg::Int8::SharedPtr msg);
    void voice_words_Callback(const std_msgs::msg::String::SharedPtr msg);

    void send_goal(vector<float> msg);
	void cancel_goal();
	// void goal_response_callback(std::shared_future<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>::SharedPtr> future);
    void goal_response_callback(std::shared_ptr<rclcpp_action::ClientGoalHandle<nav2_msgs::action::NavigateToPose>> goal_handle);
	void feedback_callback(GoalHandle_::SharedPtr, const std::shared_ptr<const ClientT::Feedback> feedback);
	void result_callback(const GoalHandle_::WrappedResult & result);
	void on_navigation_complete(rclcpp_action::ResultCode result_code);
	


	// 新增
	using CommandHandler = std::function<void()>;
	std::unordered_map<std::string, CommandHandler> command_map_;
	void initCommandMap();
	void handleCommand(const std::string& command);
    void voice_words_Callback_2(const std_msgs::msg::String::SharedPtr msg);

    // 音量控制
    std::unique_ptr<AudioController> audio_ctrl;

    // agv状态
    rclcpp::Subscription<flexion_msgs::msg::AgvState>::SharedPtr agv_state_sub;
    void agv_state_callback(const flexion_msgs::msg::AgvState::SharedPtr msg);
    flexion_msgs::msg::AgvState agv_state_;
    std::mutex state_mutex_;
    bool agv_state_received_;

    // 解析电量
    float get_battery(const flexion_msgs::msg::AgvState &msg);
};

#endif
