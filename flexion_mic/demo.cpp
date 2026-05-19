#include <chrono>
#include <memory>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "std_msgs/msg/string.hpp"

// #include "eyou_msgs/msg/position_cmd.hpp"
// #include "ld2_msgs/msg/position_cmd.hpp"
#include "flexion_msgs/msg/position_cmd.hpp"
#include "flexion_msgs/msg/agv_position.hpp"

class RobotController : public rclcpp::Node
{
public:
    RobotController() : Node("robot_controller")
    {
        agv_pub = this->create_publisher<std_msgs::msg::String>("/agv/goto", 10);
        // eyou_pub = this->create_publisher<eyou_msgs::msg::PositionCmd>("/eyou/pos", 10);
        // ld2_pub = this->create_publisher<ld2_msgs::msg::PositionCmd>("/ld2/pos", 10);
        eyou_pub = this->create_publisher<flexion_msgs::msg::PositionCmd>("/eyou/pos", 10);
        ld2_pub = this->create_publisher<flexion_msgs::msg::PositionCmd>("/ld2/pos", 10);
        
        // 开始执行任务
        execute_mission();
    }

private:
    void execute_mission()
    {
        RCLCPP_INFO(this->get_logger(), "=== 开始执行任务 ===");
        
        // 导航到出品点
        RCLCPP_INFO(this->get_logger(), "导航去出品点...");
        navigate_to_point_a();
        pause_for_seconds(15);
        
        // 身体上升
        RCLCPP_INFO(this->get_logger(), "执行身体上身动作...");
        control_body_upper();
        pause_for_seconds(15);
        
        // 身体下降
        RCLCPP_INFO(this->get_logger(), "执行身体下降动作...");
        control_body_down();
        pause_for_seconds(15);
        
        // 身体前倾
        RCLCPP_INFO(this->get_logger(), "执行身体前倾动作...");
        control_lean_forward();
        pause_for_seconds(15);
        
        // 身体后仰
        RCLCPP_INFO(this->get_logger(), "执行身体后仰动作...");
        control_lean_backward();
        pause_for_seconds(15);

        // // 摄像头前倾
        // RCLCPP_INFO(this->get_logger(), "执行摄像头前倾动作...");
        // control_tilt_down();
        // pause_for_seconds(15);
        
        // // 摄像头后仰
        // RCLCPP_INFO(this->get_logger(), "执行摄像头后仰动作...");
        // control_tilt_up();
        // pause_for_seconds(15);

        RCLCPP_INFO(this->get_logger(), "=== 任务执行完成 ===");
    }
    
    // 导航到出品点
    bool navigate_to_point_a()
    {
        flexion_msgs::msg::AgvPosition agv_msg;
        agv_msg.flag = 1;
        agv_msg.target = "出品点";
        agv_pub->publish(agv_msg);
    }

    // 身体上升
    void control_body_upper()
    {
        // ld2_msgs::msg::PositionCmd position_cmd_msg;
        flexion_msgs::msg::PositionCmd position_cmd_msg;
        position_cmd_msg.canid = 0x10;
        position_cmd_msg.abs = 0;
        position_cmd_msg.q = 60000;
        ld2_pub->publish(position_cmd_msg);
    }

    // 身体下降
    void control_body_down()
    {
        // ld2_msgs::msg::PositionCmd position_cmd_msg;
        flexion_msgs::msg::PositionCmd position_cmd_msg;
        position_cmd_msg.canid = 0x10;
        position_cmd_msg.abs = 0;
        position_cmd_msg.q = -60000;
        ld2_pub->publish(position_cmd_msg);
    }


    // ==============================

    // 身体前倾
    void control_lean_forward()
    {
        // eyou_msgs::msg::PositionCmd position_cmd_msg;
        flexion_msgs::msg::PositionCmd position_cmd_msg;
        position_cmd_msg.canid = 0x01;
        position_cmd_msg.q = 10;
        eyou_pub->publish(position_cmd_msg);
    }

    // 身体后仰
    void control_lean_backward()
    {
        // eyou_msgs::msg::PositionCmd position_cmd_msg;
        flexion_msgs::msg::PositionCmd position_cmd_msg;
        position_cmd_msg.canid = 0x01;
        position_cmd_msg.q = -10;
        eyou_pub->publish(position_cmd_msg);
    }

    // // 摄像头前倾
    // void control_tilt_down()
    // {
        
    // }

    // // 摄像头后仰
    // void control_tilt_up()
    // {

    // }

    
    void pause_for_seconds(int seconds)
    {
        RCLCPP_INFO(this->get_logger(), "停顿 %d 秒...", seconds);
        for (int i = seconds; i > 0; i--) {
            RCLCPP_INFO(this->get_logger(), "剩余: %d 秒", i);
            std::this_thread::sleep_for(1s);
        }
    }
    
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr agv_pub;
    // rclcpp::Publisher<eyou_msgs::msg::PositionCmd>::SharedPtr eyou_pub;
	// rclcpp::Publisher<ld2_msgs::msg::PositionCmd>::SharedPtr ld2_pub;
    rclcpp::Publisher<flexion_msgs::msg::PositionCmd>::SharedPtr eyou_pub;
	rclcpp::Publisher<flexion_msgs::msg::PositionCmd>::SharedPtr ld2_pub;

    bool navigation_complete_ = false;
};

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RobotController>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}