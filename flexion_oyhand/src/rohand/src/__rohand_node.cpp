#include <chrono>
#include <memory>
#include <string>
#include <vector>
#include <thread>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <net/if.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <unistd.h>

#include <fcntl.h>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "rohand_can_protocol.h"

constexpr const char* FRAME_ID_PREFIX = "rohand_";
constexpr int PUB_RATE = 30; // Hz

class ROHandCANNode : public rclcpp::Node {
public:
    ROHandCANNode() : Node("rohand_node") {
        RCLCPP_INFO(this->get_logger(), "Node %s initializing...", this->get_name());

        // Declare parameters
        this->declare_parameter<std::string>("can_interface", "can1");
        // this->declare_parameter<uint8_t>("can_master_id", 0x10);
        // this->declare_parameter<std::vector<int64_t>>("hand_ids", std::vector<int64_t>{2});
        this->declare_parameter<std::vector<int64_t>>("hand_ids", std::vector<int64_t>{
            // 0x15,   // 左手 21
            0x16    // 右手 22
        });

        // Get parameters
        can_interface_ = this->get_parameter("can_interface").as_string();
        auto hand_ids_int64 = this->get_parameter("hand_ids").as_integer_array();
        for (auto id : hand_ids_int64) {
            hand_ids_.push_back(static_cast<uint8_t>(id));
        }

        RCLCPP_INFO(this->get_logger(), "CAN interface: %s, hand_ids: [%s]",
                   can_interface_.c_str(), vector_to_string(hand_ids_).c_str());

        // Initialize CAN socket
        can_socket_ = init_can_socket(can_interface_);
        if (can_socket_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize CAN socket");
            throw std::runtime_error("Failed to initialize CAN socket");
        }

        RCLCPP_INFO(this->get_logger(), "CAN socket initialized on %s", can_interface_.c_str());

        // Initialize protocol
        ctx_ = std::make_unique<OHandContext>(can_socket_, 200, 0x10);
        protocol_ = std::make_unique<OHandProtocol>(ctx_.get());

        // Create subscribers and publishers
        joint_states_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
            // "~/target_joint_states", 10,
            "/f2/hand/target_joint_states", 
            10,
            std::bind(&ROHandCANNode::joint_states_callback, this, std::placeholders::_1)
        );

        joint_states_pub_ = this->create_publisher<sensor_msgs::msg::JointState>(
            // "~/current_joint_states", 
            "/f2/hand/current_joint_states", 
            10
        );

        finger_states_pub_ = this->create_publisher<std_msgs::msg::UInt8MultiArray>(
            // "~/finger_state", 
            "/f2/hand/finger_state", 
            10
        );

        // Verify protocol version
        verify_protocol_version();

        // Start publishing thread
        publish_thread_ = std::thread(&ROHandCANNode::publish_loop, this);

        RCLCPP_INFO(this->get_logger(), "Node initialized successfully");
    }

    ~ROHandCANNode() {
        running_ = false;
        if (publish_thread_.joinable()) {
            publish_thread_.join();
        }
        if (can_socket_ >= 0) {
            close(can_socket_);
        }
    }

private:
    int init_can_socket(const std::string& interface) {
        int s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (s < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to create socket");
            return -1;
        }

        struct ifreq ifr;
        std::strncpy(ifr.ifr_name, interface.c_str(), IFNAMSIZ - 1);
        ifr.ifr_name[IFNAMSIZ - 1] = '\0';

        if (ioctl(s, SIOCGIFINDEX, &ifr) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to get interface index for %s", interface.c_str());
            close(s);
            return -1;
        }

        struct sockaddr_can addr;
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to bind socket");
            close(s);
            return -1;
        }

        // Set non-blocking mode
        int flags = fcntl(s, F_GETFL, 0);
        fcntl(s, F_SETFL, flags | O_NONBLOCK);

        return s;
    }

    void verify_protocol_version() {
        for (int attempt = 0; attempt < 10; attempt++) {
            int matched_cnt = 0;

            for (uint8_t hand_id : hand_ids_) {
                uint8_t major = 0, minor = 0, remote_err = 0;
                uint8_t err = protocol_->get_protocol_version(hand_id, &major, &minor, &remote_err);

                if (err != HAND_RESP_SUCCESS) {
                    RCLCPP_ERROR(this->get_logger(),
                               "get_protocol_version() returned error: 0x%02X for hand %d",
                               err, hand_id);
                    continue;
                }

                if (major == PROTOCOL_VERSION_MAJOR) {
                    matched_cnt++;
                    RCLCPP_INFO(this->get_logger(),
                              "Hand %d protocol version: %d.%d", hand_id, major, minor);
                } else {
                    RCLCPP_ERROR(this->get_logger(),
                               "Hand %d protocol version mismatch. Got %d, expected %d",
                               hand_id, major, PROTOCOL_VERSION_MAJOR);
                }
            }

            if (matched_cnt == static_cast<int>(hand_ids_.size())) {
                return;
            }

            std::this_thread::sleep_for(std::chrono::seconds(1));
        }

        throw std::runtime_error("Failed to verify protocol version for all hands");
    }

    void joint_states_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
        RCLCPP_INFO(this->get_logger(), "Received target joint states");

        // Extract hand_id from frame_id
        std::string frame_id = msg->header.frame_id;
        if (frame_id.find(FRAME_ID_PREFIX) != 0) {
            RCLCPP_WARN(this->get_logger(), "Invalid frame_id format: %s", frame_id.c_str());
            return;
        }

        int hand_id = std::stoi(frame_id.substr(strlen(FRAME_ID_PREFIX)));

        // Check if this hand_id is in our list
        if (std::find(hand_ids_.begin(), hand_ids_.end(), hand_id) == hand_ids_.end()) {
            RCLCPP_WARN(this->get_logger(), "Unknown hand_id: %d", hand_id);
            return;
        }

        // Convert velocity and position to appropriate format
        std::vector<uint16_t> speed_data;
        std::vector<uint16_t> position_data;
        std::vector<float> angle_data;

        for (size_t i = 0; i < msg->velocity.size(); i++) {
            speed_data.push_back(static_cast<uint16_t>(msg->velocity[i]));
        }

        // for (size_t i = 0; i < msg->position.size(); i++) {
        //     angle_data.push_back(static_cast<float>(msg->position[i]));
        // }

        for (size_t i = 0; i < msg->position.size(); i++) {
            position_data.push_back(static_cast<uint16_t>(msg->position[i]));
        }

        // Send command and get response
        std::vector<float> position, angle, current, force;
        std::vector<uint8_t> status;
        uint8_t remote_err = 0;

        uint8_t err = protocol_->set_custom(
            hand_id,
            &speed_data,
            &position_data,
            nullptr,
            // &angle_data,
            SUB_CMD_GET_ANGLE | SUB_CMD_GET_STATUS,
            &position,
            &angle,
            &current,
            &force,
            &status,
            &remote_err);

        if (err == HAND_RESP_SUCCESS) {
            std::lock_guard<std::mutex> lock(data_mutex_);

            // last_position_ = angle;
            // last_effort_ = force;
            
            
            last_position_.clear();
            last_position_.reserve(angle.size());
            for (const auto& val : angle) {
                last_position_.push_back(static_cast<double>(val));
            }
            last_effort_.clear();
            last_effort_.reserve(force.size());
            for (const auto& val : force) {
                last_effort_.push_back(static_cast<double>(val));
            }

            last_velocity_.clear();

            last_status_ = status;
            last_data_time_ = this->now();
        } else {
            RCLCPP_ERROR(this->get_logger(), "set_custom failed with error: 0x%02X", err);
        }
    }

    void publish_loop() {
        auto period = std::chrono::milliseconds(1000 / PUB_RATE);

        while (rclcpp::ok() && running_) {
            auto start = std::chrono::steady_clock::now();

            for (uint8_t hand_id : hand_ids_) {
                publish_hand_state(hand_id);
            }

            auto end = std::chrono::steady_clock::now();
            auto elapsed = end - start;
            
            if (elapsed < period) {
                std::this_thread::sleep_for(period - elapsed);
            }
        }
    }

    void publish_hand_state(uint8_t hand_id) {
        auto joint_states = sensor_msgs::msg::JointState();
        auto finger_states = std_msgs::msg::UInt8MultiArray();

        joint_states.header.stamp = this->now();
        joint_states.header.frame_id = std::string(FRAME_ID_PREFIX) + std::to_string(hand_id);
        joint_states.name = {"thumb", "index", "middle", "ring", "little", "thumb_rotation"};

        auto now = this->now();
        bool use_cached_data = false;

        {
            std::lock_guard<std::mutex> lock(data_mutex_);
            auto age = (now - last_data_time_).seconds();
            use_cached_data = (age < 0.5 / PUB_RATE);
        }

        if (!use_cached_data) {
            // Fetch fresh data
            std::vector<float> position, angle, current, force;
            std::vector<uint8_t> status;
            uint8_t remote_err = 0;

            uint8_t err = protocol_->set_custom(
                hand_id,
                nullptr,
                nullptr,
                nullptr,
                SUB_CMD_GET_POS | SUB_CMD_GET_ANGLE | SUB_CMD_GET_STATUS,
                &position,
                &angle,
                &current,
                &force,
                &status,
                &remote_err);

            if (err != HAND_RESP_SUCCESS) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                    "Failed to get hand state: 0x%02X", err);
                return;
            }

            // joint_states.position = angle;
            joint_states.position.clear();
            joint_states.position.reserve(position.size());
            for (const auto& val : position) {
                joint_states.position.push_back(static_cast<double>(val));
            }

            joint_states.velocity = std::vector<double>();
            // joint_states.effort = force;
            joint_states.effort.clear();
            joint_states.effort.reserve(force.size());
            for (const auto& val : force) {
                joint_states.effort.push_back(static_cast<double>(val));
            }

            finger_states.data = status;
        } else {
            // Use cached data
            std::lock_guard<std::mutex> lock(data_mutex_);
            joint_states.position = last_position_;
            joint_states.velocity = last_velocity_;
            joint_states.effort = last_effort_;
            finger_states.data = last_status_;
        }

        joint_states.header.stamp = this->now();
        joint_states_pub_->publish(joint_states);
        finger_states_pub_->publish(finger_states);
    }

    std::string vector_to_string(const std::vector<uint8_t>& vec) {
        std::string result;
        for (size_t i = 0; i < vec.size(); i++) {
            result += std::to_string(vec[i]);
            if (i < vec.size() - 1) result += ", ";
        }
        return result;
    }

    // Members
    std::string can_interface_;
    std::vector<uint8_t> hand_ids_;
    int can_socket_;
    std::unique_ptr<OHandContext> ctx_;
    std::unique_ptr<OHandProtocol> protocol_;

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_states_sub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_states_pub_;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr finger_states_pub_;

    std::thread publish_thread_;
    std::atomic<bool> running_{true};

    // Cached data
    std::mutex data_mutex_;
    // std::vector<double> last_position_;
    // std::vector<double> last_velocity_;
    // std::vector<double> last_effort_;
    std::vector<double> last_position_;
    std::vector<double> last_velocity_;
    std::vector<double> last_effort_;
    std::vector<uint8_t> last_status_;
    rclcpp::Time last_data_time_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    
    try {
        auto node = std::make_shared<ROHandCANNode>();
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(rclcpp::get_logger("rohand_node"), "Exception: %s", e.what());
        return 1;
    }

    rclcpp::shutdown();
    return 0;
}