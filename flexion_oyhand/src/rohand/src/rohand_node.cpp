#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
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

// ---------------------------------------------------------------------------
// Per-hand configuration loaded from YAML
// ---------------------------------------------------------------------------
struct HandConfig {
    std::string name;           // e.g. "left" / "right"
    uint8_t     hand_id;        // CAN device ID
    std::string can_interface;  // e.g. "can0" / "can1"
    std::string topic_prefix;   // e.g. "/left/hand"
};

// ---------------------------------------------------------------------------
// One CAN bus: owns the socket + protocol objects.
// Hands sharing the same interface share one CanBus instance.
// All CAN calls must hold bus->mutex to avoid concurrent frame interleaving.
// ---------------------------------------------------------------------------
struct CanBus {
    int                            socket{-1};
    std::unique_ptr<OHandContext>  ctx;
    std::unique_ptr<OHandProtocol> protocol;
    std::mutex                     mutex;

    ~CanBus() {
        if (socket >= 0) close(socket);
    }
};

// ---------------------------------------------------------------------------
// Per-hand runtime state
// ---------------------------------------------------------------------------
struct HandInstance {
    HandConfig cfg;
    CanBus*    bus{nullptr};   // non-owning, points into ROHandCANNode::can_buses_

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr  target_sub;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr      current_pub;
    rclcpp::Publisher<std_msgs::msg::UInt8MultiArray>::SharedPtr    finger_pub;

    std::mutex           data_mutex;
    std::vector<double>  last_position;
    std::vector<double>  last_velocity;
    std::vector<double>  last_effort;
    std::vector<uint8_t> last_status;
    rclcpp::Time         last_data_time{0, 0, RCL_ROS_TIME};
};

// ---------------------------------------------------------------------------
// Main node
// ---------------------------------------------------------------------------
class ROHandCANNode : public rclcpp::Node {
public:
    ROHandCANNode() : Node("rohand_node") {
        RCLCPP_INFO(get_logger(), "Node %s initializing...", get_name());

        // ── Declare & read parameters ─────────────────────────────────────
        //
        // Four parallel arrays — must all have the same length:
        //   hands.names          : ["left",       "right"]
        //   hands.ids            : [21,            22]       (0x15, 0x16)
        //   hands.can_interfaces : ["can0",        "can1"]
        //   hands.topic_prefixes : ["/left/hand",  "/right/hand"]
        //
        declare_parameter<std::vector<std::string>>("hands.names",
            std::vector<std::string>{"right"});
        declare_parameter<int64_t>("hands.master_id", 
            0x10);
        declare_parameter<std::vector<int64_t>>("hands.ids",
            std::vector<int64_t>{0x16});
        declare_parameter<std::vector<std::string>>("hands.can_interfaces",
            std::vector<std::string>{"can1"});
        declare_parameter<std::vector<std::string>>("hands.topic_prefixes",
            std::vector<std::string>{"/f2/hand/right"});

        const auto names      = get_parameter("hands.names").as_string_array();
        // uint8_t master_id = static_cast<uint8_t>(get_parameter("hands.master_id").as_int());
        const auto master_id  = get_parameter("hands.master_id").as_int();
        const auto ids        = get_parameter("hands.ids").as_integer_array();
        const auto interfaces = get_parameter("hands.can_interfaces").as_string_array();
        const auto prefixes   = get_parameter("hands.topic_prefixes").as_string_array();

        if (names.size() != ids.size()        ||
            names.size() != interfaces.size() ||
            names.size() != prefixes.size())
        {
            RCLCPP_FATAL(get_logger(),
                "hands.names / ids / can_interfaces / topic_prefixes "
                "must all have the same length");
            throw std::runtime_error("Mismatched hand parameter arrays");
        }

        // ── Build HandConfig list ─────────────────────────────────────────
        for (size_t i = 0; i < names.size(); ++i) {
            HandConfig cfg;
            cfg.name          = names[i];
            cfg.hand_id       = static_cast<uint8_t>(ids[i]);
            cfg.can_interface = interfaces[i];
            cfg.topic_prefix  = prefixes[i];
            hand_configs_.push_back(cfg);
            RCLCPP_INFO(get_logger(),
                "  Hand '%s': id=0x%02X  can=%s  prefix='%s'",
                cfg.name.c_str(), cfg.hand_id,
                cfg.can_interface.c_str(), cfg.topic_prefix.c_str());
        }

        // ── Open CAN sockets (deduplicated: one socket per unique interface) ──
        for (const auto& cfg : hand_configs_) {
            if (can_buses_.count(cfg.can_interface) == 0) {
                auto bus    = std::make_unique<CanBus>();
                bus->socket = open_can_socket(cfg.can_interface);
                if (bus->socket < 0) {
                    throw std::runtime_error(
                        "Failed to open CAN socket on " + cfg.can_interface);
                }
                // bus->ctx      = std::make_unique<OHandContext>(bus->socket, 200, 0x10);
                bus->ctx      = std::make_unique<OHandContext>(bus->socket, 200, master_id);
                bus->protocol = std::make_unique<OHandProtocol>(bus->ctx.get());
                can_buses_[cfg.can_interface] = std::move(bus);
                RCLCPP_INFO(get_logger(),
                    "CAN socket opened: %s", cfg.can_interface.c_str());
            }
        }

        // ── Create per-hand instances (pub/sub) ───────────────────────────
        for (const auto& cfg : hand_configs_) {
            auto inst  = std::make_shared<HandInstance>();
            inst->cfg  = cfg;
            inst->bus  = can_buses_.at(cfg.can_interface).get();

            inst->target_sub = create_subscription<sensor_msgs::msg::JointState>(
                cfg.topic_prefix + "/target_joint_states", 
                10,
                [this, inst](const sensor_msgs::msg::JointState::SharedPtr msg) {
                    joint_states_callback(inst, msg);
                }
            );

            inst->current_pub = create_publisher<sensor_msgs::msg::JointState>(
                cfg.topic_prefix + "/current_joint_states", 
                10
            );

            inst->finger_pub = create_publisher<std_msgs::msg::UInt8MultiArray>(
                cfg.topic_prefix + "/finger_state", 
                10
            );

            hands_.push_back(inst);

            RCLCPP_INFO(get_logger(),
                "  [%s] sub : %s/target_joint_states",
                cfg.name.c_str(), cfg.topic_prefix.c_str());
            RCLCPP_INFO(get_logger(),
                "  [%s] pub : %s/current_joint_states  %s/finger_state",
                cfg.name.c_str(), cfg.topic_prefix.c_str(), cfg.topic_prefix.c_str());
        }

        // ── Verify protocol version for every hand ────────────────────────
        verify_protocol_version();

        // ── Start background publish thread ───────────────────────────────
        publish_thread_ = std::thread(&ROHandCANNode::publish_loop, this);

        RCLCPP_INFO(get_logger(),
            "Node ready: %zu hand(s) on %zu CAN bus(es)",
            hands_.size(), can_buses_.size());
    }

    ~ROHandCANNode() {
        running_ = false;
        if (publish_thread_.joinable()) publish_thread_.join();
        // CanBus destructors close sockets automatically
    }

private:
    // ── Open a non-blocking RAW CAN socket ───────────────────────────────
    int open_can_socket(const std::string& iface) {
        int s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (s < 0) {
            RCLCPP_ERROR(get_logger(), "socket() failed for %s", iface.c_str());
            return -1;
        }

        struct ifreq ifr{};
        std::strncpy(ifr.ifr_name, iface.c_str(), IFNAMSIZ - 1);

        if (ioctl(s, SIOCGIFINDEX, &ifr) < 0) {
            RCLCPP_ERROR(get_logger(),
                "SIOCGIFINDEX failed for '%s' — is the interface up?", iface.c_str());
            close(s);
            return -1;
        }

        struct sockaddr_can addr{};
        addr.can_family  = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(s, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
            RCLCPP_ERROR(get_logger(), "bind() failed for %s", iface.c_str());
            close(s);
            return -1;
        }

        int flags = fcntl(s, F_GETFL, 0);
        fcntl(s, F_SETFL, flags | O_NONBLOCK);
        return s;
    }

    // ── Protocol version check ────────────────────────────────────────────
    void verify_protocol_version() {
        for (int attempt = 0; attempt < 10; ++attempt) {
            int matched = 0;
            for (auto& inst : hands_) {
                uint8_t major = 0, minor = 0, remote_err = 0;
                uint8_t err;
                {
                    std::lock_guard<std::mutex> lk(inst->bus->mutex);
                    err = inst->bus->protocol->get_protocol_version(
                        inst->cfg.hand_id, &major, &minor, &remote_err);
                }
                if (err != HAND_RESP_SUCCESS) {
                    RCLCPP_ERROR(get_logger(),
                        "[%s] get_protocol_version error: 0x%02X",
                        inst->cfg.name.c_str(), err);
                    continue;
                }
                if (major == PROTOCOL_VERSION_MAJOR) {
                    ++matched;
                    RCLCPP_INFO(get_logger(),
                        "[%s] protocol version: %d.%d",
                        inst->cfg.name.c_str(), major, minor);
                } else {
                    RCLCPP_ERROR(get_logger(),
                        "[%s] protocol version mismatch: got %d, expected %d",
                        inst->cfg.name.c_str(), major, PROTOCOL_VERSION_MAJOR);
                }
            }
            if (matched == static_cast<int>(hands_.size())) return;
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
        throw std::runtime_error("Failed to verify protocol version for all hands");
    }

    // ── Target joint states callback ──────────────────────────────────────
    void joint_states_callback(
        const std::shared_ptr<HandInstance>&       inst,
        const sensor_msgs::msg::JointState::SharedPtr& msg)
    {
        // Optional: validate frame_id matches this hand
        const std::string& fid = msg->header.frame_id;
        if (!fid.empty() && fid.rfind(FRAME_ID_PREFIX, 0) == 0) {
            auto fid_id = static_cast<uint8_t>(
                std::stoi(fid.substr(strlen(FRAME_ID_PREFIX))));
            if (fid_id != inst->cfg.hand_id) {
                RCLCPP_WARN(get_logger(),
                    "[%s] frame_id mismatch: got 0x%02X, expected 0x%02X",
                    inst->cfg.name.c_str(), fid_id, inst->cfg.hand_id);
                return;
            }
        }

        std::vector<uint16_t> speed_data, position_data;
        speed_data.reserve(msg->velocity.size());
        position_data.reserve(msg->position.size());
        for (double v : msg->velocity) speed_data.push_back(static_cast<uint16_t>(v));
        for (double p : msg->position) position_data.push_back(static_cast<uint16_t>(p));

        std::vector<float>   position, angle, current, force;
        std::vector<uint8_t> status;
        uint8_t remote_err = 0, err;

        {
            std::lock_guard<std::mutex> lk(inst->bus->mutex);
            err = inst->bus->protocol->set_custom(
                inst->cfg.hand_id,
                &speed_data, &position_data, nullptr,
                SUB_CMD_GET_ANGLE | SUB_CMD_GET_STATUS,
                &position, &angle, &current, &force, &status,
                &remote_err);
        }

        if (err == HAND_RESP_SUCCESS) {
            std::lock_guard<std::mutex> lk(inst->data_mutex);
            inst->last_position.assign(angle.begin(), angle.end());
            inst->last_effort.assign(force.begin(), force.end());
            inst->last_velocity.clear();
            inst->last_status    = status;
            inst->last_data_time = this->now();
        } else {
            RCLCPP_ERROR(get_logger(),
                "[%s] set_custom failed: 0x%02X", inst->cfg.name.c_str(), err);
        }
    }

    // ── Background publish loop ───────────────────────────────────────────
    void publish_loop() {
        const auto period = std::chrono::milliseconds(1000 / PUB_RATE);
        while (rclcpp::ok() && running_) {
            auto t0 = std::chrono::steady_clock::now();
            for (auto& inst : hands_) publish_hand_state(inst);
            auto elapsed = std::chrono::steady_clock::now() - t0;
            if (elapsed < period) std::this_thread::sleep_for(period - elapsed);
        }
    }

    // ── Publish one hand's state ──────────────────────────────────────────
    void publish_hand_state(const std::shared_ptr<HandInstance>& inst) {
        auto js = sensor_msgs::msg::JointState();
        auto fs = std_msgs::msg::UInt8MultiArray();

        js.header.frame_id =
            std::string(FRAME_ID_PREFIX) + std::to_string(inst->cfg.hand_id);
        js.name = {"thumb", "index", "middle", "ring", "little", "thumb_rotation"};

        const auto now       = this->now();
        bool       use_cache = false;
        {
            std::lock_guard<std::mutex> lk(inst->data_mutex);
            use_cache = ((now - inst->last_data_time).seconds() < 0.5 / PUB_RATE);
        }

        if (!use_cache) {
            std::vector<float>   position, angle, current, force;
            std::vector<uint8_t> status;
            uint8_t remote_err = 0, err;

            {
                std::lock_guard<std::mutex> lk(inst->bus->mutex);
                err = inst->bus->protocol->set_custom(
                    inst->cfg.hand_id,
                    nullptr, nullptr, nullptr,
                    SUB_CMD_GET_POS | SUB_CMD_GET_ANGLE | SUB_CMD_GET_STATUS,
                    &position, &angle, &current, &force, &status,
                    &remote_err);
            }

            if (err != HAND_RESP_SUCCESS) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                    "[%s] get hand state failed: 0x%02X",
                    inst->cfg.name.c_str(), err);
                return;
            }

            js.position.assign(position.begin(), position.end());
            js.effort.assign(force.begin(), force.end());
            js.velocity.clear();
            fs.data = status;
        } else {
            std::lock_guard<std::mutex> lk(inst->data_mutex);
            js.position = inst->last_position;
            js.velocity = inst->last_velocity;
            js.effort   = inst->last_effort;
            fs.data     = inst->last_status;
        }

        js.header.stamp = this->now();
        inst->current_pub->publish(js);
        inst->finger_pub->publish(fs);
    }

    // ── Members ───────────────────────────────────────────────────────────
    std::vector<HandConfig>                    hand_configs_;

    // One CanBus per unique interface name.
    // Hands on the same interface share one socket and one OHandProtocol.
    std::unordered_map<std::string, std::unique_ptr<CanBus>> can_buses_;

    std::vector<std::shared_ptr<HandInstance>> hands_;

    std::thread       publish_thread_;
    std::atomic<bool> running_{true};
};

// ---------------------------------------------------------------------------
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