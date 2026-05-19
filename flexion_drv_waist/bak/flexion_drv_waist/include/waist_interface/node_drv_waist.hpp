#pragma once

#include <iostream>
#include <thread>
#include <iomanip>
#include <csignal>
#include <mutex>
#include <vector>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "eu_harmonic.h"
#include "flexion_msgs/msg/position_cmd.hpp"
#include "flexion_msgs/msg/string_cmd.hpp"
#include "flexion_msgs/msg/motor_cmd.hpp"
#include "flexion_msgs/msg/motor_state.hpp"
#include "flexion_msgs/msg/low_cmd.hpp"
#include "flexion_msgs/msg/low_state.hpp"
#include "waist_interface/visibility_control.h"

#include <cmath>
#include <algorithm>
#include <chrono>
#include <mutex>
#include <queue>
#include <string>
#include <geometry_msgs/msg/point.hpp>

#define GEAR_RATE 121
#define P_MAX 65535 * GEAR_RATE
#define P_MIN (-1) * 65535 * GEAR_RATE
#define PULSE_PER_DEGREE (65535 * GEAR_RATE / 360)

namespace flexion_interface
{

// 控制模式枚举
enum class MotorMode
{
  PP = 0,  // 轮廓位置模式
  CSP = 1  // 周期性同步位置模式
};

const int ITPV = 4;  // 插补周期(Interpolation Time Period Value)，单位：ms

// 基类控制器接口
class MotorController
{
public:
  virtual ~MotorController() = default;

  virtual int initialize(std::vector<unsigned> id_list, huint8 devIndex) = 0;
  virtual void enable(uint8_t motor_id, huint8 devIndex, unsigned ctlword) = 0;
  virtual void disable(uint8_t motor_id, huint8 devIndex) = 0;
  virtual void setTargetPosition(uint8_t motor_id, huint8 devIndex, int32_t position, unsigned ctlword) = 0;
  virtual int update(uint8_t motor_id, huint8 devIndex) = 0;
  virtual void stop(uint8_t motor_id, huint8 devIndex) = 0;
  virtual double getCurrentPosition(uint8_t motor_id, huint8 devIndex) = 0;
  virtual bool isTargetReached(uint8_t motor_id, huint8 devIndex) = 0;
  // PP特有方法,CSP置空
  virtual void setProfileParameters(uint8_t motor_id, huint8 devIndex, huint32 vel, huint32 acc, huint32 dec)=0;
  virtual void setQuickStopDeceleration(uint8_t motor_id, huint8 devIndex, huint32 quick_stop_dec)=0;
};

// CSP控制器（周期性同步位置模式）
class CSPController : public MotorController
{
private:
  struct MotorState
  {
    int32_t actual_position = 0;
    int32_t actual_velocity = 0;
    int16_t actual_torque = 0;
    uint16_t status_word = 0;
    bool is_initialized = false;
    bool is_moving = false;
    int32_t target_position = 0;
    rclcpp::Time last_update_time;
    rclcpp::Time move_start_time;
  };

  std::mutex state_mutex_;

  // CSP控制参数
  const huint32 csp_velocity_ = 1000;      // 转速 (rpm)
  const huint32 csp_acceleration_ = 1000;  // 加速度 (rpm/s)
  const huint32 csp_deceleration_ = 1000;  // 减速度 (rpm/s)

  bool isSync;                             // 是否采用同步方式
  huint8 type;

public:
  std::map<uint8_t, MotorState> motor_states_;

  int initialize(std::vector<unsigned> id_list, huint8 devIndex) override;
  void enable(uint8_t motor_id, huint8 devIndex, unsigned ctlword) override;
  void disable(uint8_t motor_id, huint8 devIndex) override;
  void setTargetPosition(uint8_t motor_id, huint8 devIndex, int32_t position, unsigned ctlword) override;
  int update(uint8_t motor_id, huint8 devIndex) override;
  void stop(uint8_t motor_id, huint8 devIndex) override;
  double getCurrentPosition(uint8_t motor_id, huint8 devIndex) override;
  bool isTargetReached(uint8_t motor_id, huint8 devIndex) override;
    // PP特有方法,CSP置空
  void setProfileParameters(uint8_t motor_id, huint8 devIndex, huint32 vel, huint32 acc, huint32 dec) override;
  void setQuickStopDeceleration(uint8_t motor_id, huint8 devIndex, huint32 quick_stop_dec) override;

  bool isMoving(uint8_t motor_id);
  void setMoving(uint8_t motor_id, bool moving);

  // CSP特有方法
  void updateMotorState(uint8_t motor_id, int32_t position, int32_t velocity, int16_t torque, uint16_t status);
  void setInterpolationTime(uint8_t motor_id, huint8 devIndex, huint16 interpolation_time);
  void setPositionOffset(uint8_t motor_id, huint8 devIndex, int32_t offset);

  // 新增方法：获取脉冲位置
  int32_t getCurrentPositionPulses(uint8_t motor_id);
  int32_t getTargetPositionPulses(uint8_t motor_id);

};

// PP控制器（轮廓位置模式）
class PPController : public MotorController
{
private:
public:
  struct MotorState
  {
    int32_t target_position = 0;
    bool is_moving = false;
    rclcpp::Time move_start_time;
  };

  std::map<uint8_t, MotorState> motor_states_;

  int initialize(std::vector<unsigned> id_list, huint8 devIndex) override;
  void enable(uint8_t motor_id, huint8 devIndex, unsigned ctlword) override;
  void disable(uint8_t motor_id, huint8 devIndex) override;
  void setTargetPosition(uint8_t motor_id, huint8 devIndex, int32_t position, unsigned ctlword) override;
  int update(uint8_t motor_id, huint8 devIndex) override;
  void stop(uint8_t motor_id, huint8 devIndex) override;
  double getCurrentPosition(uint8_t motor_id, huint8 devIndex) override;
  bool isTargetReached(uint8_t motor_id, huint8 devIndex) override;

  // PP特有方法
  void setProfileParameters(uint8_t motor_id, huint8 devIndex, huint32 vel, huint32 acc, huint32 dec);
  void setQuickStopDeceleration(uint8_t motor_id, huint8 devIndex, huint32 quick_stop_dec);
};

class NodeDriverWaist : public rclcpp::Node
{
public:
  EYOU_INTERFACE_PUBLIC
  explicit NodeDriverWaist(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  EYOU_INTERFACE_PUBLIC
  explicit NodeDriverWaist(const std::string& name_space, const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

  ~NodeDriverWaist();

private:
  void load_parameters();

  rclcpp::Subscription<flexion_msgs::msg::LowCmd>::SharedPtr _subscription_pos;
  rclcpp::Subscription<flexion_msgs::msg::StringCmd>::SharedPtr _subscription_strcmd;

  void _subscriber_callback_pos(const flexion_msgs::msg::LowCmd::SharedPtr msg);
  void _subscriber_callback_strcmd(const flexion_msgs::msg::StringCmd::SharedPtr msg);

  int initialize_all_motors();
  int unintialize_all_motors();
  bool enable_single_motor(uint8_t motor_id);
  bool disable_single_motor(uint8_t motor_id);

  void printHexArray(bool isSend, const unsigned char* data, size_t length);
  static void sendCallback(huint8 devIndex, const harmonic_CanMsg* msg);
  static void receiveCallback(huint8 devIndex, const harmonic_CanMsg* msg);
  void checkSystemStatus();

  rclcpp::QoS _qos = rclcpp::QoS(10).reliable();
  enum class Mode
  {
    cmd,
    stay,
    stop
  } mode = Mode::stay;

  std::vector<unsigned> motor_ids_;
  unsigned ctlword;
  huint8 devIndex;
  huint32 vel;
  huint32 acc;
  huint32 dec;

  // 配置参数
  std::string can_port_;
  MotorMode motor_mode_ = MotorMode::PP;  // 默认PP模式
  double velocity_;
  double acceleration_;
  double deceleration_;
  bool is_relative_;
  bool is_immediately_;
  bool is_update_;
  int control_frequency_ = 100;        // CSP模式控制频率
  bool enable_csp_adjustment_ = false;  // 是否启用CSP调整

  std::mutex CoutMutex;

  // 机械参数
  const double L0 = 370.0;   //Y1到地面的高度 (mm)
  const double L1 = 200.0;  // Y1-Y2杆长 (mm)
  const double L2 = 325.0;  // Y2-Y3杆长 (mm)
  const double L3 = 932.0 - 654.0;  // Y3末端长度 (mm). 深度相机的位置

  // 运动参数
  const double MAX_VELOCITY = 5.0;    // 最大角速度 (deg/s)
  const double ACCELERATION = 2.0;    // 加速度 (deg/s²)
  const double CONTROL_FREQ = 100.0;  // 控制频率 (Hz)
  const double INTERP_STEP = 0.01;    // 插补步长 (s)


  // 控制器
  std::unique_ptr<MotorController> controller_;

  // CSP模式下的状态更新线程
  std::thread state_update_thread_;  
  bool state_update_running_ = false;  

  std::thread sync_frame_thread_;    // 同步帧发送线程
  bool sync_frame_running_ = false;  // 同步帧线程运行标志
  int sync_frame_interval_ = ITPV;      // 同步帧间隔（ms），与插值时间匹配
  // 当前状态
  double y1_angle_ = 7.5;   // Y1角度 (度). 数学角度非电机角度
  double y2_angle_ = 120.0;  // Y2角度 (度)  数学角度非电机角度
  double y3_angle_ = -37.5;  // Y3角度 (度)  数学角度非电机角度
  geometry_msgs::msg::Point cup_position_;

  // 定时器
  rclcpp::TimerBase::SharedPtr control_timer_;

  // 轨迹相关
  struct TrajectoryPoint
  {
    double time;
    double y1_angle;
    double y2_angle;
    double y3_angle;
  };
  std::vector<TrajectoryPoint> trajectory_;
  size_t current_traj_index_ = 0;
  bool is_moving_ = false;

  // CSP模式相关
  bool is_csp_mode_enabled_ = false;
  void updateMotorStates();
  void processCSPFeedback(const harmonic_CanMsg* msg);

  // 方法
  double smoothStep(double t);
  void calculateInverseKinematics(double target_z, double& y1_angle, double& y2_angle, double& y3_angle);
  void planLinearTrajectory(double start_z, double end_z, double duration);
  void interpolateTrajectory(const TrajectoryPoint& start, const TrajectoryPoint& end);
  void controlLoop();
  void resetMotionState();
  void updateCurrentAngles(double y1, double y2, double y3);

  bool sendMotorCommand(int motor_id, double angle);
  void moveCupUpDown(double distance_mm, double duration);
  void adjustForVerticalCup();
  double calculateCupHeight(double theta1, double theta2, double theta3);

  /**
   * @brief 从当前角度平滑运动到目标角度，保持水杯垂直
   * @param target_y1 目标θ₁角度（度）
   * @param target_y2 目标θ₂角度（度）
   * @param target_y3 目标θ₃角度（度）
   * @param duration 运动时间（秒）
   */
  void moveToAngles(double target_y1, double target_y2, double target_y3, double duration, bool should_upstrait);

  /**
   * @brief 从当前角度平滑运动到目标角度（完整过程）
   * @param target_y1 目标θ₁角度（度）
   * @param target_y2 目标θ₂角度（度）
   * @param target_y3 目标θ₃角度（度）
   * @param duration 运动时间（秒）
   */
  void moveAnglesSmoothly(double target_y1, double target_y2, double target_y3, double duration, bool should_upstrait);

  /**
   * @brief 执行当前轨迹点的电机命令
   */
  void executeCurrentTrajectoryPoint();

  /**
   * @brief 切换控制模式
   */
  void switchMotorMode(MotorMode mode);

  /**
   * @brief 根据反馈调整CSP指令（类似MIT协议）
   */
  void adjustCSPCommand(uint8_t motor_id, int32_t current_pos, int32_t target_pos);

  /**
   * @brief 调整所有电机的CSP指令
   */
  void adjustCSPCommands();
};

}  // namespace flexion_interface