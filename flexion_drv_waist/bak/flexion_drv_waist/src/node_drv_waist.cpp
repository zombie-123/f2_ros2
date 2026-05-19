#include <yaml-cpp/yaml.h>
#include <fstream>
#include <cmath>
#include <vector>
#include <utility>
#include <string>
#include <algorithm>
#include <map>
#include <std_msgs/msg/float64.hpp>
#include "waist_interface/node_drv_waist.hpp"

using std::pair;
using std::string;
using std::vector;

namespace flexion_interface
{
// 话题名称常量
const std::string WAIST_TOPIC_LOWCMD = "lowcmd";  // 低层命令话题
const std::string WAIST_TOPIC_STRCMD = "strcmd";  // 字符串命令话题

// 预定义姿态常量（单位：度）
const double FOLD_ANGLE1 = 198.0;   // 折叠角度1：90-(-108) = 198度
const double FOLD_ANGLE2 = -108.0;  // 折叠角度2
const double FOLD_ANGLE3 = 0;       // 折叠角度3
const double FOLD_ANGLE4 = -112.0;  // 折叠角度4

const double UPSTRAIT_THETA1 = 90.0;  // 直立角度1
const double UPSTRAIT_THETA2 = 0.0;   // 直立角度2
const double UPSTRAIT_THETA3 = 0.0;   // 直立角度3

const double HOME_THETA1 = 7.5;    // 初始位置角度1
const double HOME_THETA2 = 120.0;  // 初始位置角度2
const double HOME_THETA3 = -37.5;  // 初始位置角度3

// ============================
// 工作空间限制检查
// ============================
const double MIN_HEIGHT = 932.0;   // 最小高度限制（根据机械结构确定）
const double MAX_HEIGHT = 1300.0;  // 最大高度限制（根据机械结构确定）
// ============================================================================
// CSPController类实现 - 周期性同步位置模式控制器
// ============================================================================

/**
 * @brief 初始化CSP模式控制器
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @return 成功返回0，失败返回-1
 *
 * CSP(Cyclic Synchronous Position)模式特点：
 * - 周期性同步位置控制
 * - 需要持续的同步帧(0x80)来触发位置更新
 * - 插补周期固定（默认4ms）
 * - 适用于需要高精度同步的多轴控制
 */
int CSPController::initialize(std::vector<unsigned> id_list, huint8 devIndex)
{
  RCLCPP_INFO(rclcpp::get_logger("CSPController"), "初始化CSP模式 (电机ID: 0x%02X)", id_list[0]);

  // 配置同步模式
  isSync = false;               // 启用同步模式，发送同步帧(0x80)
  type = isSync ? 0x01 : 0xFF;  // 同步传输类型：0x01=同步传输，0xFF=异步传输
  int REPORT_MS = 100;

  for (auto it = id_list.begin(); it != id_list.end(); ++it)
  {
    unsigned id = *it;
    if (HARMONIC_SUCCESS != harmonic_setTPDOCobId(devIndex, id, 0, (0x80 << 24) + 0x180 + id))
    {
      std::cout << "[error]" << "set cobid failed:  id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setTPDOTransmitType(devIndex, id, 0, 0xFF))
    {
      std::cout << "[error]" << "setTPDOTransmitType failed:  id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setTPDOEventTimer(devIndex, id, 0, REPORT_MS))
    {
      std::cout << "[error]" << "setTPDOEventTimer failed:  id:" << id << std::endl;

      return -1;
    }
  }
  for (auto it = id_list.begin(); it != id_list.end(); ++it)
  {
    unsigned id = *it;
    harmonic_setLocalRPDOCobId(id - 1, (0x80 << 24) + 0x180 + id);
    harmonic_setLocalRPDOMaxMappedCount(id - 1, 0);
    harmonic_setLocalRPDOTransmitType(id - 1, 0xFF);
    harmonic_setLocalRPDOInhibitTime(id - 1, 0);
    harmonic_setLocalRPDOEventTimer(id - 1, REPORT_MS);
    harmonic_setLocalRPDOSYNCStartValue(id - 1, 0);

    harmonic_setLocalRPDOMapped(id - 1, 0, (0x5000 << 16) + ((0x1 + id - 1) << 8) + 0x20);
    harmonic_setLocalRPDOMapped(id - 1, 1, (0x5002 << 16) + ((0x1 + id - 1) << 8) + 0x10);
    harmonic_setLocalRPDOMaxMappedCount(id - 1, 2);
    harmonic_setLocalRPDOCobId(id - 1, 0x180 + id);
  }

  for (auto it = id_list.begin(); it != id_list.end(); ++it)
  {
    unsigned id = *it;
    if (HARMONIC_SUCCESS != harmonic_setTPDOMapped(devIndex, id, 0, 0, (0x6064 << 16) + 0x20))
    {
      std::cout << "[error]" << "setTPDOMapped failed:  id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setTPDOMapped(devIndex, id, 0, 1, (0x6077 << 16) + 0x10))
    {
      std::cout << "[error]" << "setTPDOMapped failed:  id:" << id << std::endl;

      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setTPDOMaxMappedCount(devIndex, id, 0, 2))
    {
      std::cout << "[error]" << "setTPDOMaxMappedCount failed:  id:" << id << std::endl;

      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setTPDOCobId(devIndex, id, 0, 0x180 + id))
    {
      std::cout << "[error]" << "setTPDOCobId failed:  id:" << id << std::endl;
      return -1;
    }
  }
  // 重点：在设置完所有PDO后，先重置节点
  harmonic_setNodeState(devIndex, 0, harmonic_NMTState_Reset_Node);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
  harmonic_setNodeState(devIndex, 0, harmonic_NMTState_Start_Node);
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  for (auto it = id_list.begin(); it != id_list.end(); ++it)
  {
    unsigned id = *it;
    if (HARMONIC_SUCCESS != harmonic_setOperateMode(devIndex, id, harmonic_OperateMode_CyclicSyncPosition))
    {
      std::cout << "[error]" << "failed to set operator mode! id:" << id << std::endl;
      return -1;
    }

    // 设置插值时间（默认为4ms）
    setInterpolationTime(id, devIndex, ITPV);

    if (HARMONIC_SUCCESS != harmonic_setSyncCounter(devIndex, id, 0))
    {
      std::cout << "[error]" << "failed to set sync counter! id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(devIndex, id, 0, (0x80 << 24) + 0x200 + id))
    {
      std::cout << "[error]" << "failed to set rpdo cobid! id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(devIndex, id, 0, 0))
    {
      std::cout << "[error]" << "failed to set max mapped count! id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setRPDOTransmitType(devIndex, id, 0, type))
    {
      std::cout << "[error]" << "failed to set transmit type! id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setRPDOMapped(devIndex, id, 0, 0, (0x607A << 16) + 0x20))
    {
      std::cout << "[error]" << "failed to set rpdo mapped! id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setRPDOMaxMappedCount(devIndex, id, 0, 1))
    {
      std::cout << "[error]" << "failed to set rpdo max mapped! id:" << id << std::endl;
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setRPDOCobId(devIndex, id, 0, 0x200 + id))
    {
      std::cout << "[error]" << "failed to set rpdo cobid! id:" << id << std::endl;
      return -1;
    }
  }

  for (auto it = id_list.begin(); it != id_list.end(); ++it)
  {
    // 更新电机状态
    unsigned motor_id = *it;
    std::lock_guard<std::mutex> lock(state_mutex_);
    motor_states_[motor_id].is_initialized = true;
    motor_states_[motor_id].last_update_time = rclcpp::Clock().now();
  }

  return 0;
}

/**
 * @brief 使能CSP模式
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 *
 * CSP模式使能序列：
 * 1. 0x06 - 关闭电源
 * 2. 0x07 - 开启电源
 * 3. 0x0F - 操作使能
 */
void CSPController::enable(uint8_t motor_id, huint8 devIndex, unsigned ctlword)
{
  RCLCPP_INFO(rclcpp::get_logger("CSPController"), "使能电机 (ID: 0x%02X)", motor_id);

  // 正确的使能顺序（参考测试程序）

  // 步骤1: 先设置控制字为0x06（关闭电源）
  if (HARMONIC_SUCCESS != harmonic_setControlword(devIndex, motor_id, 0x06))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "设置控制字0x06失败");
    return;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  // 步骤2: 设置控制字为0x07（开启电源）
  if (HARMONIC_SUCCESS != harmonic_setControlword(devIndex, motor_id, 0x07))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "设置控制字0x07失败");
    return;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  // 步骤3: 设置控制字为0x0F（操作使能）
  if (HARMONIC_SUCCESS != harmonic_setControlword(devIndex, motor_id, 0x0F))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "设置控制字0x0F失败");
    return;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  // 步骤4: **最后**才重置节点（测试程序的顺序）
  if (HARMONIC_SUCCESS != harmonic_setNodeState(devIndex, 0, harmonic_NMTState_Reset_Node))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "重置节点失败");
    return;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  if (HARMONIC_SUCCESS != harmonic_setNodeState(devIndex, 0, harmonic_NMTState_Start_Node))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "启动节点失败");
    return;
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));

  RCLCPP_INFO(rclcpp::get_logger("CSPController"), "CSP模式使能完成 (电机ID: 0x%02X)", motor_id);
}

/**
 * @brief 禁用CSP模式
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 */
void CSPController::disable(uint8_t motor_id, huint8 devIndex)
{
  harmonic_setControlword(devIndex, motor_id, 0x06);  // 关闭电源
  RCLCPP_INFO(rclcpp::get_logger("CSPController"), "CSP模式禁用 (电机ID: 0x%02X)", motor_id);
}

/**
 * @brief 设置CSP目标位置
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @param position 目标位置（脉冲数）
 * @param vel 速度参数（未使用，为接口兼容保留）
 * @param acc 加速度参数（未使用，为接口兼容保留）
 * @param dec 减速度参数（未使用，为接口兼容保留）
 * @param ctlword 控制字（未使用，为接口兼容保留）
 *
 * CSP模式下，位置通过CAN数据帧直接发送到目标地址0x200+motor_id
 * 如果启用同步模式(isSync=true)，还需要发送同步帧(0x80)来触发所有电机同时更新
 */
void CSPController::setTargetPosition(uint8_t motor_id, huint8 devIndex, int32_t position, unsigned ctlword)
{
  // 方法1：直接使用harmonic_setTargetPos
  // harmonic_setTargetPos(devIndex, motor_id, position);

  // 方法2：或者使用CAN数据发送
  huint8 data[4];
  data[0] = position & 0xFF;
  data[1] = (position >> 8) & 0xFF;
  data[2] = (position >> 16) & 0xFF;
  data[3] = (position >> 24) & 0xFF;
  harmonic_writeCanData(devIndex, 0x200 + motor_id, data, 4);

  RCLCPP_DEBUG(rclcpp::get_logger("CSPController"), "CSP设置目标位置: %d (电机ID: 0x%02X)", position, motor_id);

  std::lock_guard<std::mutex> lock(state_mutex_);
  // 更新状态
  motor_states_[motor_id].target_position = position;
  motor_states_[motor_id].is_moving = true;
  motor_states_[motor_id].last_update_time = rclcpp::Clock().now();
  motor_states_[motor_id].move_start_time = rclcpp::Clock().now();
}

/**
 * @brief 更新电机状态
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @return 成功返回0，失败返回-1
 *
 * 读取电机的实时状态信息：
 * - 状态字(Status Word)：表示电机运行状态
 * - 实际位置(Actual Position)
 * - 实际速度(Actual Velocity)
 * - 实际扭矩(Actual Torque)
 */
int CSPController::update(uint8_t motor_id, huint8 devIndex)
{
  // 读取状态字（16位）
  huint16 status = 0;
  if (HARMONIC_SUCCESS != harmonic_getStatusWord(devIndex, motor_id, &status, 50))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "获取状态字失败 (电机ID: 0x%02X)", motor_id);
    return -1;
  }

  // 读取实际位置（32位）
  hint32 position = 0;
  if (HARMONIC_SUCCESS != harmonic_getActualPos(devIndex, motor_id, &position, 50))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "获取实际位置失败 (电机ID: 0x%02X)", motor_id);
    return -1;
  }

  // 读取实际速度（32位）
  hint32 velocity = 0;
  if (HARMONIC_SUCCESS != harmonic_getActualVelocity(devIndex, motor_id, &velocity, 50))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "获取实际速度失败 (电机ID: 0x%02X)", motor_id);
    return -1;
  }

  // 读取实际扭矩（16位）
  hint16 torque = 0;
  if (HARMONIC_SUCCESS != harmonic_getActualTorque(devIndex, motor_id, &torque, 50))
  {
    RCLCPP_ERROR(rclcpp::get_logger("CSPController"), "获取实际扭矩失败 (电机ID: 0x%02X)", motor_id);
    return -1;
  }

  // 更新电机状态机
  updateMotorState(motor_id, position, velocity, torque, status);

  RCLCPP_DEBUG(rclcpp::get_logger("CSPController"), "电机%d状态已更新: 位置=%d, 速度=%d, 扭矩=%d, 状态=0x%04X",
               motor_id, position, velocity, torque, status);

  return 0;
}

/**
 * @brief 停止电机运动
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 */
void CSPController::stop(uint8_t motor_id, huint8 devIndex)
{
  // 调用底层停止函数
  harmonic_stopControl(devIndex, motor_id);

  // 更新状态：将目标位置设为当前位置，标记为非运动状态
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (motor_states_.find(motor_id) != motor_states_.end())
  {
    motor_states_[motor_id].target_position = motor_states_[motor_id].actual_position;
    motor_states_[motor_id].is_moving = false;
  }

  RCLCPP_INFO(rclcpp::get_logger("CSPController"), "CSP停止 (电机ID: 0x%02X)", motor_id);
}

/**
 * @brief 更新电机状态机
 * @param motor_id 电机ID
 * @param position 实际位置
 * @param velocity 实际速度
 * @param torque 实际扭矩
 * @param status 状态字
 */
void CSPController::updateMotorState(uint8_t motor_id, int32_t position, int32_t velocity, int16_t torque,
                                     uint16_t status)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  if (motor_states_.find(motor_id) != motor_states_.end())
  {
    motor_states_[motor_id].actual_position = position;
    motor_states_[motor_id].actual_velocity = velocity;
    motor_states_[motor_id].actual_torque = torque;
    motor_states_[motor_id].status_word = status;
    motor_states_[motor_id].last_update_time = rclcpp::Clock().now();

    RCLCPP_DEBUG(rclcpp::get_logger("CSPController"), "电机%d状态更新: 位置=%d, 速度=%d, 扭矩=%d, 状态=0x%04X",
                 motor_id, position, velocity, torque, status);
  }
}

/**
 * @brief 获取电机当前位置（角度）
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @return 当前位置角度（度）
 */
double CSPController::getCurrentPosition(uint8_t motor_id, huint8 devIndex)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  if (motor_states_.find(motor_id) != motor_states_.end())
  {
    // 脉冲数转换为角度：除以每度脉冲数
    return static_cast<double>(motor_states_[motor_id].actual_position) / PULSE_PER_DEGREE;
  }
  return 0.0;
}

/**
 * @brief 检查是否到达目标位置
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @return 到达目标返回true，否则返回false
 *
 * 判断条件：
 * 1. 状态字第10位（0x0400）：目标到达标志
 * 2. 位置误差：实际位置与目标位置之差小于100脉冲
 */
bool CSPController::isTargetReached(uint8_t motor_id, huint8 devIndex)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  if (motor_states_.find(motor_id) != motor_states_.end())
  {
    const auto& state = motor_states_[motor_id];

    // 检查状态字的目标到达位（bit 10 = 0x0400）
    bool target_reached = (state.status_word & 0x0400) != 0;

    // 同时检查位置误差
    int32_t position_error = state.target_position - state.actual_position;
    bool position_ok = abs(position_error) < 100;  // 100个脉冲的容差

    return target_reached && position_ok;
  }
  return false;
}

/**
 * @brief 设置插值时间周期
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @param interpolation_time 插值时间（ms）
 *
 * 插值时间决定了CSP模式的位置更新周期
 * 典型值：1ms, 2ms, 4ms
 */
void CSPController::setInterpolationTime(uint8_t motor_id, huint8 devIndex, huint16 interpolation_time)
{
  if (HARMONIC_SUCCESS != harmonic_setInterpolationTimePeriodValue(devIndex, motor_id, interpolation_time))
  {
    std::cout << "[test]setInterpolationTimePeriodValue failed !" << std::endl;
    return;
  }

  // RCLCPP_DEBUG(rclcpp::get_logger("CSPController"), "设置插值时间: %d ms (电机ID: 0x%02X)", interpolation_time,
  //              motor_id);
}

/**
 * @brief 设置位置偏移
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @param offset 位置偏移值
 */
void CSPController::setPositionOffset(uint8_t motor_id, huint8 devIndex, int32_t offset)
{
  harmonic_setPositionWindow(devIndex, motor_id, offset);
  RCLCPP_DEBUG(rclcpp::get_logger("CSPController"), "设置位置偏移: %d (电机ID: 0x%02X)", offset, motor_id);
}

/**
 * @brief 获取当前脉冲位置
 * @param motor_id 电机ID
 * @return 当前位置（脉冲数）
 */
int32_t CSPController::getCurrentPositionPulses(uint8_t motor_id)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  if (motor_states_.find(motor_id) != motor_states_.end())
  {
    return motor_states_[motor_id].actual_position;
  }
  return 0;
}

/**
 * @brief 获取目标脉冲位置
 * @param motor_id 电机ID
 * @return 目标位置（脉冲数）
 */
int32_t CSPController::getTargetPositionPulses(uint8_t motor_id)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  if (motor_states_.find(motor_id) != motor_states_.end())
  {
    return motor_states_[motor_id].target_position;
  }
  return 0;
}

/**
 * @brief 检查电机是否在运动中
 * @param motor_id 电机ID
 * @return 运动中返回true，否则返回false
 */
bool CSPController::isMoving(uint8_t motor_id)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  if (motor_states_.find(motor_id) != motor_states_.end())
  {
    return motor_states_[motor_id].is_moving;
  }
  return false;
}

/**
 * @brief 设置电机运动状态
 * @param motor_id 电机ID
 * @param moving 运动状态
 */
void CSPController::setMoving(uint8_t motor_id, bool moving)
{
  std::lock_guard<std::mutex> lock(state_mutex_);

  if (motor_states_.find(motor_id) != motor_states_.end())
  {
    motor_states_[motor_id].is_moving = moving;
    if (moving)
    {
      motor_states_[motor_id].move_start_time = rclcpp::Clock().now();
    }
  }
}

/**
 * @brief 设置运动轮廓参数
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @param vel 速度参数
 * @param acc 加速度参数
 * @param dec 减速度参数
 */
void CSPController::setProfileParameters(uint8_t motor_id, huint8 devIndex, huint32 vel, huint32 acc, huint32 dec)
{

}

/**
 * @brief 设置急停减速度
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @param quick_stop_dec 急停减速度
 */
void CSPController::setQuickStopDeceleration(uint8_t motor_id, huint8 devIndex, huint32 quick_stop_dec)
{

}

// ============================================================================
// PPController类实现 - 轮廓位置模式控制器
// ============================================================================

/**
 * @brief 初始化PP模式控制器
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @return 成功返回0，失败返回-1
 *
 * PP(Profile Position)模式特点：
 * - 单点位置控制，发送目标位置后自动规划轨迹
 * - 内置梯形速度规划
 * - 适用于简单的点到点运动
 */
int PPController::initialize(std::vector<unsigned> id_list, huint8 devIndex)
{
  for (auto it = id_list.begin(); it != id_list.end(); ++it)
  {
    unsigned id = *it;
    RCLCPP_INFO(rclcpp::get_logger("PPController"), "初始化PP模式 (电机ID: 0x%02X)", id);

    // 设置电机为轮廓位置模式
    if (HARMONIC_SUCCESS != harmonic_setOperateMode(devIndex, id, harmonic_OperateMode_ProfilePosition))
    {
      RCLCPP_ERROR(rclcpp::get_logger("PPController"), "设置PP模式失败 (电机ID: 0x%02X)", id);
      return -1;
    }
    if (HARMONIC_SUCCESS != harmonic_setSyncCounter(devIndex, id, 0))
    {
      std::cout << "[error]failed to harmonic_setSyncCounter";
      return -1;
    }

    // 初始化运动状态
    motor_states_[id].is_moving = false;
  }
  return 0;
}

/**
 * @brief 使能PP模式
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 */
void PPController::enable(uint8_t motor_id, huint8 devIndex, unsigned ctlword)
{
  harmonic_setControlword(devIndex, motor_id, 0x06);  // 关闭电源
  harmonic_setControlword(devIndex, motor_id, 0x07);  // 开启电源
                                                      // 设置控制字
  harmonic_setControlword(devIndex, motor_id, ctlword);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  RCLCPP_INFO(rclcpp::get_logger("PPController"), "PP模式使能 (电机ID: 0x%02X)", motor_id);
}

/**
 * @brief 禁用PP模式
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 */
void PPController::disable(uint8_t motor_id, huint8 devIndex)
{
  harmonic_setControlword(devIndex, motor_id, 0x06);  // 关闭电源
  RCLCPP_INFO(rclcpp::get_logger("PPController"), "PP模式禁用 (电机ID: 0x%02X)", motor_id);
}

/**
 * @brief 设置PP目标位置
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @param position 目标位置（脉冲数）
 * @param vel 速度参数（脉冲/秒）
 * @param acc 加速度参数（脉冲/秒²）
 * @param dec 减速度参数（脉冲/秒²）
 * @param ctlword 控制字
 *
 * PP模式下运动流程：
 * 1. 设置运动参数（速度、加速度、减速度）
 * 2. 设置目标位置
 * 3. 发送控制字启动运动（0x10位=1）
 */
void PPController::setTargetPosition(uint8_t motor_id, huint8 devIndex, int32_t position, unsigned ctlword)
{
  // 位置限幅保护
  if (position > P_MAX)
    position = P_MAX;
  else if (position < P_MIN)
    position = P_MIN;

  // 更新电机状态
  motor_states_[motor_id].target_position = position;
  motor_states_[motor_id].is_moving = true;
  motor_states_[motor_id].move_start_time = rclcpp::Clock().now();

  //PP 模式未设置约束
  // 设置目标位置
  harmonic_setTargetPos(devIndex, motor_id, position);

  // 启动运动：控制字第4位(0x10)设为1，触发新位置设定
  harmonic_setControlword(devIndex, motor_id, ctlword | 0x10);

  // if (HARMONIC_SUCCESS != harmonic_profilePositionControl(devIndex, id, pos, 1000000, 1000000, 1000000, true))
  // {
  //     std::cout << "[error]Failed to control! id:" << std::to_string(id) << std::endl;
  //     break;
  // }
  RCLCPP_INFO(rclcpp::get_logger("PPController"), "PP设置目标位置: %d (电机ID: 0x%02X)", position, motor_id);
}

/**
 * @brief 更新电机状态（PP模式不需要周期性更新）
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @return 总是返回0
 *
 * PP模式下，电机自动完成运动，不需要周期性更新状态
 */
int PPController::update(uint8_t motor_id, huint8 devIndex)
{
  // PP模式下不需要周期性更新
  return 0;
}

/**
 * @brief 停止电机运动
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 */
void PPController::stop(uint8_t motor_id, huint8 devIndex)
{
  harmonic_stopControl(devIndex, motor_id);
  motor_states_[motor_id].is_moving = false;
  RCLCPP_INFO(rclcpp::get_logger("PPController"), "PP停止 (电机ID: 0x%02X)", motor_id);
}

/**
 * @brief 获取电机当前位置（角度）
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @return 当前位置角度（度）
 *
 * PP模式下直接返回目标位置，因为实际位置由驱动器自动控制
 */
double PPController::getCurrentPosition(uint8_t motor_id, huint8 devIndex)
{
  // PP模式下读取目标位置作为当前位置
  return static_cast<double>(motor_states_[motor_id].target_position) / PULSE_PER_DEGREE;
}

/**
 * @brief 检查是否到达目标位置
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @return 到达目标返回true，否则返回false
 *
 * PP模式简化判断：通过运动时间判断
 * 实际应用中应该通过状态字判断
 */
bool PPController::isTargetReached(uint8_t motor_id, huint8 devIndex)
{
  if (motor_states_.find(motor_id) == motor_states_.end())
  {
    return true;
  }

  // 对于PP模式，通过时间判断运动是否完成
  // 实际应用中应该通过状态字检查，这里简化为时间判断
  auto current_time = rclcpp::Clock().now();
  auto elapsed = (current_time - motor_states_[motor_id].move_start_time).seconds();

  // 假设最大运动时间2秒
  if (elapsed > 2.0)
  {
    motor_states_[motor_id].is_moving = false;
    return true;
  }

  return !motor_states_[motor_id].is_moving;
}

/**
 * @brief 设置运动轮廓参数
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @param vel 速度参数
 * @param acc 加速度参数
 * @param dec 减速度参数
 */
void PPController::setProfileParameters(uint8_t motor_id, huint8 devIndex, huint32 vel, huint32 acc, huint32 dec)
{
  harmonic_setProfileVelocity(devIndex, motor_id, vel);
  harmonic_setProfileAcceleration(devIndex, motor_id, acc);
  harmonic_setProfileDeceleration(devIndex, motor_id, dec);
  RCLCPP_DEBUG(rclcpp::get_logger("PPController"), "设置运动参数: vel=%u, acc=%u, dec=%u (电机ID: 0x%02X)", vel, acc,
               dec, motor_id);
}

/**
 * @brief 设置急停减速度
 * @param motor_id 电机ID
 * @param devIndex 设备索引
 * @param quick_stop_dec 急停减速度
 */
void PPController::setQuickStopDeceleration(uint8_t motor_id, huint8 devIndex, huint32 quick_stop_dec)
{
  harmonic_setQuickStopDeceleration(devIndex, motor_id, quick_stop_dec);
  RCLCPP_DEBUG(rclcpp::get_logger("PPController"), "设置急停减速度: %u (电机ID: 0x%02X)", quick_stop_dec, motor_id);
}

// ============================================================================
// NodeDriverWaist类实现 - 腰部驱动主节点
// ============================================================================

/**
 * @brief 构造函数（默认命名空间）
 * @param options ROS 2节点选项
 */
NodeDriverWaist::NodeDriverWaist(const rclcpp::NodeOptions& options) : NodeDriverWaist("", options)
{
}

/**
 * @brief 构造函数（带命名空间）
 * @param name_space 命名空间
 * @param options ROS 2节点选项
 */
NodeDriverWaist::NodeDriverWaist(const std::string& name_space, const rclcpp::NodeOptions& options)
  : rclcpp::Node("node_drv_waist", name_space, options)
  ,  // 状态更新线程运行标志
  is_moving_(false)
  , state_update_running_(false)
  ,  // 运动状态标志
  current_traj_index_(0)
  ,  // 当前轨迹索引
  y1_angle_(HOME_THETA1)
  ,  // 初始化角度θ₁
  y2_angle_(HOME_THETA2)
  ,  // 初始化角度θ₂
  y3_angle_(HOME_THETA3)
  ,  // 初始化角度θ₃
  mode(Mode::stay)
  ,                            // 初始模式：保持
  is_csp_mode_enabled_(false)  // CSP模式启用标志
{
  // ============================
  // 初始化步骤
  // ============================

  // 步骤1: 加载参数
  load_parameters();

  // 步骤2: 根据模式创建控制器
  switch (motor_mode_)
  {
    case MotorMode::PP:
      controller_ = std::make_unique<PPController>();
      RCLCPP_INFO(this->get_logger(), "使用PP(轮廓位置)模式");
      break;
    case MotorMode::CSP:
      controller_ = std::make_unique<CSPController>();
      RCLCPP_INFO(this->get_logger(), "使用CSP(周期性同步位置)模式");
      is_csp_mode_enabled_ = true;
      break;
  }

  // 步骤3: 创建ROS订阅器
  // 订阅低层位置命令
  _subscription_pos = this->create_subscription<flexion_msgs::msg::LowCmd>(
      WAIST_TOPIC_LOWCMD, _qos, std::bind(&NodeDriverWaist::_subscriber_callback_pos, this, std::placeholders::_1));

  // 订阅字符串命令
  _subscription_strcmd = this->create_subscription<flexion_msgs::msg::StringCmd>(
      WAIST_TOPIC_STRCMD, _qos, std::bind(&NodeDriverWaist::_subscriber_callback_strcmd, this, std::placeholders::_1));

  // 步骤4: 设置运动参数
  // 将角度/秒转换为脉冲/秒
  vel = static_cast<huint32>(velocity_ * PULSE_PER_DEGREE);
  acc = static_cast<huint32>(acceleration_ * PULSE_PER_DEGREE);
  dec = static_cast<huint32>(deceleration_ * PULSE_PER_DEGREE);

  // 步骤5: 设置控制字
  ctlword = 0x0F;    // 基础控制字：启用操作
  if (is_relative_)  // 相对运动模式
    ctlword |= 0x40;
  if (is_immediately_)  // 立即开始模式
    ctlword |= 0x20;

  // // 步骤6: 初始化所有电机
  if (initialize_all_motors() != 0)
  {
    RCLCPP_ERROR(this->get_logger(), "电机初始化失败，节点无法正常运行");
    return;
  }

  // 步骤7: CSP模式特殊处理 - 创建状态更新线程
  if (motor_mode_ == MotorMode::CSP)
  {
    state_update_thread_ = std::thread([this]() {
      RCLCPP_INFO(this->get_logger(), "CSP状态更新线程已启动");
      while (state_update_running_)
      {
        updateMotorStates();  // 更新所有电机状态

        // 使用固定频率更新：1000ms / control_frequency_
        std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(1000.0 / control_frequency_)));
      }
      RCLCPP_INFO(this->get_logger(), "CSP状态更新线程已停止");
    });

    // 启动同步帧发送线程
    sync_frame_running_ = true;
    sync_frame_thread_ = std::thread([this]() {
      RCLCPP_INFO(this->get_logger(), "CSP同步帧发送线程启动，间隔: %dms", sync_frame_interval_);
      while (sync_frame_running_)
      {
        if (is_csp_mode_enabled_)
        {
          // 发送同步帧（空数据）
          static const huint8 sync_data[1] = { 0 };
          harmonic_writeCanData(devIndex, 0x80, sync_data, 1);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(sync_frame_interval_));
      }
      RCLCPP_INFO(this->get_logger(), "CSP同步帧发送线程停止");
    });

    RCLCPP_INFO(this->get_logger(), "CSP状态更新线程已创建，频率: %d Hz", control_frequency_);
  }

  // 步骤8: 创建主控制定时器
  // 控制频率：CONTROL_FREQ Hz
  control_timer_ = this->create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / CONTROL_FREQ)),
                                           std::bind(&NodeDriverWaist::controlLoop, this));

  // 步骤9: 调整初始角度确保水杯垂直
  adjustForVerticalCup();

  // 步骤10: 计算初始水杯位置
  cup_position_.x = -132.19;                                              // 固定X坐标
  cup_position_.y = 0.0;                                                  // 固定Y坐标
  cup_position_.z = calculateCupHeight(y1_angle_, y2_angle_, y3_angle_);  // 计算Z坐标

  // ============================
  // 初始化完成信息输出
  // ============================
  RCLCPP_INFO(this->get_logger(), "=== 腰部接口节点初始化完成 ===");
  RCLCPP_INFO(this->get_logger(), "控制模式: %s", (motor_mode_ == MotorMode::PP) ? "PP" : "CSP");
  RCLCPP_INFO(this->get_logger(), "CAN端口: %s", can_port_.c_str());
  RCLCPP_INFO(this->get_logger(), "电机数量: %zu", motor_ids_.size());
  RCLCPP_INFO(this->get_logger(), "速度: %.2f 度/秒 (脉冲/秒: %u)", velocity_, vel);
  RCLCPP_INFO(this->get_logger(), "加速度: %.2f 度/秒² (脉冲/秒²: %u)", acceleration_, acc);
  RCLCPP_INFO(this->get_logger(), "减速度: %.2f 度/秒² (脉冲/秒²: %u)", deceleration_, dec);
  RCLCPP_INFO(this->get_logger(), "初始数学角度: θ₁=%.1f°, θ₂=%.1f°, θ₃=%.1f°", y1_angle_, y2_angle_, y3_angle_);
  RCLCPP_INFO(this->get_logger(), "初始电机角度: Y1=%.1f°, Y2=%.1f°, Y3=%.1f°", 90.0 - y1_angle_, -y2_angle_,
              y3_angle_);
  RCLCPP_INFO(this->get_logger(), "水杯初始高度: %.2fmm", cup_position_.z);
  RCLCPP_INFO(this->get_logger(), "控制频率: %.1f Hz", CONTROL_FREQ);
  if (motor_mode_ == MotorMode::CSP)
  {
    RCLCPP_INFO(this->get_logger(), "CSP更新频率: %d Hz", control_frequency_);
    RCLCPP_INFO(this->get_logger(), "CSP调整功能: %s", enable_csp_adjustment_ ? "启用" : "禁用");
  }
}

/**
 * @brief 析构函数
 */
NodeDriverWaist::~NodeDriverWaist()
{
  // 停止状态更新线程
  if (state_update_running_)
  {
    state_update_running_ = false;
    if (state_update_thread_.joinable())
    {
      state_update_thread_.join();
      RCLCPP_INFO(this->get_logger(), "CSP状态更新线程已停止");
    }
  }
  // 停止同步帧线程
  if (sync_frame_running_)
  {
    sync_frame_running_ = false;
    if (sync_frame_thread_.joinable())
    {
      sync_frame_thread_.join();
    }
  }

  // 禁用所有电机
  unintialize_all_motors();
}

/**
 * @brief 加载参数
 *
 * 参数来源优先级：
 * 1. 外部配置文件（如果指定）
 * 2. ROS参数服务器
 * 3. 默认值
 */
void NodeDriverWaist::load_parameters()
{
  // ============================
  // 声明参数（设置默认值）
  // ============================
  this->declare_parameter<std::string>("can_port", "can1");      // CAN端口名称
  this->declare_parameter<std::string>("motor_mode", "PP");      // 电机模式：PP或CSP
  this->declare_parameter<double>("velocity", 10.0);             // 速度（度/秒）
  this->declare_parameter<double>("acceleration", 50.0);         // 加速度（度/秒²）
  this->declare_parameter<double>("deceleration", 50.0);         // 减速度（度/秒²）
  this->declare_parameter<bool>("is_relative", false);           // 是否相对运动
  this->declare_parameter<bool>("is_immediately", true);         // 是否立即执行
  this->declare_parameter<bool>("is_update", false);             // 是否更新模式
  this->declare_parameter<std::string>("config_file", "");       // 外部配置文件路径
  this->declare_parameter<int>("control_frequency", 100);        // CSP控制频率（Hz）
  this->declare_parameter<bool>("enable_csp_adjustment", true);  // 是否启用CSP调整

  // ============================
  // 从ROS参数服务器获取参数
  // ============================
  can_port_ = this->get_parameter("can_port").as_string();
  std::string mode_str = this->get_parameter("motor_mode").as_string();
  velocity_ = this->get_parameter("velocity").as_double();
  acceleration_ = this->get_parameter("acceleration").as_double();
  deceleration_ = this->get_parameter("deceleration").as_double();
  is_relative_ = this->get_parameter("is_relative").as_bool();
  is_immediately_ = this->get_parameter("is_immediately").as_bool();
  is_update_ = this->get_parameter("is_update").as_bool();
  control_frequency_ = this->get_parameter("control_frequency").as_int();
  enable_csp_adjustment_ = this->get_parameter("enable_csp_adjustment").as_bool();
  std::string config_file = this->get_parameter("config_file").as_string();

  // 解析控制模式字符串
  if (mode_str == "CSP" || mode_str == "csp")
  {
    motor_mode_ = MotorMode::CSP;
  }
  else
  {
    motor_mode_ = MotorMode::PP;  // 默认PP模式
  }

  // ============================
  // 从外部配置文件加载参数（如果指定）
  // ============================
  if (!config_file.empty())
  {
    try
    {
      YAML::Node config = YAML::LoadFile(config_file);

      // 从YAML文件读取参数，覆盖ROS参数
      if (config["can_port"])
        can_port_ = config["can_port"].as<std::string>();
      if (config["motor_mode"])
      {
        std::string config_mode = config["motor_mode"].as<std::string>();
        if (config_mode == "CSP" || config_mode == "csp")
        {
          motor_mode_ = MotorMode::CSP;
        }
        else
        {
          motor_mode_ = MotorMode::PP;
        }
      }
      if (config["velocity"])
        velocity_ = config["velocity"].as<double>();
      if (config["acceleration"])
        acceleration_ = config["acceleration"].as<double>();
      if (config["deceleration"])
        deceleration_ = config["deceleration"].as<double>();
      if (config["is_relative"])
        is_relative_ = config["is_relative"].as<bool>();
      if (config["is_immediately"])
        is_immediately_ = config["is_immediately"].as<bool>();
      if (config["is_update"])
        is_update_ = config["is_update"].as<bool>();
      if (config["motor_ids"])
        motor_ids_ = config["motor_ids"].as<std::vector<unsigned>>();
      if (config["control_frequency"])
        control_frequency_ = config["control_frequency"].as<int>();
      if (config["enable_csp_adjustment"])
        enable_csp_adjustment_ = config["enable_csp_adjustment"].as<bool>();

      RCLCPP_INFO(this->get_logger(), "从配置文件加载参数: %s", config_file.c_str());
    }
    catch (const YAML::Exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "加载配置文件失败: %s, 错误: %s", config_file.c_str(), e.what());
    }
  }

  // ============================
  // CAN端口名映射到设备索引
  // ============================
  if (can_port_ == "can0")
    devIndex = 0;
  else if (can_port_ == "can1")
    devIndex = 1;
  else if (can_port_ == "can2")
    devIndex = 2;
  else if (can_port_ == "can3")
    devIndex = 3;
  else if (can_port_ == "can4")
    devIndex = 4;
  else if (can_port_ == "can5")
    devIndex = 5;
  else if (can_port_ == "can6")
    devIndex = 6;
  else if (can_port_ == "can7")
    devIndex = 7;
  else
  {
    RCLCPP_WARN(this->get_logger(), "未知的CAN端口: %s, 使用默认值can2(索引2)", can_port_.c_str());
    devIndex = 2;
    can_port_ = "can2";
  }

  // 检查电机ID列表是否为空
  if (motor_ids_.empty())
  {
    RCLCPP_WARN(this->get_logger(), "电机ID列表为空，使用默认ID: 1,2,3");
    motor_ids_ = { 1, 2, 3 };  // 默认三个电机
  }
}

/**
 * @brief 调整角度使水杯保持垂直
 *
 * 水杯垂直条件：θ₁ + θ₂ + θ₃ = 90° 或 270°
 * 这里我们使用90°（垂直向上）作为目标
 */
void NodeDriverWaist::adjustForVerticalCup()
{
  double total_angle = y1_angle_ + y2_angle_ + y3_angle_;

  // 检查是否接近垂直（90°或270°）
  bool is_near_90 = fabs(total_angle - 90.0) < 1.0;  // 允许±1°误差
  bool is_near_270 = fabs(total_angle - 270.0) < 1.0;

  if (!is_near_90 && !is_near_270)
  {
    // 调整为垂直向上（90°）
    y3_angle_ = 90.0 - (y1_angle_ + y2_angle_);
    RCLCPP_INFO(this->get_logger(), "调整θ₃为%.1f°以保持水杯垂直", y3_angle_);
  }
}

/**
 * @brief 计算水杯高度
 * @param theta1 关节1角度（度）
 * @param theta2 关节2角度（度）
 * @param theta3 关节3角度（度）
 * @return 水杯高度（mm）
 *
 * 正向运动学计算：
 * 水杯高度 = L1*sinθ₁ + L2*sin(θ₁+θ₂) + L3*sin(θ₁+θ₂+θ₃)
 * 其中L1, L2, L3为机械臂连杆长度
 */
double NodeDriverWaist::calculateCupHeight(double theta1, double theta2, double theta3)
{
  // RCLCPP_DEBUG(this->get_logger(), "输入角度: θ₁=%.1f°, θ₂=%.1f°, θ₃=%.1f°", theta1, theta2, theta3);
  //  角度转换为弧度，同时将数学角度转换为电机角度
  double theta1_rad = theta1 * M_PI / 180.0;
  double theta2_rad = theta2 * M_PI / 180.0;
  double theta3_rad = theta3 * M_PI / 180.0;

  // 计算各连杆末端Y坐标
  double y2 = L1 * sin(theta1_rad);                                         // 连杆1末端Y坐标
  double y3 = y2 + L2 * sin(theta1_rad + theta2_rad);                       // 连杆2末端Y坐标
  double cup_y = L0 + y3 + L3 * sin(theta1_rad + theta2_rad + theta3_rad);  // 水杯Y坐标

  RCLCPP_INFO(this->get_logger(), "计算水杯高度: %.2f mm", cup_y);
  return cup_y;
}

/**
 * @brief 初始化并启用所有电机
 * @return 成功返回0，失败返回-1
 */
int NodeDriverWaist::initialize_all_motors()
{
  RCLCPP_INFO(this->get_logger(), "初始化CAN端口: %s (索引: %d)", can_port_.c_str(), devIndex);

  // 初始化CAN DLL
  if (HARMONIC_SUCCESS != harmonic_initDLL(harmonic_DeviceType_Canable, devIndex, harmonic_Baudrate_1000))
  {
    RCLCPP_ERROR(this->get_logger(), "CAN端口初始化失败!");
    return -1;
  }

  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  // 遍历所有电机ID进行初始化
  controller_->initialize(motor_ids_, devIndex);

  // 验证每个电机的模式
  for (auto motor_id : motor_ids_)
  {
    harmonic_OperateMode mode;  // 使用正确的枚举类型
    if (HARMONIC_SUCCESS != harmonic_getOperateMode(devIndex, motor_id, &mode, 50))
    {
      RCLCPP_ERROR(this->get_logger(), "获取电机%d模式失败", motor_id);
      return -1;
    }

    // 检查模式是否正确
    if (motor_mode_ == MotorMode::CSP && mode != harmonic_OperateMode_CyclicSyncPosition)
    {
      RCLCPP_ERROR(this->get_logger(), "电机%d模式错误: 期望CSP, 实际=%d", motor_id, mode);
      return -1;
    }
    else if (motor_mode_ == MotorMode::PP && mode != harmonic_OperateMode_ProfilePosition)
    {
      RCLCPP_ERROR(this->get_logger(), "电机%d模式错误: 期望PP, 实际=%d", motor_id, mode);
      return -1;
    }

    RCLCPP_INFO(this->get_logger(), "电机%d模式验证成功", motor_id);
  }

  // state_update_running_=true;
  RCLCPP_INFO(this->get_logger(), "所有电机初始化成功 (共%zu个)", motor_ids_.size());
  return 0;
}

/**
 * @brief 启用单个电机
 * @param motor_id 电机ID
 * @return 成功返回true
 */
bool NodeDriverWaist::enable_single_motor(uint8_t motor_id)
{
  controller_->enable(motor_id, devIndex, ctlword);
  return true;
}

/**
 * @brief 禁用所有电机
 * @return 总是返回0
 */
int NodeDriverWaist::unintialize_all_motors()
{
  RCLCPP_INFO(this->get_logger(), "禁用所有电机 (共%zu个)", motor_ids_.size());

  for (auto motor_id : motor_ids_)
  {
    controller_->disable(motor_id, devIndex);
    RCLCPP_INFO(this->get_logger(), "电机ID 0x%02X 已停止", motor_id);
  }

  // 释放CAN DLL资源
  harmonic_freeDLL(devIndex);
  return 0;
}

/**
 * @brief 禁用单个电机
 * @param motor_id 电机ID
 * @return 成功返回true
 */
bool NodeDriverWaist::disable_single_motor(uint8_t motor_id)
{
  controller_->disable(motor_id, devIndex);
  return true;
}

/**
 * @brief 更新所有电机的状态（在独立线程中运行）
 *
 * 仅CSP模式需要周期性状态更新
 * PP模式由驱动器自动完成状态管理
 */
void NodeDriverWaist::updateMotorStates()
{
  if (motor_mode_ != MotorMode::CSP)
  {
    return;
  }

  try
  {
    // 更新每个电机的状态
    for (auto motor_id : motor_ids_)
    {
      controller_->update(motor_id, devIndex);
    }

    auto csp_controller = dynamic_cast<CSPController*>(controller_.get());
    if (csp_controller)
    {
      // 更新角度（假设 motor_states_ 是公开的或通过 getter 访问）
      // 先检查是否有足够的状态数据
      if (csp_controller->motor_states_.size() >= 3)
      {
        // 使用 getter 方法获取实际位置，而不是直接访问成员
        y1_angle_ = 90.0 - (csp_controller->getCurrentPositionPulses(motor_ids_[0]) / PULSE_PER_DEGREE);
        y2_angle_ = (-1.0) * csp_controller->getCurrentPositionPulses(motor_ids_[1]) / PULSE_PER_DEGREE;
        y3_angle_ = csp_controller->getCurrentPositionPulses(motor_ids_[2]) / PULSE_PER_DEGREE;
      }
      else
      {
        RCLCPP_WARN(this->get_logger(), "电机状态数据不足");
      }
    }

    cup_position_.z = calculateCupHeight(y1_angle_, y2_angle_, y3_angle_);

    // 如果有轨迹运动在进行，且启用了CSP调整，调整CSP指令
    if (is_moving_ && enable_csp_adjustment_)
    {
      adjustCSPCommands();
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "更新电机状态异常: %s", e.what());
  }
}

/**
 * @brief 调整所有电机的CSP指令
 *
 * 根据当前位置和目标位置的误差，调整CSP指令
 * 类似MIT控制协议中的在线调整
 */
void NodeDriverWaist::adjustCSPCommands()
{
  if (motor_mode_ != MotorMode::CSP)
  {
    return;
  }

  auto csp_controller = dynamic_cast<CSPController*>(controller_.get());
  if (!csp_controller)
  {
    return;
  }

  try
  {
    // 调整每个电机的指令
    for (auto motor_id : motor_ids_)
    {
      int32_t current_pos = csp_controller->getCurrentPositionPulses(motor_id);
      int32_t target_pos = csp_controller->getTargetPositionPulses(motor_id);

      // 如果当前位置和目标位置差距较大，进行调整
      int32_t position_error = target_pos - current_pos;
      if (abs(position_error) > 50)
      {  // 超过50个脉冲的误差
        adjustCSPCommand(motor_id, current_pos, target_pos);
      }
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "调整CSP指令异常: %s", e.what());
  }
}

/**
 * @brief 位置命令回调函数
 * @param msg 低层命令消息
 *
 * 处理来自LowCmd话题的位置命令
 * 将角度命令转换为脉冲位置并发送给电机
 * TODO: 未设置位置限位
 */
void NodeDriverWaist::_subscriber_callback_pos(const flexion_msgs::msg::LowCmd::SharedPtr msg)
{
  // 检查状态和消息有效性
  if (mode == Mode::stop || msg->motor_cmd.empty() || msg->motor_cmd.size() < motor_ids_.size())
    return;

  if (motor_mode_ == MotorMode::PP)
  {

    auto pp_controller = dynamic_cast<PPController*>(controller_.get());

    for (auto motor_id : motor_ids_)
    {
       // 设置运动参数（梯形速度规划）
       pp_controller->setProfileParameters(motor_id, devIndex, vel, acc, dec);
       pp_controller->enable(motor_id, devIndex,ctlword);
    }

    for (size_t i = 0; i < motor_ids_.size(); i++)
    {
        uint8_t motor_id = motor_ids_[i];
        int32_t position = static_cast<int32_t>(msg->motor_cmd[i].p * PULSE_PER_DEGREE);
        pp_controller->setTargetPosition(motor_id, devIndex, position, ctlword);
    }
    
    std::this_thread::sleep_for(std::chrono::seconds(30));
    // 运动完成置为disable模式，省电。
    for (auto motor_id : motor_ids_)
    {
      pp_controller->disable(motor_id, devIndex);
    }
  }
  else if (motor_mode_ == MotorMode::CSP)
  {
      auto csp_controller = dynamic_cast<CSPController*>(controller_.get());
    // 遍历所有电机，设置目标位置
    for (size_t i = 0; i < motor_ids_.size(); i++)
    {
      uint8_t motor_id = motor_ids_[i];

      // 角度转换为脉冲：角度 × 每度脉冲数
      int32_t position = static_cast<int32_t>(msg->motor_cmd[i].p * PULSE_PER_DEGREE);
      // 使用控制器设置目标位置
      csp_controller->setTargetPosition(motor_id, devIndex, position, ctlword);

      // CSP模式下需要标记电机为运动状态
      csp_controller->setMoving(motor_id, true);

      RCLCPP_DEBUG(this->get_logger(), "电机ID 0x%02X 移动到位置 %d", motor_id, position);
    }
  }

  // 更新模式为命令模式
  mode = Mode::cmd;
}

/**
 * @brief 字符串命令回调函数
 * @param msg 字符串命令消息
 *
 * 处理来自StringCmd话题的文本命令
 * 支持多种操作：零点设置、停止、使能、运动到特定姿态等
 */
void NodeDriverWaist::_subscriber_callback_strcmd(const flexion_msgs::msg::StringCmd::SharedPtr msg)
{
  double value = msg->value;  // 命令参数值

  // 根据action类型执行不同操作
  if (msg->action == "zero")
  {
    // 设置零点：将当前位置设为零点
    for (auto motor_id : motor_ids_)
    {
      RCLCPP_INFO(this->get_logger(), "电机ID 0x%02X 将执行器的零点更改为当前值", motor_id);
    }
    mode = Mode::stay;  // 切换为保持模式
  }
  else if (msg->action == "stop")
  {
    // 停止所有电机
    for (auto motor_id : motor_ids_)
    {
      controller_->stop(motor_id, devIndex);
      RCLCPP_INFO(this->get_logger(), "电机ID 0x%02X 停止模式", motor_id);
    }
    mode = Mode::stop;  // 切换为停止模式
  }
  else if (msg->action == "start")
  {
    // 重启模式
    for (auto motor_id : motor_ids_)
    {
      RCLCPP_INFO(this->get_logger(), "电机ID 0x%02X 重启模式", motor_id);
    }
    mode = Mode::stay;  // 切换为保持模式
  }
  else if (msg->action == "enable")
  {
    // 使能单个电机
    for (auto motor_id : motor_ids_)
    {
      RCLCPP_INFO(this->get_logger(), "电机ID 0x%02X 使能", motor_id);
      enable_single_motor(motor_id);
    }
  }
  else if (msg->action == "disable")
  {
    // 禁用单个电机
    for (auto motor_id : motor_ids_)
    {
      RCLCPP_INFO(this->get_logger(), "电机ID 0x%02X 失能", motor_id);
      disable_single_motor(motor_id);
    }
  }
  else if (msg->action == "lift")
  {
    // 水杯升降运动
    if (value == 0.0)
    {
      RCLCPP_INFO(this->get_logger(), "停止当前运动");
      resetMotionState();
    }
    else
    {
      // 启动实时获取位置线程
      is_moving_ = true;
      // value: 升降距离（mm），duration: 运动时间（秒）
      for (auto motor_id : motor_ids_)
      {
        // 使能电机
        controller_->enable(motor_id, devIndex, ctlword);
      }

      moveCupUpDown(value, msg->duration);
      RCLCPP_INFO(this->get_logger(), "开始上升/下降 %.1fmm", value);
    }
  }
  else if (msg->action == "status")
  {
    // 系统状态检查
    checkSystemStatus();
  }
  else if (msg->action == "reset")
  {
    // 重置运动状态
    resetMotionState();
    RCLCPP_INFO(this->get_logger(), "运动状态已重置");
  }
  else if (msg->action == "fold")
  {
    // 折叠运动：先直立，然后折叠第三关节
    RCLCPP_INFO(this->get_logger(), "运动到折叠位置");

    // 先保持身体竖直运行到折叠位置
    moveAnglesSmoothly(FOLD_ANGLE1, FOLD_ANGLE2, UPSTRAIT_THETA3, 3.0, true);

    // 等待1秒
    std::this_thread::sleep_for(std::chrono::seconds(1));

    // 折叠第三关节
    sendMotorCommand(3, FOLD_ANGLE4);
  }
  else if (msg->action == "upstrait")
  {
    // 直立运动
    RCLCPP_INFO(this->get_logger(), "运动到直立位置");
    // 启动实时获取位置线程
    is_moving_ = true;
    // value: 升降距离（mm），duration: 运动时间（秒）
    for (auto motor_id : motor_ids_)
    {
      // 使能电机
      controller_->enable(motor_id, devIndex,ctlword);
    }
    moveAnglesSmoothly(UPSTRAIT_THETA1, UPSTRAIT_THETA2, UPSTRAIT_THETA3, 3.0, true);
  }
  else if (msg->action == "home")
  {
    // 回到初始位置
    RCLCPP_INFO(this->get_logger(), "回到初始位置");

    // 启动实时获取位置线程
    is_moving_ = true;
    // value: 升降距离（mm），duration: 运动时间（秒）
    for (auto motor_id : motor_ids_)
    {
      // 使能电机
      controller_->enable(motor_id, devIndex,ctlword);
    }

    // 设置目标角度为初始角度
    y1_angle_ = HOME_THETA1;
    y2_angle_ = HOME_THETA2;
    y3_angle_ = HOME_THETA3;

    // 平滑运动到初始位置
    moveAnglesSmoothly(y1_angle_, y2_angle_, y3_angle_, 3.0, true);

    // 更新水杯高度
    cup_position_.z = calculateCupHeight(y1_angle_, y2_angle_, y3_angle_);
    RCLCPP_INFO(this->get_logger(), "已回到初始位置，高度: %.2fmm", cup_position_.z);
  }
  else if (msg->action == "switch_mode")
  {
    // 切换控制模式：PP ↔ CSP
    if (value < 0.5)
    {
      switchMotorMode(MotorMode::PP);
    }
    else
    {
      switchMotorMode(MotorMode::CSP);
    }
  }
  else if (msg->action == "enable_csp_adjust")
  {
    // 启用/禁用CSP调整功能
    enable_csp_adjustment_ = (value > 0.5);
    RCLCPP_INFO(this->get_logger(), "CSP调整 %s", enable_csp_adjustment_ ? "启用" : "禁用");
  }
  else
  {
    // 未知命令
    RCLCPP_WARN(this->get_logger(), "未知字符串命令: %s ", msg->action.c_str());
    return;
  }
}

/**
 * @brief 重置运动状态
 *
 * 清除轨迹，停止所有电机，重置状态标志
 */
void NodeDriverWaist::resetMotionState()
{
  is_moving_ = false;  // 运动标志置为false

  sync_frame_running_ = false;
  current_traj_index_ = 0;  // 轨迹索引重置为0
  trajectory_.clear();      // 清空轨迹队列

  // 停止所有电机
  for (auto motor_id : motor_ids_)
  {
    controller_->stop(motor_id, devIndex);
  }

  RCLCPP_DEBUG(this->get_logger(), "运动状态已重置");
}

/**
 * @brief 更新当前角度
 * @param y1 角度θ₁（度）
 * @param y2 角度θ₂（度）
 * @param y3 角度θ₃（度）
 *
 * 更新角度并验证水杯垂直条件
 */
void NodeDriverWaist::updateCurrentAngles(double y1, double y2, double y3)
{
  y1_angle_ = y1;
  y2_angle_ = y2;
  y3_angle_ = y3;

  // 验证角度是否满足水杯垂直条件
  double total = y1_angle_ + y2_angle_ + y3_angle_;
  if (fabs(total - 90.0) > 1.0 && fabs(total - 270.0) > 1.0)
  {
    RCLCPP_WARN(this->get_logger(), "角度总和异常: %.2f°, 自动调整", total);
    // 自动调整θ₃使总和为90°
    y3_angle_ = 90.0 - (y1_angle_ + y2_angle_);
  }

  RCLCPP_DEBUG(this->get_logger(), "当前角度更新为: (%.2f, %.2f, %.2f)", y1_angle_, y2_angle_, y3_angle_);
}

/**
 * @brief 计算逆运动学
 * @param target_y 目标水杯高度（mm）
 * @param y1_angle 输出：关节1角度（度）
 * @param y2_angle 输出：关节2角度（度）
 * @param y3_angle 输出：关节3角度（度）
 *
 * 使用雅可比矩阵近似求解逆运动学
 * 由于是3自由度平面机械臂，有解析解，这里使用数值方法
 */
void NodeDriverWaist::calculateInverseKinematics(double target_y, double& y1_angle, double& y2_angle, double& y3_angle)
{
  // 计算当前水杯高度
  double current_y = calculateCupHeight(y1_angle_, y2_angle_, y3_angle_);
  double delta_y = target_y - current_y;

  RCLCPP_DEBUG(this->get_logger(), "IK输入: 当前高度=%.2fmm, 目标=%.2fmm, Δ=%.2fmm", current_y, target_y, delta_y);

  // ============================
  // 计算雅可比矩阵（速度映射矩阵）
  // ============================

  // 角度转换为弧度
  double theta1_rad = y1_angle_ * M_PI / 180.0;
  double theta2_rad = y2_angle_ * M_PI / 180.0;
  double theta12_rad = theta1_rad + theta2_rad;                              // θ₁+θ₂
  double theta123_rad = (y1_angle_ + y2_angle_ + y3_angle_) * M_PI / 180.0;  // θ₁+θ₂+θ₃

  // ∂Y/∂θ₁ = L1·cosθ₁ + L2·cos(θ₁+θ₂) + L3·cos(θ₁+θ₂+θ₃)
  // Y对θ₁的偏导数：表示θ₁变化对水杯高度的影响
  double J1 = L1 * cos(theta1_rad) + L2 * cos(theta12_rad) + L3 * cos(theta123_rad);

  // ∂Y/∂θ₂ = L2·cos(θ₁+θ₂) + L3·cos(θ₁+θ₂+θ₃)
  // Y对θ₂的偏导数：表示θ₂变化对水杯高度的影响
  double J2 = L2 * cos(theta12_rad) + L3 * cos(theta123_rad);

  RCLCPP_DEBUG(this->get_logger(), "雅可比矩阵: J1=%.3f mm/rad, J2=%.3f mm/rad", J1, J2);

  // ============================
  // 使用雅可比逆矩阵求解角度变化
  // Δθ = J⁻¹ · ΔY
  // ============================

  // 计算雅可比矩阵的敏感度总和
  double total_sensitivity = fabs(J1) + fabs(J2);

  if (total_sensitivity < 0.001)
  {
    // 雅可比矩阵接近奇异（J1和J2都接近0）
    // 这种情况发生在机械臂接近奇异位置时
    RCLCPP_WARN(this->get_logger(), "雅可比矩阵接近奇异，使用默认变化");
    y1_angle = y1_angle_ + delta_y * 0.01;  // 简单线性变化
    y2_angle = y2_angle_;
  }
  else
  {
    // 正常情况：使用雅可比矩阵分配角度变化
    double ratio1 = fabs(J1) / total_sensitivity;  // θ₁的贡献比例
    double ratio2 = fabs(J2) / total_sensitivity;  // θ₂的贡献比例

    // 将高度变化Δy转换为角度变化Δθ（近似）
    // Δθ ≈ ΔY / (|J1| + |J2|)
    double total_delta_rad = delta_y / total_sensitivity;

    // 分配角度变化
    y1_angle = y1_angle_ + total_delta_rad * ratio1 * 180.0 / M_PI;
    // 注意：J2通常为负值，所以用减号
    y2_angle = y2_angle_ - total_delta_rad * ratio2 * 180.0 / M_PI;
  }

  // 保持水杯垂直：θ₃ = 90° - (θ₁ + θ₂)
  y3_angle = 90.0 - (y1_angle + y2_angle);

  // ============================
  // 角度限位保护
  // ============================
  y1_angle = std::clamp(y1_angle, 0.0, 90.0);      // θ₁范围：0°~90°
  y2_angle = std::clamp(y2_angle, 0.0, 180.0);     // θ₂范围：0°~180°
  y3_angle = std::clamp(y3_angle, -180.0, 180.0);  // θ₃范围：-180°~180°

  // 验证计算结果
  double new_height = calculateCupHeight(y1_angle, y2_angle, y3_angle);
  RCLCPP_DEBUG(this->get_logger(), "IK结果: 新角度=(%.2f,%.2f,%.2f), 计算高度=%.2fmm, 误差=%.2fmm", y1_angle, y2_angle,
               y3_angle, new_height, new_height - target_y);
}

/**
 * @brief 轨迹规划：水杯垂直直线运动
 * @param start_y 起始高度（mm）
 * @param end_y 目标高度（mm）
 * @param duration 运动时间（秒）
 *
 * 使用7次多项式规划水杯高度轨迹
 * 然后通过逆运动学将高度轨迹转换为关节角度轨迹
 */
void NodeDriverWaist::planLinearTrajectory(double start_y, double end_y, double duration)
{
  // 清空之前的轨迹
  trajectory_.clear();

  // 检查参数有效性
  if (duration < 0.1)
  {
    RCLCPP_ERROR(this->get_logger(), "运动时间过短: %.2fs", duration);
    return;
  }

  // 计算轨迹点数：运动时间 × 控制频率
  int num_points = static_cast<int>(duration * CONTROL_FREQ);
  if (num_points < 2)
  {
    num_points = 2;  // 至少需要2个点（起点和终点）
  }

  RCLCPP_INFO(this->get_logger(), "轨迹规划: %.2fmm -> %.2fmm, %d点, %.2fs", start_y, end_y, num_points, duration);

  // ============================================================================
  // 7次多项式轨迹规划公式推导和解释
  // ============================================================================
  //
  // 7次多项式公式：y(t) = a₀ + a₁t + a₂t² + a₃t³ + a₄t⁴ + a₅t⁵ + a₆t⁶ + a₇t⁷
  //
  // 边界条件（共8个条件，对应8个系数）：
  // 1. 位置条件（2个）：y(0)=start_y, y(T)=end_y
  // 2. 速度条件（2个）：y'(0)=0, y'(T)=0
  // 3. 加速度条件（2个）：y''(0)=0, y''(T)=0
  // 4. 加加速度（Jerk）条件（2个）：y'''(0)=0, y'''(T)=0
  //
  // 这样设计的优点：
  // - 起点和终点速度、加速度、加加速度都为0，运动平滑无冲击
  // - 适合需要平稳启停的应用场景
  //
  // 系数推导过程：
  // 设 yd = end_y - start_y, T = duration
  // 根据边界条件解方程组得到：
  //
  // a₀ = start_y
  // a₁ = 0
  // a₂ = 0
  // a₃ = 0
  // a₄ = 35·yd / T⁴
  // a₅ = -84·yd / T⁵
  // a₆ = 70·yd / T⁶
  // a₇ = -20·yd / T⁷
  //
  // 这些系数确保了在t=0和t=T时，位置、速度、加速度、加加速度都满足边界条件
  // ============================================================================

  double T = duration;          // 总运动时间
  double yd = end_y - start_y;  // 总高度变化

  // 检查高度变化是否过大
  if (fabs(yd) > 200.0)
  {
    RCLCPP_WARN(this->get_logger(), "轨迹变化较大: %.2fmm", yd);
  }

  // 7次多项式系数计算
  double a0 = start_y;                 // 常数项：起始位置
  double a1 = 0, a2 = 0, a3 = 0;       // 线性、二次、三次项系数为0（保证起点速度、加速度、加加速度为0）
  double a4 = 35.0 * yd / pow(T, 4);   // 四次项系数
  double a5 = -84.0 * yd / pow(T, 5);  // 五次项系数
  double a6 = 70.0 * yd / pow(T, 6);   // 六次项系数
  double a7 = -20.0 * yd / pow(T, 7);  // 七次项系数

  // ============================
  // 生成轨迹点
  // ============================
  for (int i = 0; i <= num_points; i++)
  {
    // 计算归一化时间：0.0 ~ 1.0
    double t = static_cast<double>(i) / num_points * T;

    // 计算时间t的各次幂
    double t2 = t * t;   // t²
    double t3 = t2 * t;  // t³
    double t4 = t3 * t;  // t⁴
    double t5 = t4 * t;  // t⁵
    double t6 = t5 * t;  // t⁶
    double t7 = t6 * t;  // t⁷

    // 计算当前时刻的水杯高度：y(t) = Σ aᵢ·tⁱ
    double current_y = a0 + a1 * t + a2 * t2 + a3 * t3 + a4 * t4 + a5 * t5 + a6 * t6 + a7 * t7;

    // 创建轨迹点
    TrajectoryPoint point;
    point.time = t;  // 记录时间点

    try
    {
      // 通过逆运动学将水杯高度转换为关节角度
      calculateInverseKinematics(current_y, point.y1_angle, point.y2_angle, point.y3_angle);

      // 检查逆运动学计算结果是否有效
      if (std::isnan(point.y1_angle) || std::isnan(point.y2_angle) || std::isnan(point.y3_angle))
      {
        RCLCPP_ERROR(this->get_logger(), "轨迹点%d逆运动学计算失败", i);
        trajectory_.clear();  // 清空无效轨迹
        return;
      }

      // 将有效点加入轨迹
      trajectory_.push_back(point);
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "轨迹点%d生成异常: %s", i, e.what());
      trajectory_.clear();  // 清空异常轨迹
      return;
    }
  }

  RCLCPP_INFO(this->get_logger(), "轨迹规划完成: %zu个点, 高度变化: %.2fmm", trajectory_.size(), yd);
}

/**
 * @brief 轨迹插值（已弃用，使用7次多项式替代）
 */
void NodeDriverWaist::interpolateTrajectory(const TrajectoryPoint& start, const TrajectoryPoint& end)
{
  double total_time = end.time - start.time;
  int num_interp_points = static_cast<int>(total_time / INTERP_STEP);

  for (int i = 1; i <= num_interp_points; i++)
  {
    double t = static_cast<double>(i) / num_interp_points;
    double s = smoothStep(t);

    TrajectoryPoint interp_point;
    interp_point.time = start.time + t * total_time;

    interp_point.y1_angle = start.y1_angle + s * (end.y1_angle - start.y1_angle);
    interp_point.y2_angle = start.y2_angle + s * (end.y2_angle - start.y2_angle);
    interp_point.y3_angle = start.y3_angle + s * (end.y3_angle - start.y3_angle);

    trajectory_.push_back(interp_point);
  }
}

/**
 * @brief 平滑步进函数
 * @param t 归一化时间（0~1）
 * @return 平滑后的值（0~1）
 *
 * 三次多项式平滑：s(t) = 3t² - 2t³
 * 在t=0和t=1时导数为0，实现平滑过渡
 */
double NodeDriverWaist::smoothStep(double t)
{
  return t * t * (3 - 2 * t);
}

/**
 * @brief 主控制循环
 *
 * 定时器回调函数，按CONTROL_FREQ频率执行
 * 负责执行轨迹运动，逐个发送轨迹点命令
 */
void NodeDriverWaist::controlLoop()
{
  // 如果不在运动中，直接返回
  if (!is_moving_)
  {
    return;
  }

  // 检查轨迹是否为空
  if (trajectory_.empty())
  {
    RCLCPP_WARN(this->get_logger(), "轨迹为空，重置状态");
    // resetMotionState();
    return;
  }

  // 检查索引是否有效
  if (current_traj_index_ >= trajectory_.size())
  {
    RCLCPP_WARN(this->get_logger(), "轨迹索引越界: %zu/%zu", current_traj_index_, trajectory_.size());
    resetMotionState();
    return;
  }

  try
  {
    // ============================
    // 执行当前轨迹点
    // ============================

    // 获取当前轨迹点
    const TrajectoryPoint& point = trajectory_[current_traj_index_];

    // 更新当前角度状态
    updateCurrentAngles(point.y1_angle, point.y2_angle, point.y3_angle);

    // 转换为电机角度（机械坐标系与数学模型之间的转换）
    double y1_motor = 90.0 - point.y1_angle;  // 数学角度转电机角度：差90°
    double y2_motor = -point.y2_angle;        // θ₂符号取反：方向定义不同
    double y3_motor = point.y3_angle;         // θ₃保持不变

    // 发送电机命令
    bool success = true;
    success &= sendMotorCommand(1, y1_motor);  // 电机1：Y1轴
    success &= sendMotorCommand(2, y2_motor);  // 电机2：Y2轴
    success &= sendMotorCommand(3, y3_motor);  // 电机3：Y3轴

    if (!success)
    {
      RCLCPP_ERROR(this->get_logger(), "发送电机命令失败，停止运动");
      resetMotionState();
      return;
    }

    // 计算并更新水杯位置
    cup_position_.z = calculateCupHeight(y1_angle_, y2_angle_, y3_angle_);

    // 输出调试信息（每10个点输出一次，避免日志过多）
    if (current_traj_index_ % 10 == 0)
    {
      RCLCPP_INFO(this->get_logger(), "执行点 %zu/%zu: 电机角度=(%.2f,%.2f,%.2f), 高度=%.2fmm", current_traj_index_ + 1,
                  trajectory_.size(), y1_motor, y2_motor, y3_motor, cup_position_.z);
    }

    // ============================
    // 移动到下一个轨迹点
    // ============================
    current_traj_index_++;

    // 检查是否完成所有轨迹点
    if (current_traj_index_ >= trajectory_.size())
    {
      // 获取最后一个轨迹点
      const TrajectoryPoint& last_point = trajectory_.back();
      updateCurrentAngles(last_point.y1_angle, last_point.y2_angle, last_point.y3_angle);

      // 计算最终水杯高度
      cup_position_.z = calculateCupHeight(y1_angle_, y2_angle_, y3_angle_);

      // 输出运动完成信息
      RCLCPP_INFO(this->get_logger(), "运动完成! 最终高度: %.2fmm, 最终电机角度: (%.2f,%.2f,%.2f)", cup_position_.z,
                  90.0 - y1_angle_, -y2_angle_, y3_angle_);

      // 重置运动状态
      resetMotionState();
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "控制循环异常: %s", e.what());
    resetMotionState();
  }
}

/**
 * @brief 发送电机命令
 * @param motor_id 电机编号（1,2,3）
 * @param angle 目标角度（度）
 * @return 成功返回true，失败返回false
 *
 * 将角度命令转换为脉冲位置并发送给指定电机
 * 包含角度限幅保护和错误处理
 */
bool NodeDriverWaist::sendMotorCommand(int motor_id, double angle)
{
  try
  {
    // 检查电机ID是否有效（1,2,3）
    if (motor_id < 1 || motor_id > 3)
    {
      RCLCPP_ERROR(this->get_logger(), "无效的电机ID: %d", motor_id);
      return false;
    }

    // ============================
    // 角度限幅保护
    // ============================
    double clamped_angle = angle;
    switch (motor_id)
    {
      case 1:  // Y1电机：限幅范围 -30° ~ 108°
        clamped_angle = std::clamp(angle, -30.0, 108.0);
        break;
      case 2:  // Y2电机：限幅范围 -120° ~ 180°
        clamped_angle = std::clamp(angle, -120.0, 30.0);
        break;
      case 3:  // Y3电机：限幅范围 -180° ~ 180°
        clamped_angle = std::clamp(angle, -117.0, 105.0);
        break;
    }

    // 如果角度被限幅，输出警告
    if (fabs(clamped_angle - angle) > 0.1)
    {
      RCLCPP_WARN(this->get_logger(), "电机%d角度限幅: %.2f -> %.2f", motor_id, angle, clamped_angle);
    }

    // ============================
    // 角度转换为脉冲位置
    // ============================
    int32_t position = static_cast<int32_t>(clamped_angle * PULSE_PER_DEGREE);

    // 使用控制器发送命令
    controller_->setTargetPosition(motor_id, devIndex, position, ctlword);

    // 如果是CSP模式，标记电机为运动状态
    if (motor_mode_ == MotorMode::CSP)
    {
      auto csp_controller = dynamic_cast<CSPController*>(controller_.get());
      if (csp_controller)
      {
        csp_controller->setMoving(motor_id, true);
      }
    }

    // 记录发送的命令
    // RCLCPP_DEBUG(this->get_logger(), "发送命令: 电机%d -> %.2f° (%d脉冲)", motor_id, clamped_angle, position);

    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "发送电机%d命令失败: %s", motor_id, e.what());
    return false;
  }
}

/**
 * @brief 水杯垂直升降运动
 * @param distance_mm 升降距离（mm，正值为上升，负值为下降）
 * @param duration 运动时间（秒）
 *
 * 高层运动接口：用户指定升降距离和时间
 * 内部进行轨迹规划和逆运动学计算
 */
void NodeDriverWaist::moveCupUpDown(double distance_mm, double duration)
{
  // 打印调用信息
  RCLCPP_INFO(this->get_logger(), "调用moveCupUpDown: distance=%.1fmm, duration=%.1fs", distance_mm, duration);

  // 检查是否已在运动中
  if (is_moving_)
  {
    RCLCPP_WARN(this->get_logger(), "系统已在运动中，当前索引: %zu/%zu", current_traj_index_, trajectory_.size());

    // 强制停止当前运动
    // resetMotionState();
    RCLCPP_INFO(this->get_logger(), "已强制停止当前运动");

    // 等待一小段时间让电机停止
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  // 验证输入参数
  if (duration <= 0)
  {
    RCLCPP_ERROR(this->get_logger(), "无效的运动时间: %.1fs", duration);
    return;
  }

  // 获取当前实际高度
  double current_height = calculateCupHeight(y1_angle_, y2_angle_, y3_angle_);
  double target_height = current_height + distance_mm;

  RCLCPP_INFO(this->get_logger(), "当前高度: %.2fmm -> 目标高度: %.2fmm (Δ=%.2fmm)", current_height, target_height,
              distance_mm);

  if (target_height < MIN_HEIGHT || target_height > MAX_HEIGHT)
  {
    RCLCPP_ERROR(this->get_logger(), "目标高度%.2fmm超出范围[%.2f, %.2f]", target_height, MIN_HEIGHT, MAX_HEIGHT);
    return;
  }

  // 重置运动状态
  // resetMotionState();

  // 规划直线轨迹
  planLinearTrajectory(current_height, target_height, duration);

  // 检查轨迹是否成功生成
  if (trajectory_.empty())
  {
    RCLCPP_ERROR(this->get_logger(), "轨迹规划失败，轨迹为空");
    return;
  }

  RCLCPP_INFO(this->get_logger(), "轨迹规划成功: %zu个点, 总时间: %.1fs", trajectory_.size(), duration);

  // 输出轨迹详细信息
  const TrajectoryPoint& first = trajectory_.front();
  const TrajectoryPoint& last = trajectory_.back();
  // 计算角度变化量
  double delta_y1 = last.y1_angle - first.y1_angle;
  double delta_y2 = last.y2_angle - first.y2_angle;
  double delta_y3 = last.y3_angle - first.y3_angle;

  RCLCPP_INFO(this->get_logger(), "起始点: 数学角度=(%.2f,%.2f,%.2f)", first.y1_angle, first.y2_angle, first.y3_angle);
  RCLCPP_INFO(this->get_logger(), "结束点: 数学角度=(%.2f,%.2f,%.2f)", last.y1_angle, last.y2_angle, last.y3_angle);
  RCLCPP_INFO(this->get_logger(), "角度变化: Δθ₁=%.3f°, Δθ₂=%.3f°, Δθ₃=%.3f°", delta_y1, delta_y2, delta_y3);

  // 开始运动
  is_moving_ = true;
  current_traj_index_ = 0;

  RCLCPP_INFO(this->get_logger(), "开始运动...");
}

/**
 * @brief 系统状态检查
 *
 * 输出当前系统状态信息，用于调试和监控
 */
void NodeDriverWaist::checkSystemStatus()
{
  RCLCPP_INFO(this->get_logger(), "=== 系统状态检查 ===");
  RCLCPP_INFO(this->get_logger(), "控制模式: %s", (motor_mode_ == MotorMode::PP) ? "PP" : "CSP");
  RCLCPP_INFO(this->get_logger(), "运动状态: %s", is_moving_ ? "运动中" : "空闲");
  RCLCPP_INFO(this->get_logger(), "轨迹点数: %zu", trajectory_.size());
  RCLCPP_INFO(this->get_logger(), "当前索引: %zu", current_traj_index_);

  // CSP模式特有信息
  if (motor_mode_ == MotorMode::CSP)
  {
    RCLCPP_INFO(this->get_logger(), "CSP更新频率: %d Hz", control_frequency_);
    RCLCPP_INFO(this->get_logger(), "CSP调整功能: %s", enable_csp_adjustment_ ? "启用" : "禁用");

    // 显示每个电机的详细状态
    for (auto motor_id : motor_ids_)
    {
      double current_pos = controller_->getCurrentPosition(motor_id, devIndex);
      bool target_reached = controller_->isTargetReached(motor_id, devIndex);

      RCLCPP_INFO(this->get_logger(), "电机%d: 当前位置=%.2f°, 目标到达=%s", motor_id, current_pos,
                  target_reached ? "是" : "否");
    }
  }

  // 角度信息
  RCLCPP_INFO(this->get_logger(), "当前数学角度: (%.2f, %.2f, %.2f)", y1_angle_, y2_angle_, y3_angle_);
  RCLCPP_INFO(this->get_logger(), "当前电机角度: (%.2f, %.2f, %.2f)", 90.0 - y1_angle_, -y2_angle_, y3_angle_);
  // 水杯高度
  RCLCPP_INFO(this->get_logger(), "水杯高度: %.2fmm", calculateCupHeight(y1_angle_, y2_angle_, y3_angle_));

  // 控制频率
  RCLCPP_INFO(this->get_logger(), "控制频率: %.1f Hz", CONTROL_FREQ);
}

/**
 * 7次多项式轨迹规划公式详细解释
代码中出现的7次多项式系数公式：

cpp
double a0 = start_y;
double a1 = 0, a2 = 0, a3 = 0;
double a4 = 35.0 * yd / pow(T, 4);
double a5 = -84.0 * yd / pow(T, 5);
double a6 = 70.0 * yd / pow(T, 6);
double a7 = -20.0 * yd / pow(T, 7);
1. 公式来源和推导
这个7次多项式轨迹规划是基于边界条件约束法推导出来的。我们设运动时间为T，起始位置为start_y，结束位置为end_y，总位移yd =
end_y - start_y。

我们需要满足8个边界条件（对应8个系数a₀~a₇）：

位置边界条件（2个）：
t=0时：y(0) = start_y

t=T时：y(T) = end_y

速度边界条件（2个）：
t=0时：y'(0) = 0（起点速度为0）

t=T时：y'(T) = 0（终点速度为0）

加速度边界条件（2个）：
t=0时：y''(0) = 0（起点加速度为0）

t=T时：y''(T) = 0（终点加速度为0）

加加速度（Jerk）边界条件（2个）：
t=0时：y'''(0) = 0（起点加加速度为0）

t=T时：y'''(T) = 0（终点加加速度为0）

2. 数学推导过程
设7次多项式为：

text
y(t) = a₀ + a₁t + a₂t² + a₃t³ + a₄t⁴ + a₅t⁵ + a₆t⁶ + a₇t⁷
各阶导数：

text
y'(t) = a₁ + 2a₂t + 3a₃t² + 4a₄t³ + 5a₅t⁴ + 6a₆t⁵ + 7a₇t⁶
y''(t) = 2a₂ + 6a₃t + 12a₄t² + 20a₅t³ + 30a₆t⁴ + 42a₇t⁵
y'''(t) = 6a₃ + 24a₄t + 60a₅t² + 120a₆t³ + 210a₇t⁴
代入边界条件：

y(0) = start_y → a₀ = start_y

y'(0) = 0 → a₁ = 0

y''(0) = 0 → 2a₂ = 0 → a₂ = 0

y'''(0) = 0 → 6a₃ = 0 → a₃ = 0

y(T) = end_y → a₀ + a₄T⁴ + a₅T⁵ + a₆T⁶ + a₇T⁷ = end_y

y'(T) = 0 → 4a₄T³ + 5a₅T⁴ + 6a₆T⁵ + 7a₇T⁶ = 0

y''(T) = 0 → 12a₄T² + 20a₅T³ + 30a₆T⁴ + 42a₇T⁵ = 0

y'''(T) = 0 → 24a₄T + 60a₅T² + 120a₆T³ + 210a₇T⁴ = 0

令yd = end_y - start_y，解这个线性方程组，得到：

text
a₄ = 35·yd / T⁴
a₅ = -84·yd / T⁵
a₆ = 70·yd / T⁶
a₇ = -20·yd / T⁷
3. 物理意义和优点
这种轨迹规划的物理意义：

平滑启停：起点和终点的速度、加速度、加加速度都为0，避免了机械冲击

连续高阶导数：位置、速度、加速度、加加速度都连续变化

最小冲击：减少了对机械结构的冲击，延长设备寿命

优点：

运动过程非常平滑，适合精密机械

易于实现和计算

参数调整简单（只需时间T和位移yd）


2. 7次多项式轨迹规划
数学原理：y(t) = Σ(a_i * t^i), i=0..7

边界条件：起点和终点的位置、速度、加速度、加加速度为零

系数公式：

a₀ = start_y

a₁ = a₂ = a₃ = 0

a₄ = 35Δy/T⁴

a₅ = -84Δy/T⁵

a₆ = 70Δy/T⁶

a₇ = -20Δy/T⁷

3. 运动学计算
正向运动学：根据关节角度计算末端位置

逆运动学：根据末端位置计算关节角度（雅可比矩阵近似法）

垂直条件：θ₁ + θ₂ + θ₃ = 90°（或270°）保持水杯垂直
 * @brief 角度插值运动
 * @param target_y1 目标角度θ₁（度）
 * @param target_y2 目标角度θ₂（度）
 * @param target_y3 目标角度θ₃（度）
 * @param duration 运动时间（秒）
 * @param should_upstrait 是否保持水杯垂直
 *
 * 从当前角度平滑运动到目标角度
 * 使用7次多项式插值生成平滑轨迹
 */
void NodeDriverWaist::moveToAngles(double target_y1, double target_y2, double target_y3, double duration,
                                   bool should_upstrait)
{
  // 输入验证
  if (duration <= 0)
  {
    RCLCPP_ERROR(this->get_logger(), "无效的运动时间: %.1fs", duration);
    return;
  }

  // 验证目标角度是否满足水杯垂直条件
  double target_sum = target_y1 + target_y2 + target_y3;
  bool is_near_90 = fabs(target_sum - 90.0) < 1.0;
  bool is_near_270 = fabs(target_sum - 270.0) < 1.0;

  if (!is_near_90 && !is_near_270)
  {
    RCLCPP_WARN(this->get_logger(), "目标角度不满足垂直条件: θ₁+θ₂+θ₃=%.2f°, 将自动调整θ₃", target_sum);

    // 如果需要保持水杯垂直，自动调整θ₃
    if (should_upstrait)
    {
      target_y3 = 90.0 - (target_y1 + target_y2);
    }
    RCLCPP_INFO(this->get_logger(), "调整后目标角度: (%.2f, %.2f, %.2f)", target_y1, target_y2, target_y3);
  }

  // 检查是否已在运动中
  if (is_moving_)
  {
    RCLCPP_WARN(this->get_logger(), "系统已在运动中，将重置当前运动");
    //resetMotionState();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

  // 获取当前角度作为起始点
  double start_y1 = y1_angle_;
  double start_y2 = y2_angle_;
  double start_y3 = y3_angle_;

  RCLCPP_INFO(this->get_logger(), "角度插值运动: (%.2f,%.2f,%.2f) -> (%.2f,%.2f,%.2f), %.1fs", start_y1, start_y2,
              start_y3, target_y1, target_y2, target_y3, duration);

  // 验证当前角度是否满足垂直条件
  double start_sum = start_y1 + start_y2 + start_y3;
  if (fabs(start_sum - 90.0) > 1.0 && fabs(start_sum - 270.0) > 1.0)
  {
    RCLCPP_WARN(this->get_logger(), "当前角度不满足垂直条件: %.2f°, 将调整起始点", start_sum);
    start_y3 = 90.0 - (start_y1 + start_y2);
  }

  // 清除现有轨迹
  // resetMotionState();

  // 计算轨迹点数量
  int num_points = static_cast<int>(duration * CONTROL_FREQ);
  if (num_points < 2)
  {
    num_points = 2;  // 至少需要起点和终点
  }

  RCLCPP_INFO(this->get_logger(), "生成%d个轨迹点，控制频率: %.1fHz", num_points, CONTROL_FREQ);

  // ============================
  // 7次多项式插值轨迹生成
  // ============================
  double T = duration;  // 总运动时间

  // θ₁的7次多项式系数（与planLinearTrajectory中的推导相同）
  double a0 = start_y1;           // 起始位置
  double a1 = 0, a2 = 0, a3 = 0;  // 速度、加速度、加加速度在起点为0
  double a4 = 35.0 * (target_y1 - start_y1) / pow(T, 4);
  double a5 = -84.0 * (target_y1 - start_y1) / pow(T, 5);
  double a6 = 70.0 * (target_y1 - start_y1) / pow(T, 6);
  double a7 = -20.0 * (target_y1 - start_y1) / pow(T, 7);

  // θ₂的7次多项式系数
  double b0 = start_y2;           // 起始位置
  double b1 = 0, b2 = 0, b3 = 0;  // 速度、加速度、加加速度在起点为0
  double b4 = 35.0 * (target_y2 - start_y2) / pow(T, 4);
  double b5 = -84.0 * (target_y2 - start_y2) / pow(T, 5);
  double b6 = 70.0 * (target_y2 - start_y2) / pow(T, 6);
  double b7 = -20.0 * (target_y2 - start_y2) / pow(T, 7);

  // 生成轨迹点
  for (int i = 0; i <= num_points; i++)
  {
    double t = static_cast<double>(i) / num_points * T;
    double t2 = t * t, t3 = t2 * t, t4 = t3 * t, t5 = t4 * t, t6 = t5 * t, t7 = t6 * t;

    TrajectoryPoint point;
    point.time = t;

    // 计算插值后的θ₁和θ₂
    point.y1_angle = a0 + a1 * t + a2 * t2 + a3 * t3 + a4 * t4 + a5 * t5 + a6 * t6 + a7 * t7;
    point.y2_angle = b0 + b1 * t + b2 * t2 + b3 * t3 + b4 * t4 + b5 * t5 + b6 * t6 + b7 * t7;

    // 计算θ₃以确保水杯垂直：θ₃ = 90° - (θ₁ + θ₂)
    point.y3_angle = 90.0 - (point.y1_angle + point.y2_angle);

    // 角度限位保护
    point.y1_angle = std::clamp(point.y1_angle, 0.0, 90.0);
    point.y2_angle = std::clamp(point.y2_angle, 0.0, 180.0);
    point.y3_angle = std::clamp(point.y3_angle, -180.0, 180.0);

    // 验证垂直条件
    double current_sum = point.y1_angle + point.y2_angle + point.y3_angle;
    if (fabs(current_sum - 90.0) > 0.1)
    {
      RCLCPP_WARN(this->get_logger(), "轨迹点%d垂直条件偏差: %.3f°, 重新计算θ₃", i, current_sum - 90.0);
      point.y3_angle = 90.0 - (point.y1_angle + point.y2_angle);
    }

    // 检查水杯高度是否在合理范围内
    double cup_height = calculateCupHeight(point.y1_angle, point.y2_angle, point.y3_angle);
    if (cup_height < MIN_HEIGHT || cup_height > MAX_HEIGHT)
    {
      RCLCPP_WARN(this->get_logger(), "轨迹点%d水杯高度异常: %.2fmm", i, cup_height);
    }

    // 将轨迹点加入队列
    trajectory_.push_back(point);
  }

  // 检查轨迹是否有效
  if (trajectory_.empty())
  {
    RCLCPP_ERROR(this->get_logger(), "轨迹生成失败");
    return;
  }

  // 验证起始点和终点
  const TrajectoryPoint& first_point = trajectory_.front();
  const TrajectoryPoint& last_point = trajectory_.back();

  RCLCPP_INFO(this->get_logger(), "轨迹验证:");
  RCLCPP_INFO(this->get_logger(), "起始点: (%.3f, %.3f, %.3f) 总和: %.3f", first_point.y1_angle, first_point.y2_angle,
              first_point.y3_angle, first_point.y1_angle + first_point.y2_angle + first_point.y3_angle);
  RCLCPP_INFO(this->get_logger(), "结束点: (%.3f, %.3f, %.3f) 总和: %.3f", last_point.y1_angle, last_point.y2_angle,
              last_point.y3_angle, last_point.y1_angle + last_point.y2_angle + last_point.y3_angle);

  // 计算起始和结束高度
  double start_height = calculateCupHeight(start_y1, start_y2, start_y3);
  double target_height = calculateCupHeight(target_y1, target_y2, target_y3);

  RCLCPP_INFO(this->get_logger(), "水杯高度变化: %.2fmm -> %.2fmm (Δ=%.2fmm)", start_height, target_height,
              target_height - start_height);

  // 开始运动
  is_moving_ = true;
  current_traj_index_ = 0;

  RCLCPP_INFO(this->get_logger(), "角度插值运动开始...");
}

/**
 * @brief 角度平滑运动（高层接口）
 * @param target_y1 目标角度θ₁（度）
 * @param target_y2 目标角度θ₂（度）
 * @param target_y3 目标角度θ₃（度）
 * @param duration 运动时间（秒）
 * @param should_upstrait 是否保持水杯垂直
 *
 * 用户调用接口，内部调用moveToAngles生成轨迹
 */
void NodeDriverWaist::moveAnglesSmoothly(double target_y1, double target_y2, double target_y3, double duration,
                                         bool should_upstrait)
{
  // 打印开始信息
  RCLCPP_INFO(this->get_logger(), "开始角度平滑运动: (%.2f,%.2f,%.2f) -> (%.2f,%.2f,%.2f), %.1fs", y1_angle_, y2_angle_,
              y3_angle_, target_y1, target_y2, target_y3, duration);

  // 检查是否已在运动中
  if (is_moving_)
  {
    RCLCPP_WARN(this->get_logger(), "系统已在运动中，等待完成或调用reset后重试");
    return;
  }

  // 生成轨迹
  moveToAngles(target_y1, target_y2, target_y3, duration, should_upstrait);

  // 检查轨迹是否生成成功
  if (trajectory_.empty())
  {
    RCLCPP_ERROR(this->get_logger(), "轨迹生成失败，无法开始运动");
    return;
  }

  // 开始运动
  is_moving_ = true;
  current_traj_index_ = 0;

  // 立即执行第一个轨迹点（不等待下一个控制周期）
  executeCurrentTrajectoryPoint();

  RCLCPP_INFO(this->get_logger(), "角度平滑运动已开始，%zu个轨迹点", trajectory_.size());
}

/**
 * @brief 执行当前轨迹点的电机命令
 *
 * 从轨迹队列中取出当前点，转换为电机命令并发送
 * 用于立即执行，而不是等待控制定时器
 */
void NodeDriverWaist::executeCurrentTrajectoryPoint()
{
  if (!is_moving_ || trajectory_.empty() || current_traj_index_ >= trajectory_.size())
  {
    return;
  }

  try
  {
    // 获取当前轨迹点
    const TrajectoryPoint& point = trajectory_[current_traj_index_];

    // 更新当前角度状态
    updateCurrentAngles(point.y1_angle, point.y2_angle, point.y3_angle);

    // 数学角度转换为电机角度
    double y1_motor = 90.0 - point.y1_angle;    // 数学角度转电机角度
    double y2_motor = (-1.0) * point.y2_angle;  // θ₂符号取反
    double y3_motor = point.y3_angle;           // θ₃保持不变

    // 发送电机命令
    bool success = true;
    success &= sendMotorCommand(1, y1_motor);
    success &= sendMotorCommand(2, y2_motor);
    success &= sendMotorCommand(3, y3_motor);

    if (!success)
    {
      RCLCPP_ERROR(this->get_logger(), "发送电机命令失败，停止运动");
      resetMotionState();
      return;
    }

    // 计算并更新水杯位置
    cup_position_.z = calculateCupHeight(y1_angle_, y2_angle_, y3_angle_);

    // 输出当前执行信息（每10个点输出一次）
    if (current_traj_index_ % 10 == 0)
    {
      RCLCPP_INFO(this->get_logger(), "执行点 %zu/%zu: 数学角度=(%.2f,%.2f,%.2f), 高度=%.2fmm", current_traj_index_ + 1,
                  trajectory_.size(), point.y1_angle, point.y2_angle, point.y3_angle, cup_position_.z);
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(this->get_logger(), "执行轨迹点异常: %s", e.what());
    resetMotionState();
  }
}

/**
 * @brief 切换控制模式
 * @param mode 目标模式：PP或CSP
 *
 * 动态切换控制模式，需要重新初始化控制器和电机
 */
void NodeDriverWaist::switchMotorMode(MotorMode mode)
{
  // 如果已经是目标模式，直接返回
  if (motor_mode_ == mode)
  {
    return;
  }

  RCLCPP_INFO(this->get_logger(), "切换控制模式: %s -> %s", (motor_mode_ == MotorMode::PP) ? "PP" : "CSP",
              (mode == MotorMode::PP) ? "PP" : "CSP");

  // 步骤1: 停止当前运动
  resetMotionState();

  // 步骤2: 停止CSP状态更新线程（如果正在运行）
  if (state_update_running_)
  {
    state_update_running_ = false;
    if (state_update_thread_.joinable())
    {
      state_update_thread_.join();
      RCLCPP_INFO(this->get_logger(), "CSP状态更新线程已停止");
    }
  }

  // 步骤3: 禁用所有电机
  unintialize_all_motors();

  // 步骤4: 切换模式标志
  motor_mode_ = mode;
  is_csp_mode_enabled_ = (mode == MotorMode::CSP);

  // 步骤5: 根据新模式创建控制器
  switch (motor_mode_)
  {
    case MotorMode::PP:
      controller_ = std::make_unique<PPController>();
      break;
    case MotorMode::CSP:
      controller_ = std::make_unique<CSPController>();
      // 启动CSP状态更新线程
      state_update_running_ = true;
      state_update_thread_ = std::thread([this]() {
        RCLCPP_INFO(this->get_logger(), "CSP状态更新线程已启动");
        while (state_update_running_)
        {
          updateMotorStates();  // 更新电机状态

          // 固定频率更新
          std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(1000.0 / control_frequency_)));
        }
        RCLCPP_INFO(this->get_logger(), "CSP状态更新线程已停止");
      });
      break;
  }

  // 步骤6: 重新初始化电机
  initialize_all_motors();

  RCLCPP_INFO(this->get_logger(), "控制模式切换完成");
}

/**
 * @brief 根据反馈调整CSP指令（类似MIT控制协议）
 * @param motor_id 电机ID
 * @param current_pos 当前位置（脉冲）
 * @param target_pos 目标位置（脉冲）
 *
 * MIT风格控制律：位置环P控制 + 速度前馈 + 扭矩前馈
 * 这里实现简化的P控制调整
 *  * TODO: 未设置位置限位
 */
void NodeDriverWaist::adjustCSPCommand(uint8_t motor_id, int32_t current_pos, int32_t target_pos)
{
  // 计算位置误差
  int32_t position_error = target_pos - current_pos;

  // 简单的比例控制（P控制）
  double kp = 0.1;  // 位置比例系数，需要根据实际系统调整
  int32_t adjustment = static_cast<int32_t>(position_error * kp);

  // 计算调整后的目标位置
  int32_t new_target = current_pos + adjustment;

  // 限幅保护
  if (new_target > P_MAX)
    new_target = P_MAX;
  else if (new_target < P_MIN)
    new_target = P_MIN;

  // 发送调整后的目标位置
  controller_->setTargetPosition(motor_id, devIndex, new_target, ctlword);

  RCLCPP_DEBUG(this->get_logger(), "CSP调整: 电机%d 误差=%d 调整量=%d 新目标=%d", motor_id, position_error, adjustment,
               new_target);
}

/**
 * @brief 打印十六进制数组（调试用）
 * @param isSend 是否为发送数据
 * @param data 数据数组
 * @param length 数据长度
 */
void NodeDriverWaist::printHexArray(bool isSend, const unsigned char* data, size_t length)
{
  if (isSend)
    std::cout << "send:";
  else
    std::cout << "receive:";
  for (size_t i = 0; i < length; ++i)
    std::cout << std::hex << std::setw(2) << std::setfill('0') << static_cast<int>(data[i]) << " ";
  std::cout << std::endl;
}

/**
 * @brief CAN发送回调函数
 * @param devIndex 设备索引
 * @param msg CAN消息
 *
 * 底层CAN发送回调，用于调试
 */
void NodeDriverWaist::sendCallback(huint8 devIndex, const harmonic_CanMsg* msg)
{
  std::cout << "[0x" << std::hex << msg->canId << std::dec << "]";
  // printHexArray(true, msg->data, msg->len);
}

/**
 * @brief CAN接收回调函数
 * @param devIndex 设备索引
 * @param msg CAN消息
 *
 * 底层CAN接收回调，用于调试
 */
void NodeDriverWaist::receiveCallback(huint8 devIndex, const harmonic_CanMsg* msg)
{
  std::cout << "[0x" << std::hex << msg->canId << std::dec << "]";
  // printHexArray(false, msg->data, msg->len);
}

}  // namespace flexion_interface