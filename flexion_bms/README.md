# Battery Manager ROS 2 Node

## 概述
这是一个用于YDE-BTXXSXX锂电池保护板的ROS 2电源管理节点。节点通过CAN总线与电池保护板通信，周期性地（默认每3分钟）发布电池状态信息。

## 功能特性
- 支持YDE-BTXXSXX系列锂电池保护板CAN通信协议
- 周期性的电池数据采集和发布
- 可配置的发布间隔（通过YAML配置文件）
- 完整的电池状态监控：电压、电流、温度、SOC等
- 支持电池保护状态和告警信息
- 支持MOS管状态控制

## 硬件要求
- YDE-BTXXSXX系列锂电池保护板
- CAN总线接口（如SocketCAN、USB-CAN适配器等）
- Ubuntu 22.04 + ROS 2 Humble

## 安装

### 1. 安装依赖
```bash
sudo apt-get update
sudo apt-get install ros-humble-can-msgs ros-humble-sensor-msgs
sudo apt-get install libyaml-cpp-dev
sudo apt-get install can-utils


查看电池数据
bash
# 查看完整的电池状态
ros2 topic echo /battery/state

# 查看SOC
ros2 topic echo /battery/soc

# 查看电压
ros2 topic echo /battery/voltage

# 查看电流
ros2 topic echo /battery/current

# 查看温度
ros2 topic echo /battery/temperature

# 查看状态信息
ros2 topic echo /battery/status
节点说明
发布的话题
/battery/state (sensor_msgs/msg/BatteryState) - 完整的电池状态信息

/battery/soc (std_msgs/msg/Float32) - 电池剩余电量百分比

/battery/voltage (std_msgs/msg/Float32) - 电池总电压

/battery/current (std_msgs/msg/Float32) - 电池电流（正为充电，负为放电）

/battery/temperature (std_msgs/msg/Float32) - 电池平均温度

/battery/status (std_msgs/msg/String) - 电池状态字符串信息

订阅的话题
/can/received_messages (can_msgs/msg/Frame) - CAN总线接收到的消息

参数
publish_interval (double) - 数据发布间隔（秒），默认180.0

request_interval (double) - CAN请求间隔（秒），默认0.4

can_interface (string) - CAN接口名称，默认"can3"

can_baudrate (int) - CAN波特率，默认500000

enable_automatic_report (bool) - 是否启用自动上报，默认true

battery_cell_count (int) - 电池串数，默认0（自动识别）

协议说明
本节点实现了YDE-BTXXSXX锂电池保护板的CAN通信协议：

使用扩展帧格式

波特率：500kbps

设备发送标识符：0x11110100-0x111101FF

设备接收标识符：0x11010100-0x110101FF

主动上报间隔：400ms



sudo apt-get update
sudo apt-get install ros-humble-can-msgs ros-humble-sensor-msgs
sudo apt-get install libyaml-cpp-dev libsocketcan-dev can-utils