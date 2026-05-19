CANopen ID 含义解析
1. NMT 管理相关 (0x000, 0x080, 0x700系列)
0x000: NMT (Network Management) 消息，用于控制节点状态
0x080: SYNC (同步) 消息，CSP模式的关键同步帧
0x700系列 (0x701, 0x702, 0x703): 心跳消息，节点状态报告

2. PDO (过程数据对象) - 0x180, 0x200, 0x280, 0x380, 0x480系列
0x180 + node_id: TPDO1 (发送PDO1) - 电机发送状态给主站
0x200 + node_id: RPDO1 (接收PDO1) - 主站发送目标位置给电机
0x280 + node_id: TPDO2 - 另一个发送通道
0x380 + node_id: TPDO3 - 第三个发送通道
0x480 + node_id: TPDO4 - 第四个发送通道

3. SDO (服务数据对象) - 0x600系列
0x600 + node_id: SDO 发送 (主站 → 从站)
0x580 + node_id: SDO 响应 (从站 → 主站)


sudo apt-get install libserial-dev


# 初始状态
ros2 topic pub -1 /f2/body/lowcmd flexion_msgs/msg/LowCmd '
{
  "bandwidth": 1000,
  "motor_cmd": [
    {"mode": 1, "p": 82.5, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},    
    {"mode": 1, "p": -120.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},     
    {"mode": 1, "p": -37.5, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},   
  ],
  "led": [0, 0, 0, 0],
  "fan": [100, 100],
  "gpio": 0,
  "reserve": 0,
  "crc": 0
}'


# 折叠状态
ros2 topic pub -1 /f2/body/lowcmd flexion_msgs/msg/LowCmd '
{
  "bandwidth": 1000,
  "motor_cmd": [
    {"mode": 1, "p": 100.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},    
    {"mode": 1, "p": -100.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},     
    {"mode": 1, "p": 120.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},   
  ],
  "led": [0, 0, 0, 0],
  "fan": [100, 100],
  "gpio": 0,
  "reserve": 0,
  "crc": 0
}'

# 先让身体竖直，避免压倒设备
ros2 topic pub -1 /f2/body/lowcmd flexion_msgs/msg/LowCmd '
{
  "bandwidth": 1000,
  "motor_cmd": [
    {"mode": 1, "p": 100.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},    
    {"mode": 1, "p": -100.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},     
    {"mode": 1, "p": 0.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},   
  ],
  "led": [0, 0, 0, 0],
  "fan": [100, 100],
  "gpio": 0,
  "reserve": 0,
  "crc": 0
}'


# 竖直状态
ros2 topic pub -1 /f2/body/lowcmd flexion_msgs/msg/LowCmd '
{
  "bandwidth": 1000,
  "motor_cmd": [
    {"mode": 1, "p": 0.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},    
    {"mode": 1, "p": 0.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},     
    {"mode": 1, "p": 0.0, "v": 0.0, "kp": 0.0, "kd": 0.0, "tau": 0.0, "reserve": [0, 0, 0]},   
  ],
  "led": [0, 0, 0, 0],
  "fan": [100, 100],
  "gpio": 0,
  "reserve": 0,
  "crc": 0
}'



ros2 topic pub -1 /f2/body/strcmd flexion_msgs/msg/StringCmd '
{
  "canid": 1,
  "action": "fold",
  "value": 0.0,
  "reserved": 0.0
}'

<!-- 身体站直 -->
ros2 topic pub -1 /f2/body/strcmd flexion_msgs/msg/StringCmd '
{
  "canid": 1,
  "action": "upstrait",
  "value": 0.0,
  "duration": 10,
  "reserved": 0.0
}'

<!-- 身体复位 -->
ros2 topic pub -1 /f2/body/strcmd flexion_msgs/msg/StringCmd '
{
  "canid": 1,
  "action": "home",
  "value": 0.0,
  "duration": 10,
  "reserved": 0.0
}'

<!-- 身体上升 -->
ros2 topic pub -1 /f2/body/strcmd flexion_msgs/msg/StringCmd '
{
  "canid": 1,
  "action": "lift",
  "value": 50.0,
  "duration": 5,
  "reserved": 0.0
}'

<!-- 身体下降 -->
<!-- ros2 topic pub -1 /f2/body/strcmd flexion_msgs/msg/StringCmd '
{
  "canid": 1,
  "action": "lift",
  "value": -50.0,
  "duration": 10,
  "reserved": 0.0
}' -->
ros2 topic pub -1 /f2/body/strcmd flexion_msgs/msg/StringCmd '
{
  "canid": 1,
  "action": "lift",
  "value": -50.0,
  "duration": 5,
  "reserved": 0.0
}'

g++ -o test_pp_mode test_pp_mode.cpp -L../lib/arch64 -leu_harmonic

g++ -o test_two_device_csp_mode test_two_motor_csp_mode.cpp -L../lib/arch64 -leu_harmonic



# 直接在命令行传递参数
ros2 run flexion_drv_waist waist_interface --ros-args -p can_port:=can4 -p velocity:=20.0 -p acceleration:=100.0

# 或者指定外部配置文件
ros2 run flexion_drv_waist waist_interface --ros-args -p config_file:=$(pwd)/config/waist_config.yaml


默认PP模式：ros2 run flexion_drv_waist waist_interface

CSP模式：ros2 run flexion_drv_waist waist_interface --ros-args -p motor_mode:=CSP

使用配置文件：ros2 run flexion_drv_waist waist_interface --ros-args -p config_file:=/path/to/config.yaml

运行时切换模式：发送switch_mode字符串命令