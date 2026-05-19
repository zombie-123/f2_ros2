# 右手
ros2 topic pub -1 /f2/arm/action flexion_msgs/msg/StringCmd '
{
  "left": 0,
  "action": "shake_up",
}'

ros2 topic pub -1 /f2/arm/action flexion_msgs/msg/StringCmd '
{
  "left": 0,
  "action": "shake_down",
}'


# 左手
ros2 topic pub -1 /f2/arm/action flexion_msgs/msg/StringCmd '
{
  "left": 1,
  "action": "shake_up",
}'

ros2 topic pub -1 /f2/arm/action flexion_msgs/msg/StringCmd '
{
  "left": 1,
  "action": "shake_down",
}'









# 右手 - 挥手
ros2 topic pub -1 /f2/arm/action flexion_msgs/msg/StringCmd '
{
  "left": 0,
  "action": "wave_up",
}'

ros2 topic pub -1 /f2/arm/action flexion_msgs/msg/StringCmd '
{
  "left": 0,
  "action": "wave_right",
}'

ros2 topic pub -1 /f2/arm/action flexion_msgs/msg/StringCmd '
{
  "left": 0,
  "action": "wave_left",
}'

ros2 topic pub -1 /f2/arm/action flexion_msgs/msg/StringCmd '
{
  "left": 0,
  "action": "shake_down",
}'