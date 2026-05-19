# RobotAction.msg
uint8 action_type
string action_name
float32 duration
geometry_msgs/Point target_position

uint8 NO_ACTION = 0
uint8 OPEN_ARMS = 1
uint8 POINT_RIGHT = 2
uint8 POINT_LEFT = 3
uint8 NOD = 4
uint8 WAVE = 5
uint8 FOCUS = 6
uint8 REST = 7