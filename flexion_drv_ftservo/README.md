# FTServo_Linux
FEETECH BUS Servo Linux library

# Static library libSCServo.a
- cd lib
- cmake .
- make

# TEST
- cd src
- cmake .
- make
- sudo ./WritePos /dev/ttyUSB0
- /dev/ttyUSB0�����豸ʵ�ʴ���ָ��
- ����������SMS/STS�����WritePosΪ������Ҫ���ݶ���ͺ�ѡ����ʵĲ�������


ros2 topic pub -1 /ftservo/pos flexion_msgs/msg/PositionCmd "{canid: 1, abs: 1, q: 30}"

ros2 topic pub -1 /f1/ftservo/pos flexion_msgs/msg/PositionCmd "{abs: 1, q: 70}"
ros2 topic pub -1 /f1/ftservo/pos flexion_msgs/msg/PositionCmd "{abs: 1, q: 20}"
ros2 topic pub -1 /f1/ftservo/pos flexion_msgs/msg/PositionCmd "{abs: 1, q: 40}"


ros2 topic pub -1 /f1/ftservo/action std_msgs/msg/String "{data: 'nod'}"