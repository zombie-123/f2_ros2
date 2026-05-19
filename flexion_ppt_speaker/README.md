sudo apt update
sudo apt install nlohmann-json3-dev

sudo apt install libyaml-cpp-dev  # YAML解析库


g++ -std=c++11 -o  uart_test uart_test.cpp 

sudo apt-get install libjpeg-dev


485串口设备/dev/ttyUSB0
摄像头/dev/ttyACM1
语音交互/dev/ttyACM0
显示屏 /dev/ttyCH343USB0



/usr/bin/ld: skipping incompatible /home/wheeltec/f1_ros2/flexion_ai_camera/src/thirdparty/json/install_dir/lib/libjson-c.a when searching for -ljson-c
/usr/bin/ld: /usr/lib/gcc/aarch64-linux-gnu/9/../../../aarch64-linux-gnu/Scrt1.o: in function `_start':
(.text+0x18): undefined reference to `main'
/usr/bin/ld: (.text+0x1c): undefined reference to `main'
collect2: error: ld returned 1 exit status
make[2]: *** [CMakeFiles/node_ai_camera.dir/build.make:267: ../bin/node_ai_camera] Error 1
make[1]: *** [CMakeFiles/Makefile2:78: CMakeFiles/node_ai_camera.dir/all] Error 2
make: *** [Makefile:141: all] Error 2
解决方案：
Get aarch64 compatible libraries:
# Install system json-c library for aarch64
sudo apt-get update
sudo apt-get install libjson-c-dev

# Then modify your CMakeLists.txt to use system library instead of bundled one
Or rebuild the bundled libraries for aarch64:

# Rebuild json-c for aarch64
cd /home/wheeltec/f1_ros2/flexion_ai_camera/src/thirdparty/json
mkdir -p build && cd build
cmake .. -DCMAKE_INSTALL_PREFIX=../install_dir
make && make install


#让摄像头设备名称保持固定为t1_ai_camera：
#创建udev规则文件
#sudo nano /etc/udev/rules.d/t1-devices.rules

在文件末尾新增一行：
KERNEL=="ttyACM*", ATTRS{idVendor}=="1d6b", ATTRS{idProduct}=="0002", GROUP:="dialout", SYMLINK+="t1_ai_camera"
然后保存

#sudo udevadm control --reload-rules
#sudo udevadm trigger



colcon build --cmake-args -DDEVICE=arm64



colcon build --cmake-args -DROBOT_TYPE=F1
colcon build --cmake-args -DROBOT_TYPE=F2


ros2 topic pub -1 /f2/agv/state flexion_msgs/msg/AgvState "{type: 1, is_success: 1, nav_node: 'A点'}"