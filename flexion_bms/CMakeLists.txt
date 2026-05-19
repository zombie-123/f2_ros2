cmake_minimum_required(VERSION 3.8)
project(flexion_bms)

# 检查编译器
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-psabi)
endif()

# 设置C++标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找依赖包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(can_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

# 查找SocketCAN库
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBSOCKETCAN libsocketcan)

# 包含目录
include_directories(
  include
  ${LIBSOCKETCAN_INCLUDE_DIRS}
  ${yaml-cpp_INCLUDE_DIRS}
)

# 添加可执行文件
add_executable(bms_node
  src/can_protocol_parser.cpp
  src/socketcan_driver.cpp
  src/bms_node.cpp
  src/main.cpp
)

# 链接库
target_link_libraries(bms_node
  ${rclcpp_LIBRARIES}
  ${can_msgs_LIBRARIES}
  ${sensor_msgs_LIBRARIES}
  ${std_msgs_LIBRARIES}
  ${yaml-cpp_LIBRARIES}
  ${LIBSOCKETCAN_LIBRARIES}
  pthread
)

# 安装目标
install(TARGETS bms_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装包含目录
install(DIRECTORY
  include/
  DESTINATION include/
)

# 安装launch文件
install(DIRECTORY
  launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# 安装配置文件
install(DIRECTORY
  config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_target_dependencies(bms_node
        rclcpp
        std_msgs
        geometry_msgs
        can_msgs
        sensor_msgs
        #flexion_msgs
        yaml-cpp
        )

# 导出包含目录
ament_export_include_directories(
  include
)

# 导出依赖
ament_export_dependencies(
  rclcpp
  can_msgs
  sensor_msgs
  std_msgs
  yaml-cpp
)

# 生成ament包
ament_package()