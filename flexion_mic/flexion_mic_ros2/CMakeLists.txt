cmake_minimum_required(VERSION 3.8)
project(flexion_mic_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

#list(APPEND CMAKE_PREFIX_PATH /usr/local/include/serial)

include_directories(
  /usr/local/include
  include
)

link_directories(
  lib/arm64
)

#ament_index_register_resource("ros1_bridge_foreign_mapping")
install(DIRECTORY launch config feedback_voice audio file
  DESTINATION share/${PROJECT_NAME})

# find dependencies
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(serial_ros2 REQUIRED)
find_package(flexion_mic_msg REQUIRED)
# find_package(eyou_msgs REQUIRED)
# find_package(ld2_msgs REQUIRED)
find_package(flexion_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

add_library(audio_feedback STATIC
  src/audio/audio_feedback.cpp
)

add_library(audio_controllers STATIC
  src/audio/audio_controller.cpp
)

add_executable(call_recognition src/call_recognition.cpp)
ament_target_dependencies(call_recognition rclcpp std_msgs flexion_mic_msg)

add_executable(command_recognition src/command_recognition.cpp)
ament_target_dependencies(command_recognition 
rclcpp 
rclcpp_action 
std_msgs 
flexion_mic_msg 
# eyou_msgs 
# ld2_msgs 
flexion_msgs
geometry_msgs 
nav2_msgs
)

target_link_libraries(command_recognition audio_feedback audio_controllers)

add_executable(node_feedback src/node_feedback.cpp)
ament_target_dependencies(node_feedback rclcpp std_msgs geometry_msgs)

add_executable(node_mic src/node_mic.cpp src/ros2_service.cpp)
ament_target_dependencies(node_mic rclcpp std_msgs serial_ros2 flexion_mic_msg)
target_link_libraries(node_mic -ljsoncpp)

add_executable(voice_control src/voice_control.cpp)
ament_target_dependencies(voice_control rclcpp std_msgs flexion_mic_msg)
target_link_libraries(voice_control ${catkin_LIBRARIES} offline_record_lib rt dl pthread stdc++ asound)

add_executable(motion_control src/motion_control.cpp)
ament_target_dependencies(motion_control 
rclcpp 
rclcpp_action 
std_msgs 
flexion_mic_msg 
geometry_msgs 
nav_msgs 
# eyou_msgs 
flexion_msgs
tf2_ros 
tf2_geometry_msgs 
nav2_msgs
) 

target_link_libraries(motion_control audio_feedback)

add_executable(arm_action_subscriber src/arm_action_subscriber.cpp)
ament_target_dependencies(arm_action_subscriber 
rclcpp 
rclcpp_action 
std_msgs 
flexion_mic_msg 
# eyou_msgs 
# ld2_msgs 
flexion_msgs
geometry_msgs 
nav2_msgs
)

install(TARGETS
  call_recognition
  command_recognition
  node_feedback
  node_mic
  voice_control
  motion_control
  arm_action_subscriber
  RUNTIME DESTINATION lib/${PROJECT_NAME}    
)

ament_package()
