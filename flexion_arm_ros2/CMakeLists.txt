cmake_minimum_required(VERSION 3.8)
project(flexion_arm_ros2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

find_package(rclcpp REQUIRED)
# find_package(std_msgs REQUIRED)
# find_package(geometry_msgs REQUIRED)
find_package(flexion_msgs REQUIRED)

find_package(OpenArmCAN REQUIRED)

add_executable(ros2_demo_node src/ros2_demo_node.cpp)
add_executable(demo_arm src/demo_arm.cpp)
add_executable(arm_contorl src/arm_contorl.cpp)

target_link_libraries(ros2_demo_node
  OpenArmCAN::openarm_can
)

target_link_libraries(demo_arm
  OpenArmCAN::openarm_can
)

target_link_libraries(arm_contorl
  OpenArmCAN::openarm_can
)

ament_target_dependencies(ros2_demo_node
  rclcpp
  # std_msgs
  # geometry_msgs
  flexion_msgs
)

target_include_directories(ros2_demo_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(ros2_demo_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_features(demo_arm PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
target_compile_features(arm_contorl PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17



install(TARGETS ros2_demo_node
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS demo_arm
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS arm_contorl
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
