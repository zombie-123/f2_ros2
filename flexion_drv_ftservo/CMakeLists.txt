cmake_minimum_required(VERSION 3.8)
project(flexion_drv_ftservo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -fPIC)
endif()


set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11 -O3")

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT DEFINED FT_SERVO_LIB_PATH)
    set(FT_SERVO_LIB_PATH ${CMAKE_SOURCE_DIR}/lib)
endif()


# find dependencies
find_package(rclcpp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(flexion_msgs REQUIRED)

add_executable(ftservo_interface
        src/node_drv_ftservo.cpp
        src/main.cpp
        )

target_compile_features(ftservo_interface PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

# 直接链接 .so 文件
target_link_libraries(ftservo_interface
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/libSCServo.a
    yaml-cpp
)

ament_target_dependencies(ftservo_interface
        rclcpp
        ament_index_cpp
        std_msgs
        geometry_msgs
        flexion_msgs
        yaml-cpp
        )

target_include_directories(ftservo_interface
        PUBLIC
        include
        lib
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
        )


# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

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

install(DIRECTORY launch config
 DESTINATION share/${PROJECT_NAME})

install(TARGETS
        ftservo_interface
        DESTINATION lib/${PROJECT_NAME}
        )

ament_package()
