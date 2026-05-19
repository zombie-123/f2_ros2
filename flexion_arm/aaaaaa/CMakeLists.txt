cmake_minimum_required(VERSION 3.14)
project(motor_can_control LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 仅支持 Linux（SocketCAN）
if(NOT UNIX OR APPLE)
    message(FATAL_ERROR "This project requires Linux (SocketCAN)")
endif()

# 编译优化
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(
    -O2
    -Wall
    -Wextra
    -Wpedantic
)

# 主目标
add_executable(motor_can_control
    src/motor_can_control.cpp
)

# 链接数学库和线程库
target_link_libraries(motor_can_control
    PRIVATE
    m
    pthread
)

# 安装目标（可选）
install(TARGETS motor_can_control
    RUNTIME DESTINATION bin
)