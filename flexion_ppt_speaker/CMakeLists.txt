cmake_minimum_required(VERSION 3.10.2)
project(flexion_ppt_speaker)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_BUILD_TYPE Debug)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 14)

if(NOT DEVICE)
    message(STATUS "No device type specified, defaulting to X86_64")
    string(TOLOWER "X86_64" DEVICE)
else()
    string(TOLOWER ${DEVICE} DEVICE)
endif()

if(ROBOT_TYPE STREQUAL "F1")
    add_definitions(-DROBOT_F1)
elseif(ROBOT_TYPE STREQUAL "F2")
    add_definitions(-DROBOT_F2)
else()
    message(FATAL_ERROR "Please specify ROBOT_TYPE: F1 or T1")
endif()

set( EXECUTABLE_OUTPUT_PATH ${CMAKE_SOURCE_DIR}/build/bin )
set( LIBRARY_OUTPUT_PATH ${CMAKE_SOURCE_DIR}/build/lib )

set(THIRDPARTY_DIR ${CMAKE_SOURCE_DIR}/src/thirdparty)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(flexion_msgs REQUIRED)

find_library(YAML_CPP_LIBRARY 
    NAMES yaml-cpp
    #PATHS /usr/lib/x86_64-linux-gnu
    PATHS /usr/lib/aarch64-linux-gnu
    NO_DEFAULT_PATH
)

pkg_check_modules(JSON_C REQUIRED json-c)

include_directories(../include)
include_directories(./include)
include_directories(./src/utils)


link_directories(
  #lib/x64
  lib/arm64
)
aux_source_directory(./src SRC_LIST)
aux_source_directory(./src/utils UTILS_LIST)

string(TIMESTAMP BUILD_TIME "%Y%m%d")
message(STATUS "build time:${BUILD_TIME}")

add_executable(node_ppt_speaker ${UTILS_LIST} ${SRC_LIST})
target_include_directories(node_ppt_speaker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(node_ppt_speaker PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  node_ppt_speaker
  rclcpp
  flexion_msgs
  std_msgs ${YAML_CPP_LIBRARIES} JSON_C
)

if(YAML_CPP_LIBRARY)
    target_link_libraries(node_ppt_speaker ${3rd_libs} ${YAML_CPP_LIBRARY} msc rt dl pthread stdc++ z)
else()
    message(FATAL_ERROR "yaml-cpp not found in system directories")
endif()


install(TARGETS node_ppt_speaker
  DESTINATION share/${PROJECT_NAME})
install(TARGETS node_ppt_speaker
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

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
