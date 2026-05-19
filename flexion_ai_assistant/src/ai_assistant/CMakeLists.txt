cmake_minimum_required(VERSION 3.8)
project(ai_assistant)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# 添加cJSON子目录
find_package(PkgConfig REQUIRED)
find_package(WEBSOCKETPP REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(yaml-cpp REQUIRED)


pkg_check_modules(PORTAUDIO REQUIRED portaudio-2.0)
pkg_check_modules(OPUS REQUIRED opus)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

# pkg_check_modules(SPEEXDSP REQUIRED speexdsp)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/src/third_party/snowboy)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/src/third_party/serial)


include_directories(
  include
  ${CMAKE_CURRENT_SOURCE_DIR}/src/third_party/serial/include
)

add_library(applications STATIC
  src/application.cc
  src/device_state_machine.cc
  src/esp_log.cpp
  src/event_group.cc
  src/mcp_server.cc


  src/protocols/protocol.cc
  src/protocols/websocket_protocol.cc
  src/protocols/websocket.cpp


  src/audio/audio_codec.cc
  src/audio/audio_service.cc
  src/audio/volume_controller.cc

  src/audio/codecs/common_audio_codec.cc
  src/audio/processors/no_audio_processor.cc
  src/audio/wake_words/custom_wake_word.cc
  src/audio/wake_words/kdxf_wake_word.cc

  src/audio/kdxf_serial/kdxf_mic.cpp
  
  src/cJSON.c
  src/cJSON_Utils.c
)

target_include_directories(applications PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include

  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${CMAKE_CURRENT_SOURCE_DIR}/src/audio
  ${CMAKE_CURRENT_SOURCE_DIR}/src/audio/codecs
  ${CMAKE_CURRENT_SOURCE_DIR}/src/audio/processors
  ${CMAKE_CURRENT_SOURCE_DIR}/src/audio/kdxf_serial
  ${CMAKE_CURRENT_SOURCE_DIR}/src/protocols

  ${CMAKE_CURRENT_SOURCE_DIR}/src/third_party/serial/include


  ${WEBSOCKETPP_INCLUDE_DIRS}
  ${PORTAUDIO_INCLUDE_DIRS}
  ${OPUS_INCLUDE_DIRS}
  ${OpenSSL_INCLUDE_DIR}
  ${JSONCPP_INCLUDE_DIRS}
  # ${SPEEXDSP_INCLUDE_DIRS}
)
target_link_libraries(applications
  ${WEBSOCKETPP_LIBRARIES}
  ${PORTAUDIO_LIBRARIES}
  ${OPUS_LIBRARIES}
  OpenSSL::SSL
  OpenSSL::Crypto

  snowboy-detect-c-wrapper

  my_serial
  ${JSONCPP_LIBRARIES}
  # ${SPEEXDSP_LIBRARIES}

  yaml-cpp
)

add_executable(ai_node 
src/ai_node.cpp
)
target_include_directories(ai_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(ai_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

target_link_libraries(ai_node 
applications
)


install(TARGETS ai_node
  DESTINATION lib/${PROJECT_NAME})

# 安装资源文件
install(DIRECTORY 
    ${CMAKE_CURRENT_SOURCE_DIR}/src/third_party/snowboy/resources/
    DESTINATION share/${PROJECT_NAME}/resources
)

install(DIRECTORY 
    ${CMAKE_CURRENT_SOURCE_DIR}/src/third_party/audio/
    DESTINATION share/${PROJECT_NAME}/audio
)

install(DIRECTORY 
    ${CMAKE_CURRENT_SOURCE_DIR}/config/
    DESTINATION share/${PROJECT_NAME}/config
)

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
