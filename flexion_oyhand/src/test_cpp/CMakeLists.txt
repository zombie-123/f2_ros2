cmake_minimum_required(VERSION 3.10)
project(OHandSerialAPI VERSION 1.0.0 LANGUAGES CXX)

# Set C++ standard
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Compiler options
add_compile_options(-Wall -Wextra -Wpedantic)

# Source files
set(SOURCES
    OHandSerialAPI.cpp
    CANInterface.cpp
)

# Header files
set(HEADERS
    constants.h
    OHandSerialAPI.h
    CANInterface.h
)

# Create library
add_library(ohand_serial_api STATIC ${SOURCES} ${HEADERS})

# Include directories
target_include_directories(ohand_serial_api PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# Link pthread for threading support
find_package(Threads REQUIRED)
target_link_libraries(ohand_serial_api PUBLIC Threads::Threads)

# Create executable
add_executable(ohand_main main.cpp)
target_link_libraries(ohand_main ohand_serial_api)

# Installation
install(TARGETS ohand_serial_api ohand_main
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)

install(FILES ${HEADERS}
    DESTINATION include/ohand
)

# Add build type options
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

message(STATUS "Build type: ${CMAKE_BUILD_TYPE}")
message(STATUS "C++ standard: ${CMAKE_CXX_STANDARD}")
message(STATUS "Compiler: ${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}")