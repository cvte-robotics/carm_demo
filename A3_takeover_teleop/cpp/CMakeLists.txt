cmake_minimum_required(VERSION 3.14)
project(carm_takeover_teleop LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(arm_control_sdk REQUIRED)
find_package(Threads REQUIRED)

# 双臂 / 四臂两个 demo 共用同一套遥操作实现
set(COMMON_SOURCES
    carm_takeover_teleop.cpp
    takeover_demo.cpp
)

add_executable(takeover_dual_demo demo_takeover_dual.cpp ${COMMON_SOURCES})
add_executable(takeover_4arm_demo demo_takeover_4arm.cpp ${COMMON_SOURCES})

foreach(tgt takeover_dual_demo takeover_4arm_demo)
    target_include_directories(${tgt} PRIVATE
        ${arm_control_sdk_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}
    )
    target_link_libraries(${tgt} PRIVATE
        ${arm_control_sdk_LIBRARIES}
        jsoncpp
        Threads::Threads
    )
endforeach()
