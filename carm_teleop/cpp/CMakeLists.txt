cmake_minimum_required(VERSION 3.14)
project(carm_tracking_teleop LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(arm_control_sdk REQUIRED)
find_package(Threads REQUIRED)

# 单臂摇操作两个版本：高层 track_joint 跟随 / 底层透传 MIT 跟随
add_executable(carm_tracking_teleop carm_tracking_teleop.cpp)
add_executable(carm_low_teleop carm_low_teleop.cpp)

foreach(tgt carm_tracking_teleop carm_low_teleop)
    target_include_directories(${tgt} PRIVATE
        ${arm_control_sdk_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}
    )
    target_link_libraries(${tgt} PRIVATE
        ${arm_control_sdk_LIBRARIES}
        Threads::Threads
    )
endforeach()
