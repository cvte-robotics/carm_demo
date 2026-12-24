cmake_minimum_required(VERSION 3.14)
project(carm_tracking_demo LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(arm_control_sdk REQUIRED)
find_package(Threads REQUIRED)

# 单臂 / 双臂 Low Mode 关节跟踪（五次多项式轨迹）
add_executable(low_track_joint_demo low_track_joint_demo.cpp)
add_executable(dual_low_track_joint_demo dual_low_track_joint_demo.cpp)

# 单臂 / 双臂 track_pose 位姿跟踪（五次多项式笛卡尔轨迹）
add_executable(track_pose_demo track_pose_demo.cpp)
add_executable(dual_track_pose_demo dual_track_pose_demo.cpp)

# 单臂 / 双臂 track_joint 关节跟踪（五次多项式关节轨迹，高层接口）
add_executable(track_joint_demo track_joint_demo.cpp)
add_executable(dual_track_joint_demo dual_track_joint_demo.cpp)

foreach(tgt
        low_track_joint_demo
        dual_low_track_joint_demo
        track_pose_demo
        dual_track_pose_demo
        track_joint_demo
        dual_track_joint_demo)
    target_include_directories(${tgt} PRIVATE
        ${arm_control_sdk_INCLUDE_DIRS}
        ${CMAKE_CURRENT_SOURCE_DIR}
    )
    target_link_libraries(${tgt} PRIVATE
        ${arm_control_sdk_LIBRARIES}
        Threads::Threads
    )
endforeach()
