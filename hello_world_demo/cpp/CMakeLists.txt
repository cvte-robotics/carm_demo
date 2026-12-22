cmake_minimum_required(VERSION 3.14)
project(test_find_pkg LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(arm_control_sdk REQUIRED)

# 单臂完整接口示例（交互式命令行）
add_executable(carm_demo carm_demo.cpp)
include_directories(${arm_control_sdk_INCLUDE_DIRS})
target_link_libraries(carm_demo PRIVATE ${arm_control_sdk_LIBRARIES})

# 双臂完整接口示例（交互式命令行）
add_executable(carm_dual_demo carm_dual_demo.cpp)
include_directories(${arm_control_sdk_INCLUDE_DIRS})
target_link_libraries(carm_dual_demo PRIVATE ${arm_control_sdk_LIBRARIES})

# 双臂 Low Mode 底层控制示例
add_executable(dual_low_mode_demo dual_low_mode_demo.cpp)
include_directories(${arm_control_sdk_INCLUDE_DIRS})
target_link_libraries(dual_low_mode_demo PRIVATE ${arm_control_sdk_LIBRARIES})

# 单臂 Low Mode 底层控制示例
add_executable(low_mode_demo low_mode_demo.cpp)
include_directories(${arm_control_sdk_INCLUDE_DIRS})
target_link_libraries(low_mode_demo PRIVATE ${arm_control_sdk_LIBRARIES})
