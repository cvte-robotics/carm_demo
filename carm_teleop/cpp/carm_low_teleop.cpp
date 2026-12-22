/**
 * @file carm_low_teleop.cpp
 * @author huangyujun@cvte.com
 * @brief 单臂摇操作 low（底层透传 MIT）版本 —— C++ 版
 * @version 1.0
 * @date 2026-11-30
 * @copyright Copyright (c) 2026 CVTE
 *
 * 人拖主臂，从臂用 Low Mode 的 MIT 指令实时跟随主臂的关节角 / 关节速度，
 * 夹爪跟随主臂夹爪位置：
 *   - 主臂：底层 CURRENT 模式，零前馈力矩 + 重力补偿，可被直接拖拽（backdrivable）；
 *   - 从臂：底层 MIT 模式，以主臂实际关节角 / 关节速度为 MIT 目标，配合逐关节
 *     位置刚度 kp 与阻尼 kd 完成跟随；
 *   - 夹爪：从臂用 low_set_end_effector_ctr 按主从限位映射后跟随主臂夹爪位置。
 *
 * 启动前先用高层 move_joint 把主从臂同步到零点，再进入 low_mode，避免进入
 * low_mode 后主从初始偏差导致从臂跳变。
 *
 * 使用 carm::CArmSingleCol 类，最小实现，不含镜像等额外逻辑。
 *
 * 用法:
 *   ./carm_low_teleop -i 10.42.0.102 -s 10.42.0.101
 */
#include <getopt.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "arm_control_sdk/carm_cobot.h"
#include "arm_control_sdk/data_type_def.h"

namespace {

constexpr int kPort = 8090;
constexpr double kGravityComp = 1.0;   // 重力补偿系数（1.0 = 完全补偿）
constexpr double kGripperForce = 1.0;  // 从臂夹爪跟随力（Nm）

// 从臂 6 轴 MIT 跟随增益（>0），逐关节可调；自由度不足时截断、多余补 0
const std::vector<double> kSlaveKp = {80.0, 80.0, 80.0, 50.0, 50.0, 50.0};
const std::vector<double> kSlaveKd = {5.0, 5.0, 5.0, 1.0, 0.2, 0.2};

// 底层运行模式枚举（与 low_set_robot_mode 文档一致）
constexpr int kModeMit = 2;
constexpr int kModeCurrent = 3;
constexpr int kEeffModePos = 4;  // 底层夹爪位置控制模式（与 test_low_sdk 一致）

volatile std::sig_atomic_t g_running = 1;

void signalHandler(int) { g_running = 0; }

void onCarmError(int code, const std::string& msg) {
    g_running = 0;
    if (code == 3001)
        std::cout << "收到警告, msg = " << msg << std::endl;
    else
        std::cout << "收到错误, code = " << code << ", msg = " << msg << std::endl;
}

void printUsage(const char* prog) {
    std::cout << "用法: " << prog << " [选项]\n"
              << "  -i IP  主臂 IP（默认 10.42.0.102）\n"
              << "  -s IP  从臂 IP（默认 10.42.0.101）\n"
              << "  -g NUM 夹爪映射比例，缩放主臂夹爪开合（默认 1.0）\n"
              << "  -f NUM 控制频率（Hz），默认 200\n"
              << "  -h     显示此帮助信息\n";
}

// 把常量增益数组适配到指定自由度（截断或补零）。
std::vector<double> fitDof(const std::vector<double>& values, int dof) {
    std::vector<double> out(dof, 0.0);
    for (int i = 0; i < dof; ++i) out[i] = (i < static_cast<int>(values.size())) ? values[i] : 0.0;
    return out;
}

// 进入底层透传模式：low_mode → 复位 → 伺服使能 → 设置运行模式。
bool lowPrepare(carm::CArmSingleCol& arm, int mode) {
    if (arm.set_low_mode(true) < 1) {
        std::cerr << "  进入 low_mode 失败" << std::endl;
        return false;
    }
    usleep(200000);
    arm.low_reset(20);
    usleep(300000);
    if (arm.low_set_servo_enable(true) < 1) {
        std::cerr << "  伺服使能失败" << std::endl;
        return false;
    }
    usleep(300000);
    carm::RobotLowData low_data;
    arm.low_refresh(low_data);
    if (arm.low_set_robot_mode(mode) < 1) {
        std::cerr << "  设置底层运行模式 " << mode << " 失败" << std::endl;
        return false;
    }
    usleep(200000);
    return true;
}

// 退出底层透传模式：下使能 + 关闭 low_mode + 断开。
void lowCleanup(carm::CArmSingleCol& arm) {
    arm.low_set_servo_enable(false);
    arm.set_low_mode(false);
    arm.disconnect();
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string master_ip = "10.42.0.102";
    std::string slave_ip = "10.42.0.101";
    double gripper_scale = 1.0;
    double frequency = 200.0;

    int c;
    while ((c = getopt(argc, argv, "i:s:g:f:h")) != -1) {
        switch (c) {
        case 'i':
            master_ip = optarg;
            break;
        case 's':
            slave_ip = optarg;
            break;
        case 'g':
            gripper_scale = std::stod(optarg);
            break;
        case 'f':
            frequency = std::stod(optarg);
            break;
        case 'h':
            printUsage(argv[0]);
            return 0;
        default:
            printUsage(argv[0]);
            return 1;
        }
    }

    std::signal(SIGINT, signalHandler);
    std::signal(SIGTERM, signalHandler);

    // 双臂控制器（主从同 IP）时主臂为第二臂 arm_index=1，否则均为 0
    int master_index = (master_ip == slave_ip) ? 1 : 0;

    try {
        std::cout << "连接主臂 " << master_ip << " ..." << std::endl;
        carm::CArmSingleCol master(master_ip, kPort, 3, master_index);
        std::cout << "连接从臂 " << slave_ip << " ..." << std::endl;
        carm::CArmSingleCol slave(slave_ip, kPort, 3, 0);

        if (!master.is_connected() || !slave.is_connected()) {
            std::cerr << "连接失败，请检查 IP" << std::endl;
            return 1;
        }

        // 错误回调：控制器上报错误/警告时停止
        master.register_error_cbk("onCarmError", onCarmError);
        slave.register_error_cbk("onCarmError", onCarmError);

        master.set_low_mode(false);
        slave.set_low_mode(false);

        // 自由度：优先取配置，其次取实际关节角长度，最后回退 6
        int dof = master.get_config().dof;
        if (dof <= 0) dof = static_cast<int>(master.get_joint_pos().size());
        if (dof <= 0) dof = 6;
        std::cout << "主臂自由度 dof=" << dof << std::endl;

        // 夹爪遥操：主从均安装并已使能才跟随夹爪，否则只做关节跟随
        bool use_gripper = master.get_eeff_connect() && slave.get_eeff_connect() &&
                           master.get_eeff_state() == 1 && slave.get_eeff_state() == 1;
        std::cout << "夹爪遥操：" << (use_gripper ? "启用" : "未安装或未使能，仅关节跟随")
                  << "，映射比例=" << gripper_scale << std::endl;

        // 高层复位、上使能，然后用 move_joint 把主从臂同步到零点
        if (master.set_ready() != 1 || slave.set_ready() != 1) {
            std::cerr << "set_ready 失败" << std::endl;
            return 1;
        }
        sleep(1);

        std::vector<double> zero(dof, 0.0);
        std::cout << "主从臂 move_joint 同步到零点 ..." << std::endl;
        if (master.move_joint(zero) < 1 || slave.move_joint(zero) < 1) {
            std::cerr << "同步位置失败" << std::endl;
            return 1;
        }
        sleep(1);

        const std::vector<double> kp = fitDof(kSlaveKp, dof);
        const std::vector<double> kd = fitDof(kSlaveKd, dof);

        std::cout << "主臂进入电流拖动模式 ..." << std::endl;
        if (!lowPrepare(master, kModeCurrent)) {
            lowCleanup(slave);
            return 1;
        }
        std::cout << "从臂进入 MIT 跟随模式 ..." << std::endl;
        if (!lowPrepare(slave, kModeMit)) {
            lowCleanup(master);
            return 1;
        }

        // 从臂夹爪进入位置控制模式，用于跟随主臂夹爪
        if (use_gripper) {
            if (slave.low_set_end_effector_mode(kEeffModePos) < 1) {
                std::cerr << "从臂夹爪设置位置模式失败，仅关节跟随" << std::endl;
                use_gripper = false;
            }
            usleep(200000);
        }

        std::cout << "主臂拖动、从臂跟随中（" << frequency << " Hz）。按 Ctrl+C 退出。"
                  << std::endl;

        carm::RobotLowData mdata, sdata;
        usleep(200000);
        master.low_refresh(mdata);
        slave.low_refresh(sdata);
        usleep(200000);

        auto next = std::chrono::steady_clock::now();
        while (g_running) {
            next += std::chrono::microseconds(static_cast<long long>(1.0e6 / frequency));

            // 1) 主臂电流模式漂浮（零力矩 + 重力补偿），读取其实际关节角 / 速度与夹爪
            master.low_current_command(zero, mdata, 0.0, 0.0, kGravityComp);
            std::vector<double> pos = mdata.joint_pos;
            std::vector<double> vel = mdata.joint_vel;
            if (static_cast<int>(pos.size()) >= dof) {
                pos.resize(dof);
                vel.resize(dof, 0.0);

                // 2) 从臂 MIT 跟随主臂实际关节角 / 速度
                slave.low_mit_command(pos, vel, zero, kp, kd, sdata, 0.0, 0.0, kGravityComp);

                // 3) 从臂夹爪跟随主臂夹爪位置（直接按比例，直接控电机）
                if (use_gripper) {
                    slave.low_set_end_effector_ctr(
                            {gripper_scale * mdata.gripper_pos}, {0.0}, {kGripperForce}, sdata);
                }
            }

            // 4) 定时
            std::this_thread::sleep_until(next);
        }

        std::cout << "\n退出，恢复并断开连接 ..." << std::endl;
        master.release_error_cbk("onCarmError");
        slave.release_error_cbk("onCarmError");
        lowCleanup(master);
        lowCleanup(slave);
    } catch (const std::exception& e) {
        std::cerr << "运行异常: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "已退出。" << std::endl;
    return 0;
}
