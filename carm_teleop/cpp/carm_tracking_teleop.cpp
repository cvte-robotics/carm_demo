/**
 * @file carm_tracking_teleop.cpp
 * @author huangyujun@cvte.com
 * @brief 单臂摇操作 tracking（跟随）版本 —— 高层 track_joint，C++ 版（回调驱动）
 * @version 1.0
 * @date 2026-11-30
 * @copyright Copyright (c) 2026 CVTE
 *
 * 人拖主臂，从臂用高层的 track_joint 实时跟随主臂关节角与夹爪：
 *   - 主臂：控制模式 3（关节拖动），关节与夹爪均可被操作者直接拖拽；
 *   - 从臂：控制模式 2（MIT），周期性下发 track_joint 跟随主臂实际关节角，
 *     夹爪按主从限位映射后一并跟随。
 *
 * 发送函数（track_joint）注册到主臂关节角更新回调里，由状态更新驱动，不再轮询。
 *
 * 使用 carm::CArmSingleCol 类，最小实现，不含镜像 / 轨迹对齐等额外逻辑。
 *
 * 用法:
 *   ./carm_tracking_teleop -i 10.42.0.102 -s 10.42.0.101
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

// 控制模式枚举（与 set_control_mode 文档一致）
constexpr int kModePosition = 1;
constexpr int kModeMit = 2;
constexpr int kModeDrag = 3;
constexpr double GRIPPER_FORCE = 20.0;  //从臂夹爪跟随力（N）
// 从臂 6 轴 MIT 跟随增益（>0），逐关节可调；自由度不足时截断、多余补 0
const std::vector<double> kSlaveKp = {80.0, 80.0, 80.0, 50.0, 50.0, 50.0};
const std::vector<double> kSlaveKd = {5.0, 5.0, 5.0, 1.0, 0.2, 0.2};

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
              << "  -h     显示此帮助信息\n";
}

}  // namespace

int main(int argc, char* argv[]) {
    std::string master_ip = "10.42.0.102";
    std::string slave_ip = "10.42.0.101";
    double gripper_scale = 1.0;

    int c;
    while ((c = getopt(argc, argv, "i:s:g:h")) != -1) {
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

        // 复位并上使能（set_ready = 清错 + 上使能 + 控制模式 0）
        if (master.set_ready() != 1 || slave.set_ready() != 1) {
            std::cerr << "set_ready 失败" << std::endl;
            return 1;
        }
        sleep(1);

        // 自由度：优先取配置，其次取实际关节角长度，最后回退 6
        int dof = master.get_config().dof;
        if (dof <= 0) dof = static_cast<int>(master.get_joint_pos().size());
        if (dof <= 0) dof = 6;
        std::cout << "主臂自由度 dof=" << dof << std::endl;

        // 用 move_joint 把主从臂同步到零点
        std::vector<double> zero(dof, 0.0);
        std::cout << "主从臂 move_joint 同步到零点 ..." << std::endl;
        if (master.move_joint(zero) < 1 || slave.move_joint(zero) < 1) {
            std::cerr << "同步位置失败" << std::endl;
            return 1;
        }
        sleep(1);

        // 夹爪遥操：主从均安装并已使能才跟随夹爪，否则只做关节跟随
        const carm::EndEffectorConfig slave_eeff = slave.get_eeff_config();
        const bool use_gripper = master.get_eeff_connect() && slave.get_eeff_connect() &&
                                 master.get_eeff_state() == 1 && slave.get_eeff_state() == 1;
        std::cout << "夹爪遥操：" << (use_gripper ? "启用" : "未安装或未使能，仅关节跟随")
                  << "，映射比例=" << gripper_scale << std::endl;

        // 主臂拖动模式，从臂 MIT 跟随模式
        if (master.set_control_mode(kModeDrag) != 1 || slave.set_control_mode(kModeMit) != 1) {
            std::cerr << "设置控制模式失败" << std::endl;
            return 1;
        }

        // 主臂夹爪位置缓存（eeff 回调更新，与关节回调同源、同一状态线程串行派发）
        std::vector<double> latest_eeff;
        if (use_gripper) {
            master.set_gripper(0.0, GRIPPER_FORCE);
            slave.set_gripper(0.0, GRIPPER_FORCE);
        }

        // 把发送函数注册到更新回调里
        if (use_gripper) {
            master.register_eeff_cbk(
                    [&](double,
                        std::vector<double> eeff_pos,
                        std::vector<double>,
                        std::vector<double>) { latest_eeff = std::move(eeff_pos); });
        }

        std::vector<double> out_kp, out_kd;
        slave.set_motion_params(kSlaveKp, kSlaveKd, out_kp, out_kd);

        master.register_joint_cbk([&](double,
                                      std::vector<double> joint_pos,
                                      std::vector<double>,
                                      std::vector<double>) {
            if (joint_pos.empty()) return;
            double eeff_pos = -1.0;
            if (use_gripper && !latest_eeff.empty()) {
                eeff_pos = gripper_scale * latest_eeff.front();
                if (!slave_eeff.limit_lower.empty())
                    eeff_pos = std::max(eeff_pos, slave_eeff.limit_lower.front());
                if (!slave_eeff.limit_upper.empty())
                    eeff_pos = std::min(eeff_pos, slave_eeff.limit_upper.front());
            }
            slave.track_joint(joint_pos, eeff_pos);
        });

        std::cout << "主臂拖动、从臂跟随中（回调驱动）。按 Ctrl+C 退出。" << std::endl;
        while (g_running) std::this_thread::sleep_for(std::chrono::milliseconds(100));

        std::cout << "\n退出，恢复位置模式并断开连接 ..." << std::endl;
        master.release_joint_cbk();
        if (use_gripper) master.release_eeff_cbk();
        master.release_error_cbk("onCarmError");
        slave.release_error_cbk("onCarmError");
        slave.task_stop();
        master.task_stop();
        slave.set_control_mode(kModePosition);
        master.set_control_mode(kModePosition);
        slave.disconnect();
        master.disconnect();
    } catch (const std::exception& e) {
        std::cerr << "运行异常: " << e.what() << std::endl;
        return 1;
    }

    std::cout << "已退出。" << std::endl;
    return 0;
}
