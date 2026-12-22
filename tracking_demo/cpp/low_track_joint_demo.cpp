/**
 * @file low_track_joint_demo.cpp
 * @brief 单臂 Low Mode 关节跟踪示例（五次多项式轨迹，高频下发）
 *
 * 用五次多项式（端点速度/加速度为零）生成一条关节空间轨迹，起始点为关节零位，
 * 目标点为 low_mode_demo 的 kMotionTarget（[1.0, 1.5, -1.5, 1.0, -1.0, 1.0]），
 * 在 Low Mode 下以固定周期高频下发 PV / MIT 指令完成关节跟踪，模拟需要高频
 * 跟踪的路径（如视觉伺服、遥操作回放等场景）。
 *
 * 流程：
 *   连接 -> set_ready -> move_joint 回到轨迹起点 -> 进入 Low Mode -> 复位/使能
 *   -> 按所选控制模式高频跟踪轨迹 -> 退出 Low Mode -> 急停。
 *
 * 控制模式通过 --mode 选择：
 *   pv  : 底层 PV 位置/速度控制（low_pv_command）
 *   mit : 底层 MIT 位置/速度/力矩控制（low_mit_command，带重力补偿）
 *
 * 用法:
 *   ./low_track_joint_demo --ip 10.42.0.101 --mode mit --run
 */
#include <getopt.h>
#include <unistd.h>

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "arm_control_sdk/carm_cobot.h"
#include "quintic_traj.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr int kDefaultPort = 8090;
constexpr int kModePv = 1;   ///< 底层 PV 模式
constexpr int kModeMit = 2;  ///< 底层 MIT 模式
constexpr int kEeffPfMode = 4;      ///< 末端执行器 PF 模式（夹爪正常控制）
constexpr double kGripperTau = 2.0; ///< 夹爪力矩(Nm)

// 轨迹目标关节角：与 hello_world_demo/low_mode_demo.cpp 的 kMotionTarget 一致（A 系列 6 轴）。
const std::vector<double> kMotionTarget = {1.0, 1.5, -1.5, 1.0, -1.0, 1.0};
// MIT 位置增益(kp, Nm/rad)与阻尼(kd, Nm*s/rad)，逐关节可调。
const std::vector<double> kMitKp = {80.0, 80.0, 80.0, 50.0, 50.0, 50.0};
const std::vector<double> kMitKd = {5.0, 5.0, 5.0, 1.0, 1.0, 1.0};

volatile std::sig_atomic_t g_stop = 0;

void signal_handler(int) { g_stop = 1; }

struct Options {
    std::string ip = "10.42.0.101";
    int port = kDefaultPort;
    std::string mode = "mit";  ///< pv | mit
    int rounds = 1;            ///< 来回次数
    double duration = 3.0;     ///< 单程运动时长(s)
    double period_ms = 10.0;    ///< 控制周期(ms)，10ms = 100Hz 高频下发
    bool run = false;          ///< 需显式 --run 确认已做现场安全检查
};

void print_usage(const char* prog) {
    std::cout << "用法: " << prog << " [选项]\n"
              << "  -i, --ip IP        控制器 IP（默认 10.42.0.101）\n"
              << "  -p, --port PORT    控制器端口（默认 8090）\n"
              << "  -m, --mode MODE    控制模式：pv | mit（默认 mit）\n"
              << "  -r, --rounds N     来回次数（默认 1）\n"
              << "  -d, --duration S   单程运动时长，秒（默认 3.0）\n"
              << "  -t, --period-ms MS 控制周期，毫秒（默认 10，即 100Hz）\n"
              << "      --run          确认完成现场安全检查并允许机械臂运动\n"
              << "  -h, --help         显示帮助\n";
}

Options parse_options(int argc, char* argv[]) {
    Options opt;
    static struct option long_opts[] = {{"ip", required_argument, nullptr, 'i'},
                                        {"port", required_argument, nullptr, 'p'},
                                        {"mode", required_argument, nullptr, 'm'},
                                        {"rounds", required_argument, nullptr, 'r'},
                                        {"duration", required_argument, nullptr, 'd'},
                                        {"period-ms", required_argument, nullptr, 't'},
                                        {"run", no_argument, nullptr, 1000},
                                        {"help", no_argument, nullptr, 'h'},
                                        {nullptr, 0, nullptr, 0}};
    int c;
    while ((c = getopt_long(argc, argv, "i:p:m:r:d:t:h", long_opts, nullptr)) != -1) {
        switch (c) {
        case 'i': opt.ip = optarg; break;
        case 'p': opt.port = std::stoi(optarg); break;
        case 'm': opt.mode = optarg; break;
        case 'r': opt.rounds = std::stoi(optarg); break;
        case 'd': opt.duration = std::stod(optarg); break;
        case 't': opt.period_ms = std::stod(optarg); break;
        case 1000: opt.run = true; break;
        case 'h': print_usage(argv[0]); exit(0);
        default: print_usage(argv[0]); exit(1);
        }
    }
    return opt;
}

// 将固定长度的关节角数组裁剪/补零到实际自由度。
std::vector<double> fit(const std::vector<double>& vec, int dof) {
    std::vector<double> out(static_cast<std::size_t>(dof), 0.0);
    for (int i = 0; i < dof && i < static_cast<int>(vec.size()); ++i) out[i] = vec[i];
    return out;
}

// 退出 Low Mode 并急停（急停是非 low 接口，必须先退出 Low Mode）。
void emergency_exit(carm::CArmSingleCol& arm) {
    arm.set_low_mode(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    arm.emergency_stop();
}

}  // namespace

int main(int argc, char* argv[]) {
    const Options opt = parse_options(argc, argv);
    if (!opt.run) {
        std::cerr << "错误：完成现场安全检查后必须显式传入 --run\n";
        print_usage(argv[0]);
        return 2;
    }
    if (opt.mode != "pv" && opt.mode != "mit") {
        std::cerr << "错误：--mode 仅支持 pv 或 mit\n";
        return 2;
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    try {
        // 1. 连接并复位使能（set_ready = 清错 + 上使能 + 控制模式 0）。
        carm::CArmSingleCol arm(opt.ip, opt.port, 1);
        if (!arm.is_connected() && arm.connect(opt.ip, opt.port, 1) < 1) {
            std::cerr << "连接失败。\n";
            return 1;
        }
        if (arm.set_ready() < 1) {
            std::cerr << "set_ready 失败。\n";
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        const int dof = arm.get_config().dof > 0 ? arm.get_config().dof : 6;
        const std::vector<double> start(static_cast<std::size_t>(dof), 0.0);
        const std::vector<double> target = fit(kMotionTarget, dof);
        const std::vector<double> kp = fit(kMitKp, dof);
        const std::vector<double> kd = fit(kMitKd, dof);

        // 检测是否安装且已使能夹爪：有则同步做夹爪开合，否则只控机械臂。
        const carm::EndEffectorConfig eeff_cfg = arm.get_eeff_config();
        const bool use_gripper = arm.get_eeff_connect() && arm.get_eeff_state() == 1;
        // 夹爪目标：闭合取上限位(limit)，张开取 0；示例让夹爪从 limit 走到 0。
        const double gripper_close =
                eeff_cfg.limit_upper.empty() ? 1.5 : eeff_cfg.limit_upper.front();
        const double gripper_open = 0.0;
        std::cout << "夹爪：" << (use_gripper ? "已安装并已使能" : "未安装或未使能，仅关节跟踪")
                  << "\n";

        // 2. 测试开始前必须用 move_joint 回到测试路径的起始点（关节零位）。
        std::cout << "move_joint 回到轨迹起点（关节零位）...\n";
        if (arm.move_joint(start) < 1) {
            std::cerr << "move_joint 回到起点失败。\n";
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 3. 生成五次多项式跟踪路径（rounds 个来回）。
        const double period_s = opt.period_ms / 1000.0;
        const auto path = traj::build_path(start, target, opt.duration, period_s, opt.rounds);
        // 单段(start->goal)点数，用于计算夹爪目标（每段在 limit<->0 之间往返）。
        const int seg_len = static_cast<int>(path.size()) / (2 * opt.rounds);
        std::cout << "轨迹点数=" << path.size() << "，控制周期=" << opt.period_ms << "ms，模式="
                  << opt.mode << "\n";

        // 4. 进入 Low Mode：复位 -> 使能 -> 切模式。
        if (arm.set_low_mode(true) < 1) return (emergency_exit(arm), 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (arm.low_reset(20) < 1) return (emergency_exit(arm), 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        if (arm.low_set_servo_enable(true) < 1) return (emergency_exit(arm), 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const int robot_mode = (opt.mode == "pv") ? kModePv : kModeMit;
        if (arm.low_set_robot_mode(robot_mode) < 1) return (emergency_exit(arm), 1);
        // 有夹爪则设置末端执行器为 PF 模式（正常位置控制）。
        if (use_gripper && arm.low_set_end_effector_mode(kEeffPfMode) < 1)
            return (emergency_exit(arm), 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // 5. 高频下发轨迹：PV 直接下发位置/速度；MIT 额外带 kp/kd 与重力补偿。
        carm::RobotLowData state;
        const auto tick = std::chrono::microseconds(static_cast<long long>(period_s * 1e6));
        auto next = Clock::now();
        std::cout << "开始高频关节跟踪（Ctrl+C 提前结束）...\n";
        for (std::size_t i = 0; i < path.size(); ++i) {
            if (g_stop) break;
            const auto& p = path[i];
            int ret = (opt.mode == "pv")
                              ? arm.low_pv_command(p.pos, p.vel, state)
                              : arm.low_mit_command(p.pos,
                                                    p.vel,
                                                    std::vector<double>(dof, 0.0),
                                                    kp,
                                                    kd,
                                                    state,
                                                    0.0,
                                                    0.0,
                                                    1.0,
                                                    0.0);
            if (ret < 1) {
                std::cerr << "指令下发失败，停止。\n";
                break;
            }
            // 有夹爪则同步下发夹爪目标：每个来回从 limit(闭合) 走到 0(张开)。
            if (use_gripper) {
                const double grip = traj::gripper_target(
                        static_cast<int>(i), seg_len, gripper_close, gripper_open);
                if (arm.low_set_end_effector_ctr({grip}, {0.0}, {kGripperTau}, state) < 1) {
                    std::cerr << "夹爪指令下发失败，停止。\n";
                    break;
                }
            }
            next += tick;
            std::this_thread::sleep_until(next);
        }

        // 6. 退出 Low Mode 并急停（全程不下使能，机械臂无抱闸）。
        emergency_exit(arm);
        arm.disconnect();
    } catch (const std::exception& e) {
        std::cerr << "运行异常: " << e.what() << "\n";
        return 1;
    }

    std::cout << "示例执行完成。\n";
    return 0;
}
