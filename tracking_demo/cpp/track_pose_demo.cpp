/**
 * @file track_pose_demo.cpp
 * @brief 单臂位姿跟踪（track_pose）示例（五次多项式笛卡尔轨迹，高频下发）
 *
 * 用五次多项式生成一条笛卡尔空间位姿轨迹：起始位姿为 move_joint 回零后的当前
 * 法兰位姿，目标位姿在此基础上平移 (--dx, --dy, --dz)（默认 +Z 0.10m），姿态保持
 * 不变。随后以固定周期高频调用 track_pose 完成位姿跟踪，演示高层「实时跟随位姿」接口。
 *
 * 流程：
 *   连接 -> set_ready -> move_joint 回到轨迹起点 -> 读取起始位姿 -> 生成五次轨迹
 *   -> 设置控制模式 -> 高频 track_pose 跟踪 -> 停止并恢复位置模式。
 *
 * 控制模式通过 --mode 选择：
 *   pos : 位置模式（set_control_mode 1）
 *   mit : MIT 模式（set_control_mode 2，并设置运动参数 kp/kd）
 *
 * 用法:
 *   ./track_pose_demo --ip 10.42.0.101 --mode mit --run
 */
#include <getopt.h>
#include <unistd.h>

#include <array>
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
constexpr int kModePosition = 1;
constexpr int kModeMit = 2;

// MIT 增益（A 系列 6 轴，与 track_joint 一致）。
const std::vector<double> kMitKp = {80.0, 80.0, 80.0, 50.0, 50.0, 50.0};
const std::vector<double> kMitKd = {5.0, 5.0, 5.0, 1.0, 0.2, 0.2};

volatile std::sig_atomic_t g_stop = 0;
void signal_handler(int) { g_stop = 1; }

struct Options {
    std::string ip = "10.42.0.101";
    int port = kDefaultPort;
    std::string mode = "mit";  ///< pos | mit
    int rounds = 1;
    double duration = 3.0;
    double period_ms = 10.0;  ///< 高层 track 命令周期，10ms = 100Hz
    double dx = 0.0;          ///< 目标位姿相对起点的平移量(m)
    double dy = 0.0;
    double dz = 0.10;
    bool run = false;
};

void print_usage(const char* prog) {
    std::cout << "用法: " << prog << " [选项]\n"
              << "  -i, --ip IP        控制器 IP（默认 10.42.0.101）\n"
              << "  -p, --port PORT    控制器端口（默认 8090）\n"
              << "  -m, --mode MODE    控制模式：pos | mit（默认 mit）\n"
              << "  -r, --rounds N     来回次数（默认 1）\n"
              << "  -d, --duration S   单程运动时长，秒（默认 3.0）\n"
              << "  -t, --period-ms MS 控制周期，毫秒（默认 10，即 100Hz）\n"
              << "  -x, --dx M         目标相对起点 X 平移，米（默认 0）\n"
              << "  -y, --dy M         目标相对起点 Y 平移，米（默认 0）\n"
              << "  -z, --dz M         目标相对起点 Z 平移，米（默认 0.10）\n"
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
                                        {"dx", required_argument, nullptr, 'x'},
                                        {"dy", required_argument, nullptr, 'y'},
                                        {"dz", required_argument, nullptr, 'z'},
                                        {"run", no_argument, nullptr, 1000},
                                        {"help", no_argument, nullptr, 'h'},
                                        {nullptr, 0, nullptr, 0}};
    int c;
    while ((c = getopt_long(argc, argv, "i:p:m:r:d:t:x:y:z:h", long_opts, nullptr)) != -1) {
        switch (c) {
        case 'i': opt.ip = optarg; break;
        case 'p': opt.port = std::stoi(optarg); break;
        case 'm': opt.mode = optarg; break;
        case 'r': opt.rounds = std::stoi(optarg); break;
        case 'd': opt.duration = std::stod(optarg); break;
        case 't': opt.period_ms = std::stod(optarg); break;
        case 'x': opt.dx = std::stod(optarg); break;
        case 'y': opt.dy = std::stod(optarg); break;
        case 'z': opt.dz = std::stod(optarg); break;
        case 1000: opt.run = true; break;
        case 'h': print_usage(argv[0]); exit(0);
        default: print_usage(argv[0]); exit(1);
        }
    }
    return opt;
}

}  // namespace

int main(int argc, char* argv[]) {
    const Options opt = parse_options(argc, argv);
    if (!opt.run) {
        std::cerr << "错误：完成现场安全检查后必须显式传入 --run\n";
        print_usage(argv[0]);
        return 2;
    }
    if (opt.mode != "pos" && opt.mode != "mit") {
        std::cerr << "错误：--mode 仅支持 pos 或 mit\n";
        return 2;
    }

    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);

    try {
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
        const std::vector<double> zero(static_cast<std::size_t>(dof), 0.0);

        // 检测是否安装且已使能夹爪：有则同步做夹爪开合，否则只控机械臂。
        const carm::EndEffectorConfig eeff_cfg = arm.get_eeff_config();
        const bool use_gripper = arm.get_eeff_connect() && arm.get_eeff_state() == 1;
        // 夹爪目标：闭合取上限位(limit)，张开取 0；示例让夹爪从 limit 走到 0。
        const double gripper_close =
                eeff_cfg.limit_upper.empty() ? 1.5 : eeff_cfg.limit_upper.front();
        const double gripper_open = 0.0;
        std::cout << "夹爪：" << (use_gripper ? "已安装并已使能" : "未安装或未使能，仅位姿跟踪")
                  << "\n";

        // 测试开始前必须用 move_joint 回到轨迹起点（关节零位）。
        std::cout << "move_joint 回到轨迹起点（关节零位）...\n";
        if (arm.move_joint(zero) < 1) {
            std::cerr << "move_joint 回到起点失败。\n";
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 读取当前法兰位姿作为轨迹起点，姿态在跟踪过程中保持不变。
        const std::array<double, 7> start_pose = arm.get_cart_pose();
        const std::vector<double> start_pos{start_pose[0], start_pose[1], start_pose[2]};
        const std::vector<double> goal_pos{start_pose[0] + opt.dx,
                                           start_pose[1] + opt.dy,
                                           start_pose[2] + opt.dz};
        std::cout << "起始位姿 (x,y,z)=(" << start_pos[0] << ", " << start_pos[1] << ", "
                  << start_pos[2] << ")\n";
        std::cout << "目标位姿 (x,y,z)=(" << goal_pos[0] << ", " << goal_pos[1] << ", "
                  << goal_pos[2] << ")\n";

        // 生成位置上的五次多项式路径（rounds 个来回），姿态四元数保持不变。
        const double period_s = opt.period_ms / 1000.0;
        const auto path = traj::build_path(start_pos, goal_pos, opt.duration, period_s, opt.rounds);
        // 单段(start->goal)点数，用于计算夹爪目标（每段在 limit<->0 之间往返）。
        const int seg_len = static_cast<int>(path.size()) / (2 * opt.rounds);
        std::cout << "轨迹点数=" << path.size() << "，控制周期=" << opt.period_ms << "ms，模式="
                  << opt.mode << "\n";

        // 设置控制模式；MIT 模式下额外设置运动参数 kp/kd。
        const int mode = (opt.mode == "pos") ? kModePosition : kModeMit;
        if (arm.set_control_mode(mode) < 1) {
            std::cerr << "设置控制模式失败。\n";
            return 1;
        }
        if (mode == kModeMit) {
            std::vector<double> out_kp, out_kd;
            arm.set_motion_params(kMitKp, kMitKd, out_kp, out_kd);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // 高频 track_pose：把轨迹点位置 + 固定四元数拼成 7 维位姿后下发。
        const auto tick = std::chrono::microseconds(static_cast<long long>(period_s * 1e6));
        auto next = Clock::now();
        std::cout << "开始高频位姿跟踪（Ctrl+C 提前结束）...\n";
        for (std::size_t i = 0; i < path.size(); ++i) {
            if (g_stop) break;
            const auto& p = path[i];
            const std::array<double, 7> pose{p.pos[0], p.pos[1], p.pos[2],
                                             start_pose[3], start_pose[4], start_pose[5],
                                             start_pose[6]};
            // 有夹爪则随轨迹同步开合（eeff_pos 为夹爪两指间隔），否则不更新夹爪(-1)。
            const double eeff_pos = use_gripper
                                            ? traj::gripper_target(static_cast<int>(i),
                                                                   seg_len,
                                                                   gripper_close,
                                                                   gripper_open)
                                            : -1.0;
            if (arm.track_pose(pose, eeff_pos) < 1) {
                std::cerr << "track_pose 下发失败，停止。\n";
                break;
            }
            next += tick;
            std::this_thread::sleep_until(next);
        }

        // 停止跟踪并恢复位置模式后断开。
        arm.task_stop();
        arm.set_control_mode(kModePosition);
        arm.disconnect();
    } catch (const std::exception& e) {
        std::cerr << "运行异常: " << e.what() << "\n";
        return 1;
    }

    std::cout << "示例执行完成。\n";
    return 0;
}
