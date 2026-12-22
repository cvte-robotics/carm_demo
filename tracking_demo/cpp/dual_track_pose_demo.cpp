/**
 * @file dual_track_pose_demo.cpp
 * @brief 双臂位姿跟踪（track_left/right_pose）示例（五次多项式笛卡尔轨迹，高频下发）
 *
 * 在单臂 track_pose_demo 基础上扩展为双臂版本：左右臂各自以 move_joint 回到零位，
 * 读取各自法兰位姿作为起点，目标位姿在此基础上平移 (--dx, --dy, --dz)（默认 +Z 0.10m），
 * 姿态保持不变；随后以固定周期高频调用 track_left_pose / track_right_pose 完成同步跟踪。
 *
 * 控制模式通过 --mode 选择：
 *   pos : 位置模式（set_control_mode 1）
 *   mit : MIT 模式（set_control_mode 2，并设置运动参数 kp/kd）
 *
 * 用法:
 *   ./dual_track_pose_demo --ip 10.42.0.101 --mode mit --run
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

#include "arm_control_sdk/carm_dual.h"
#include "quintic_traj.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr int kDefaultPort = 8090;
constexpr int kModePosition = 1;
constexpr int kModeMit = 2;

// MIT 增益（D 系列 7 轴，与 track_joint 一致）。
const std::vector<double> kMitKp = {100.0, 100.0, 50.0, 50.0, 20.0, 20.0, 20.0};
const std::vector<double> kMitKd = {10.0, 10.0, 2.0, 2.0, 1.0, 1.0, 1.0};

volatile std::sig_atomic_t g_stop = 0;
void signal_handler(int) { g_stop = 1; }

struct Options {
    std::string ip = "10.42.0.101";
    int port = kDefaultPort;
    std::string mode = "mit";
    int rounds = 1;
    double duration = 3.0;
    double period_ms = 10.0;
    double dx = 0.0;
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
        carm::CArmDualBot bot(opt.ip, opt.port, 1);
        if (!bot.is_connected() && bot.connect(opt.ip, opt.port, 1) < 1) {
            std::cerr << "连接失败。\n";
            return 1;
        }
        if (bot.set_ready() < 1) {
            std::cerr << "set_ready 失败。\n";
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        const int left_dof = bot.get_left_config().dof > 0 ? bot.get_left_config().dof : 7;
        const int right_dof = bot.get_right_config().dof > 0 ? bot.get_right_config().dof : 7;
        const std::vector<double> zero_l(static_cast<std::size_t>(left_dof), 0.0);
        const std::vector<double> zero_r(static_cast<std::size_t>(right_dof), 0.0);

        // 检测左右臂是否安装且已使能夹爪：有则同步做夹爪开合，否则只控机械臂。
        const carm::EndEffectorConfig eeff_cfg_l = bot.get_left_eeff_config();
        const carm::EndEffectorConfig eeff_cfg_r = bot.get_right_eeff_config();
        const bool use_gripper_l = bot.get_left_eeff_connect() && bot.get_left_eeff_state() == 1;
        const bool use_gripper_r = bot.get_right_eeff_connect() && bot.get_right_eeff_state() == 1;
        // 夹爪目标：闭合取上限位(limit)，张开取 0；示例让夹爪从 limit 走到 0。
        const double gripper_close_l =
                eeff_cfg_l.limit_upper.empty() ? 1.5 : eeff_cfg_l.limit_upper.front();
        const double gripper_close_r =
                eeff_cfg_r.limit_upper.empty() ? 1.5 : eeff_cfg_r.limit_upper.front();
        const double gripper_open = 0.0;
        std::cout << "夹爪：左臂" << (use_gripper_l ? "已安装并已使能" : "未安装或未使能")
                  << "，右臂" << (use_gripper_r ? "已安装并已使能" : "未安装或未使能") << "\n";

        // 测试开始前必须用 move_joint 把左右臂都回到轨迹起点（关节零位）。
        std::cout << "move_joint 左右臂回到轨迹起点（关节零位）...\n";
        if (bot.move_left_joint(zero_l) < 1 || bot.move_right_joint(zero_r) < 1) {
            std::cerr << "move_joint 回到起点失败。\n";
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 读取左右臂法兰位姿作为各自轨迹起点，姿态保持不变。
        const std::array<double, 7> start_pose_l = bot.get_left_cart_pose();
        const std::array<double, 7> start_pose_r = bot.get_right_cart_pose();
        const std::vector<double> start_pos_l{start_pose_l[0], start_pose_l[1], start_pose_l[2]};
        const std::vector<double> start_pos_r{start_pose_r[0], start_pose_r[1], start_pose_r[2]};
        const std::vector<double> goal_pos_l{start_pose_l[0] + opt.dx,
                                             start_pose_l[1] + opt.dy,
                                             start_pose_l[2] + opt.dz};
        const std::vector<double> goal_pos_r{start_pose_r[0] + opt.dx,
                                             start_pose_r[1] + opt.dy,
                                             start_pose_r[2] + opt.dz};
        std::cout << "左臂起点 (x,y,z)=(" << start_pos_l[0] << ", " << start_pos_l[1] << ", "
                  << start_pos_l[2] << ")\n";
        std::cout << "右臂起点 (x,y,z)=(" << start_pos_r[0] << ", " << start_pos_r[1] << ", "
                  << start_pos_r[2] << ")\n";

        const double period_s = opt.period_ms / 1000.0;
        const auto path_l = traj::build_path(start_pos_l, goal_pos_l, opt.duration, period_s, opt.rounds);
        const auto path_r = traj::build_path(start_pos_r, goal_pos_r, opt.duration, period_s, opt.rounds);
        // 单段(start->goal)点数，用于计算夹爪目标（每段在 limit<->0 之间往返）。
        const int seg_len = static_cast<int>(path_l.size()) / (2 * opt.rounds);
        std::cout << "轨迹点数=" << path_l.size() << "，控制周期=" << opt.period_ms << "ms，模式="
                  << opt.mode << "\n";

        // 设置控制模式；MIT 模式下额外设置左右臂运动参数 kp/kd。
        const int mode = (opt.mode == "pos") ? kModePosition : kModeMit;
        if (bot.set_control_mode(mode) < 1) {
            std::cerr << "设置控制模式失败。\n";
            return 1;
        }
        if (mode == kModeMit) {
            std::vector<double> out_kp, out_kd;
            bot.set_left_motion_params(kMitKp, kMitKd, out_kp, out_kd);
            bot.set_right_motion_params(kMitKp, kMitKd, out_kp, out_kd);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // 高频 track_pose：左右臂每周期各下发一条位姿指令。
        const auto tick = std::chrono::microseconds(static_cast<long long>(period_s * 1e6));
        auto next = Clock::now();
        std::cout << "开始高频位姿跟踪（Ctrl+C 提前结束）...\n";
        for (std::size_t i = 0; i < path_l.size(); ++i) {
            if (g_stop) break;
            const std::array<double, 7> pose_l{path_l[i].pos[0],
                                               path_l[i].pos[1],
                                               path_l[i].pos[2],
                                               start_pose_l[3],
                                               start_pose_l[4],
                                               start_pose_l[5],
                                               start_pose_l[6]};
            const std::array<double, 7> pose_r{path_r[i].pos[0],
                                               path_r[i].pos[1],
                                               path_r[i].pos[2],
                                               start_pose_r[3],
                                               start_pose_r[4],
                                               start_pose_r[5],
                                               start_pose_r[6]};
            // 有夹爪则随轨迹同步开合（eeff_pos 为夹爪两指间隔），否则不更新夹爪(-1)。
            const double eeff_pos_l = use_gripper_l
                                              ? traj::gripper_target(static_cast<int>(i),
                                                                     seg_len,
                                                                     gripper_close_l,
                                                                     gripper_open)
                                              : -1.0;
            const double eeff_pos_r = use_gripper_r
                                              ? traj::gripper_target(static_cast<int>(i),
                                                                     seg_len,
                                                                     gripper_close_r,
                                                                     gripper_open)
                                              : -1.0;
            if (bot.track_left_pose(pose_l, eeff_pos_l) < 1 ||
                bot.track_right_pose(pose_r, eeff_pos_r) < 1) {
                std::cerr << "track_pose 下发失败，停止。\n";
                break;
            }
            next += tick;
            std::this_thread::sleep_until(next);
        }

        bot.task_stop();
        bot.set_control_mode(kModePosition);
        bot.disconnect();
    } catch (const std::exception& e) {
        std::cerr << "运行异常: " << e.what() << "\n";
        return 1;
    }

    std::cout << "示例执行完成。\n";
    return 0;
}
