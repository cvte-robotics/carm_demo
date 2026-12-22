/**
 * @file dual_low_track_joint_demo.cpp
 * @brief 双臂 Low Mode 关节跟踪示例（五次多项式轨迹，高频下发）
 *
 * 在单臂 low_track_joint_demo 基础上扩展为双臂版本：左右臂同时进入 Low Mode，
 * 分别以五次多项式轨迹跟踪各自的关节目标（与 dual_low_mode_demo 的目标一致），
 * 在 Low Mode 下以固定周期高频下发 PV / MIT 指令。
 *
 * 流程（左右臂同步）：
 *   连接 -> set_ready -> move_joint 回到轨迹起点 -> 进入 Low Mode -> 复位/使能
 *   -> 按所选控制模式高频跟踪轨迹 -> 退出 Low Mode -> 急停。
 *
 * 控制模式通过 --mode 选择：
 *   pv  : 底层 PV 位置/速度控制（low_left/right_pv_command）
 *   mit : 底层 MIT 位置/速度/力矩控制（low_left/right_mit_command，带重力补偿）
 *
 * 用法:
 *   ./dual_low_track_joint_demo --ip 10.42.0.101 --mode mit --run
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

#include "arm_control_sdk/carm_dual.h"
#include "quintic_traj.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr int kDefaultPort = 8090;
constexpr int kModePv = 1;
constexpr int kModeMit = 2;
constexpr int kEeffPfMode = 4;      ///< 末端执行器 PF 模式（夹爪正常控制）
constexpr double kGripperTau = 2.0; ///< 夹爪力矩(Nm)

// 轨迹目标关节角：与 hello_world_demo/dual_low_mode_demo.cpp 的目标一致（D 系列 7 轴）。
const std::vector<double> kMotionTargetLeft = {-0.2, 0.2, 0.2, -0.2, 0.2, -0.2, 0.2};
const std::vector<double> kMotionTargetRight = {-0.2, -0.2, -0.2, -0.2, -0.2, -0.2, -0.2};
// MIT 增益（D 系列 7 轴，逐关节）。
const std::vector<double> kMitKp = {100.0, 100.0, 50.0, 50.0, 20.0, 20.0, 20.0};
const std::vector<double> kMitKd = {10.0, 10.0, 2.0, 2.0, 1.0, 1.0, 1.0};

volatile std::sig_atomic_t g_stop = 0;
void signal_handler(int) { g_stop = 1; }

enum class Side { kLeft, kRight };

struct Options {
    std::string ip = "10.42.0.101";
    int port = kDefaultPort;
    std::string mode = "mit";
    int rounds = 1;
    double duration = 3.0;
    double period_ms = 10.0;
    bool run = false;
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

std::vector<double> fit(const std::vector<double>& vec, int dof) {
    std::vector<double> out(static_cast<std::size_t>(dof), 0.0);
    for (int i = 0; i < dof && i < static_cast<int>(vec.size()); ++i) out[i] = vec[i];
    return out;
}

// 左右臂分发封装，避免逐条 if/else。
int get_dof(carm::CArmDualBot& bot, Side side) {
    return side == Side::kLeft ? bot.get_left_config().dof : bot.get_right_config().dof;
}
int low_set_robot_mode(carm::CArmDualBot& bot, Side side, int mode) {
    return side == Side::kLeft ? bot.low_left_set_robot_mode(mode)
                               : bot.low_right_set_robot_mode(mode);
}
int low_set_servo_enable(carm::CArmDualBot& bot, Side side, bool status) {
    return side == Side::kLeft ? bot.low_left_set_servo_enable(status)
                               : bot.low_right_set_servo_enable(status);
}
int low_reset(carm::CArmDualBot& bot, Side side, int cnt) {
    return side == Side::kLeft ? bot.low_left_reset(cnt) : bot.low_right_reset(cnt);
}

// 退出 Low Mode 并急停。
void emergency_exit(carm::CArmDualBot& bot) {
    bot.set_low_mode(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    bot.emergency_stop();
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

        const int left_dof = get_dof(bot, Side::kLeft) > 0 ? get_dof(bot, Side::kLeft) : 7;
        const int right_dof = get_dof(bot, Side::kRight) > 0 ? get_dof(bot, Side::kRight) : 7;
        const std::vector<double> start_l(static_cast<std::size_t>(left_dof), 0.0);
        const std::vector<double> start_r(static_cast<std::size_t>(right_dof), 0.0);
        const std::vector<double> target_l = fit(kMotionTargetLeft, left_dof);
        const std::vector<double> target_r = fit(kMotionTargetRight, right_dof);
        const std::vector<double> kp_l = fit(kMitKp, left_dof);
        const std::vector<double> kd_l = fit(kMitKd, left_dof);
        const std::vector<double> kp_r = fit(kMitKp, right_dof);
        const std::vector<double> kd_r = fit(kMitKd, right_dof);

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
        if (bot.move_left_joint(start_l) < 1 || bot.move_right_joint(start_r) < 1) {
            std::cerr << "move_joint 回到起点失败。\n";
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::seconds(1));

        // 生成左右臂五次多项式路径（rounds 个来回）。
        const double period_s = opt.period_ms / 1000.0;
        const auto path_l = traj::build_path(start_l, target_l, opt.duration, period_s, opt.rounds);
        const auto path_r = traj::build_path(start_r, target_r, opt.duration, period_s, opt.rounds);
        // 单段(start->goal)点数，用于计算夹爪目标（每段在 limit<->0 之间往返）。
        const int seg_len = static_cast<int>(path_l.size()) / (2 * opt.rounds);
        std::cout << "轨迹点数=" << path_l.size() << "，控制周期=" << opt.period_ms << "ms，模式="
                  << opt.mode << "\n";

        // 进入 Low Mode：复位 -> 使能 -> 切模式（左右臂）。
        if (bot.set_low_mode(true) < 1) return (emergency_exit(bot), 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (low_reset(bot, Side::kLeft, 20) < 1 || low_reset(bot, Side::kRight, 20) < 1)
            return (emergency_exit(bot), 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        if (low_set_servo_enable(bot, Side::kLeft, true) < 1 ||
            low_set_servo_enable(bot, Side::kRight, true) < 1)
            return (emergency_exit(bot), 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        const int robot_mode = (opt.mode == "pv") ? kModePv : kModeMit;
        if (low_set_robot_mode(bot, Side::kLeft, robot_mode) < 1 ||
            low_set_robot_mode(bot, Side::kRight, robot_mode) < 1)
            return (emergency_exit(bot), 1);
        // 有夹爪则设置末端执行器为 PF 模式（正常位置控制）。
        if (use_gripper_l && bot.low_left_set_end_effector_mode(kEeffPfMode) < 1)
            return (emergency_exit(bot), 1);
        if (use_gripper_r && bot.low_right_set_end_effector_mode(kEeffPfMode) < 1)
            return (emergency_exit(bot), 1);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // 高频下发轨迹：左右臂每个周期各发一条指令。
        carm::RobotLowData left_state, right_state;
        const auto tick = std::chrono::microseconds(static_cast<long long>(period_s * 1e6));
        auto next = Clock::now();
        std::cout << "开始高频关节跟踪（Ctrl+C 提前结束）...\n";
        for (std::size_t i = 0; i < path_l.size(); ++i) {
            if (g_stop) break;
            int ret_l, ret_r;
            if (opt.mode == "pv") {
                ret_l = bot.low_left_pv_command(path_l[i].pos, path_l[i].vel, left_state);
                ret_r = bot.low_right_pv_command(path_r[i].pos, path_r[i].vel, right_state);
            } else {
                ret_l = bot.low_left_mit_command(path_l[i].pos,
                                                 path_l[i].vel,
                                                 std::vector<double>(left_dof, 0.0),
                                                 kp_l,
                                                 kd_l,
                                                 left_state,
                                                 0.0,
                                                 0.0,
                                                 1.0,
                                                 0.0);
                ret_r = bot.low_right_mit_command(path_r[i].pos,
                                                  path_r[i].vel,
                                                  std::vector<double>(right_dof, 0.0),
                                                  kp_r,
                                                  kd_r,
                                                  right_state,
                                                  0.0,
                                                  0.0,
                                                  1.0,
                                                  0.0);
            }
            if (ret_l < 1 || ret_r < 1) {
                std::cerr << "指令下发失败，停止。\n";
                break;
            }
            // 有夹爪则同步下发夹爪目标：每个来回从 limit(闭合) 走到 0(张开)。
            if (use_gripper_l) {
                const double grip = traj::gripper_target(
                        static_cast<int>(i), seg_len, gripper_close_l, gripper_open);
                if (bot.low_left_set_end_effector_ctr({grip}, {0.0}, {kGripperTau}, left_state) < 1) {
                    std::cerr << "左臂夹爪指令下发失败，停止。\n";
                    break;
                }
            }
            if (use_gripper_r) {
                const double grip = traj::gripper_target(
                        static_cast<int>(i), seg_len, gripper_close_r, gripper_open);
                if (bot.low_right_set_end_effector_ctr({grip}, {0.0}, {kGripperTau}, right_state) < 1) {
                    std::cerr << "右臂夹爪指令下发失败，停止。\n";
                    break;
                }
            }
            next += tick;
            std::this_thread::sleep_until(next);
        }

        emergency_exit(bot);
        bot.disconnect();
    } catch (const std::exception& e) {
        std::cerr << "运行异常: " << e.what() << "\n";
        return 1;
    }

    std::cout << "示例执行完成。\n";
    return 0;
}
