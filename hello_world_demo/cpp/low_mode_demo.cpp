/**
 * @file low_mode_demo.cpp
 * @brief CArmSingleCol Low Mode 客户调用示例
 *
 * 四个控制函数分别完整展示以下流程：
 * 进入 Low Mode -> 复位/使能 -> 回到起点 -> 执行控制 -> 退出 Low Mode -> 急停。
 * 机械臂无抱闸，示例全程不下使能，避免失能后下坠。
 * 安全参数默认无需设置，如需自定义可调用 set_low_safety()。
 */
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <csignal>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "arm_control_sdk/carm_cobot.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr int kPvMode = 1;
constexpr int kMitMode = 2;
constexpr int kCurrentMode = 3;
constexpr int kPfMode = 4;
constexpr double kControlPeriod = 0.01;  // C++ 示例控制周期：2 ms
constexpr double kBackHomeTime = 5.0;
constexpr double kMotionTime = 3.0;
constexpr int kRoundTrips = 3;         // 运动来回次数
constexpr double kGripperClose = 1.5;  // 夹爪闭合位置(rad)
constexpr double kGripperOpen = 0.0;   // 夹爪张开位置(rad)
constexpr double kGripperTau = 2.0;    // 夹爪扭矩(Nm)
constexpr int kEeffPfMode = 4;         // 夹爪 PF 模式（正常控制用）
constexpr int kEeffCurrentMode = 3;    // 夹爪 CURRENT 模式（拖动用）

// ---- 示例用可调常数（静态常量），客户可按现场修改 ----
constexpr int kServerPort = 8090;            // 控制器端口
constexpr double kConnectTimeout = 1.0;      // 连接超时(s)
constexpr double kWatchdogTimeout = 1000.0;  // 看门狗超时(ms)
const std::vector<double> kPosGapLimit =
        {0.1, 0.1, 0.1, 0.1, 0.1, 0.1};  // 各关节相邻指令位置差上限(rad)
const std::vector<double> kVelGapLimit =
        {0.1, 0.1, 0.1, 0.1, 0.1, 0.1};  // 各关节相邻指令速度差上限(rad/s)
const std::vector<double> kTauLimit = {30.0, 30.0, 15.0, 10.0, 10.0, 10.0};  // 各关节力矩上限(Nm)
// MIT 位置增益(kp)与阻尼(kd)默认值（A 系列 6 轴，各关节数组）。
const std::vector<double> kMitKpA6 = {80.0, 80.0, 80.0, 50.0, 50.0, 50.0};  // 位置增益(Nm/rad)
const std::vector<double> kMitKdA6 = {5.0, 5.0, 5.0, 1.0, 1.0, 1.0};        // 阻尼(Nm*s/rad)
// 运动起点(关节零位)与终点(目标位置)，客户应按现场修改。
const std::vector<double> kMotionStart = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
const std::vector<double> kMotionTarget = {1.0, 1.5, -1.5, 1.0, -1.0, 1.0};

volatile std::sig_atomic_t stop_requested = 0;

void signal_handler(int) {
    // Ctrl+C 只中断当前控制阶段，随后仍退出 Low Mode 并急停。
    stop_requested = 1;
}

struct TrajectoryPoint {
    std::vector<double> position;      // rad
    std::vector<double> velocity;      // rad/s
    std::vector<double> acceleration;  // rad/s^2
};

// 计算端点速度和加速度均为零的五次插值点。
TrajectoryPoint interpolate(const std::vector<double>& start,
                            const std::vector<double>& goal,
                            double elapsed,
                            double duration) {
    const double ratio = std::clamp(elapsed / duration, 0.0, 1.0);
    const double ratio2 = ratio * ratio;
    const double ratio3 = ratio2 * ratio;
    const double ratio4 = ratio3 * ratio;
    const double ratio5 = ratio4 * ratio;
    const double blend = 10.0 * ratio3 - 15.0 * ratio4 + 6.0 * ratio5;
    const double blend_d = (30.0 * ratio2 - 60.0 * ratio3 + 30.0 * ratio4) / duration;
    const double blend_dd =
            (60.0 * ratio - 180.0 * ratio2 + 120.0 * ratio3) / (duration * duration);

    TrajectoryPoint point;
    point.position.resize(start.size());
    point.velocity.resize(start.size());
    point.acceleration.resize(start.size());
    for (std::size_t index = 0; index < start.size(); ++index) {
        const double delta = goal[index] - start[index];
        point.position[index] = start[index] + delta * blend;
        point.velocity[index] = delta * blend_d;
        point.acceleration[index] = delta * blend_dd;
    }
    return point;
}

// 生成固定周期的五次插值轨迹。
std::vector<TrajectoryPoint> trajectory(const std::vector<double>& start,
                                        const std::vector<double>& goal,
                                        double duration) {
    const int sample_count = static_cast<int>(std::ceil(duration / kControlPeriod));
    std::vector<TrajectoryPoint> points;
    points.reserve(sample_count + 1);
    for (int index = 0; index <= sample_count; ++index) {
        const double elapsed = std::min(index * kControlPeriod, duration);
        points.push_back(interpolate(start, goal, elapsed, duration));
    }
    return points;
}

// 在 PV 模式下，从当前位置缓慢回到全零关节位置。
bool back_home(carm::CArmSingleCol& arm, carm::RobotLowData& state) {
    if (arm.low_refresh(state) < 1) return false;
    if (state.joint_pos.empty()) {
        return false;
    }

    const std::vector<double> home(state.joint_pos.size(), 0.0);
    const auto points = trajectory(state.joint_pos, home, kBackHomeTime);
    const auto period = std::chrono::microseconds(static_cast<long long>(kControlPeriod * 1e6));
    auto next_tick = Clock::now();
    std::cout << "开始 back_home：机械臂将缓慢回到关节零位。\n";
    for (const auto& point : points) {
        if (stop_requested) {
            return false;
        }
        if (arm.low_pv_command(point.position, point.velocity, state) < 1) {
            return false;
        }
        next_tick += period;
        std::this_thread::sleep_until(next_tick);
    }
    std::cout << "back_home 完成。\n";
    return true;
}

// 单独设置 Low Mode 安全参数。非必须：不调用时使用控制器当前默认安全参数，
// 控制流程（进入 Low Mode -> 复位/使能 -> 回到起点 -> 控制）不依赖本函数。
// 如需自定义安全阈值，可在进入 Low Mode 后、复位前调用一次。
bool set_low_safety(carm::CArmSingleCol& arm) {
    carm::LowSafetyParams updates;
    updates.low_watchdog_timeout = kWatchdogTimeout;
    updates.low_pos_gap_limit = kPosGapLimit;
    updates.low_vel_gap_limit = kVelGapLimit;
    updates.low_tau_limit = kTauLimit;
    carm::LowSafetyParams current;
    return arm.low_set_safety_params(updates, current) >= 1;
}

// 初始化：进入 Low Mode、复位/使能、切 PV 并回到起点。任一环节失败返回 false。
bool prepare(carm::CArmSingleCol& arm, carm::RobotLowData& state) {
    if (arm.set_low_mode(true) < 1) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    if (arm.low_reset(20) < 1) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    if (arm.low_set_servo_enable(true) < 1) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    if (arm.low_set_robot_mode(kPvMode) < 1) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    return back_home(arm, state);
}

// 返回惯性、科氏、重力和摩擦力矩，单位均为 Nm。
bool dynamics(carm::CArmSingleCol& arm,
              const TrajectoryPoint& point,
              std::vector<double>& inertia,
              std::vector<double>& coriolis,
              std::vector<double>& gravity,
              std::vector<double>& friction) {
    int tool = -1;
    if (arm.low_get_dynamics(point.position,
                             point.velocity,
                             point.acceleration,
                             tool,
                             inertia,
                             coriolis,
                             gravity,
                             friction) < 1) {
        return false;
    }
    if (inertia.size() != point.position.size() || coriolis.size() != point.position.size() ||
        gravity.size() != point.position.size() || friction.size() != point.position.size()) {
        return false;
    }
    return true;
}

// 检测是否安装且已使能夹爪（末端执行器）。
bool has_gripper(carm::CArmSingleCol& arm) {
    return arm.get_eeff_connect() && arm.get_eeff_state() == 1;
}

// 单段运动：机械臂 start→goal，夹爪随轨迹比例 grip_from→grip_to。
bool move_segment(carm::CArmSingleCol& arm,
                  carm::RobotLowData& state,
                  const std::function<int(const std::vector<double>&,
                                          const std::vector<double>&,
                                          carm::RobotLowData&)>& command,
                  const std::vector<double>& start,
                  const std::vector<double>& goal,
                  double grip_from,
                  double grip_to) {
    const bool use_gripper = has_gripper(arm);
    const auto points = trajectory(start, goal, kMotionTime);
    const auto period = std::chrono::microseconds(2000);
    auto next_tick = Clock::now();
    const std::size_t last = points.empty() ? 0 : points.size() - 1;
    for (std::size_t index = 0; index < points.size(); ++index) {
        if (stop_requested) return false;
        const double ratio = last == 0 ? 0.0 : static_cast<double>(index) / last;
        if (command(points[index].position, points[index].velocity, state) < 1) return false;
        if (use_gripper) {
            const std::vector<double> grip{grip_from + (grip_to - grip_from) * ratio};
            if (arm.low_set_end_effector_ctr(grip, {0.0}, {kGripperTau}, state) < 1) return false;
        }
        next_tick += period;
        std::this_thread::sleep_until(next_tick);
    }
    return true;
}

void emergency_exit(carm::CArmSingleCol& arm) {
    // 急停是非 low 接口：必须先退出 Low Mode 才能调用。
    // 全程不下使能（机械臂无抱闸，下使能会下坠）。
    arm.set_low_mode(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    arm.emergency_stop();
}

}  // namespace

// 1. 完整 PV 位置/速度控制示例。
void pv_control(carm::CArmSingleCol& arm) {
    const int dof = arm.get_config().dof;
    if (dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    carm::RobotLowData state;
    stop_requested = 0;
    try {
        // 初始化：进入 Low Mode、复位/使能、切 PV 并回到起点。
        if (!prepare(arm, state)) {
            emergency_exit(arm);
            return;
        }

        // PV 控制 + 夹爪 PF：三个来回，去程张开、回程闭合。
        if (arm.low_set_robot_mode(kPvMode) < 1) return emergency_exit(arm);
        if (has_gripper(arm) && arm.low_set_end_effector_mode(kEeffPfMode) < 1)
            return emergency_exit(arm);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        auto pv_command = [&](const std::vector<double>& p,
                              const std::vector<double>& v,
                              carm::RobotLowData& s) { return arm.low_pv_command(p, v, s); };

        for (int round = 0; round < kRoundTrips; ++round) {
            if (stop_requested) break;
            if (!move_segment(arm,
                              state,
                              pv_command,
                              kMotionStart,
                              kMotionTarget,
                              kGripperClose,
                              kGripperOpen))
                break;
            if (!move_segment(arm,
                              state,
                              pv_command,
                              kMotionTarget,
                              kMotionStart,
                              kGripperOpen,
                              kGripperClose))
                break;
        }

        // 控制结束后退出 Low Mode 并急停。
        emergency_exit(arm);
    } catch (...) {
        emergency_exit(arm);
    }
}

// 2. 完整 MIT 位置/速度/力矩综合控制示例。
void mit_control(carm::CArmSingleCol& arm) {
    const int dof = arm.get_config().dof;
    if (dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    carm::RobotLowData state;
    stop_requested = 0;
    try {
        if (!prepare(arm, state)) {
            emergency_exit(arm);
            return;
        }

        // MIT 控制 + 夹爪 PF：三个来回，去程张开、回程闭合。
        if (arm.low_set_robot_mode(kMitMode) < 1) return emergency_exit(arm);
        if (has_gripper(arm) && arm.low_set_end_effector_mode(kEeffPfMode) < 1)
            return emergency_exit(arm);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        const std::vector<double>& kp = kMitKpA6;  // Nm/rad
        const std::vector<double>& kd = kMitKdA6;  // Nm*s/rad

        // 前馈力矩由控制器内部计算：m_force/c_force/g_force 分别为惯性/科氏/重力补偿系数
        auto mit_command = [&](const std::vector<double>& p,
                               const std::vector<double>& v,
                               carm::RobotLowData& s) {
            return arm.low_mit_command(
                    p, v, std::vector<double>(dof, 0.0), kp, kd, s, 0.0, 0.0, 1.0, 0.0);
        };

        for (int round = 0; round < kRoundTrips; ++round) {
            if (stop_requested) break;
            if (!move_segment(arm,
                              state,
                              mit_command,
                              kMotionStart,
                              kMotionTarget,
                              kGripperClose,
                              kGripperOpen))
                break;
            if (!move_segment(arm,
                              state,
                              mit_command,
                              kMotionTarget,
                              kMotionStart,
                              kGripperOpen,
                              kGripperClose))
                break;
        }

        emergency_exit(arm);
    } catch (...) {
        emergency_exit(arm);
    }
}

// 3. 完整 CURRENT 重力补偿拖动控制示例。
void drag_control(carm::CArmSingleCol& arm) {
    const int dof = arm.get_config().dof;
    if (dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    carm::RobotLowData state;
    stop_requested = 0;
    try {
        if (!prepare(arm, state)) {
            emergency_exit(arm);
            return;
        }

        // CURRENT 模式只下发重力补偿力矩，操作者可拖动机械臂；夹爪 CURRENT 模式给 0 力矩。
        if (arm.low_set_robot_mode(kCurrentMode) < 1) return emergency_exit(arm);
        const bool use_gripper = has_gripper(arm);
        if (use_gripper && arm.low_set_end_effector_mode(kEeffCurrentMode) < 1)
            return emergency_exit(arm);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        std::cout << "拖动控制进行中，按 Ctrl+C 结束。\n";
        const auto period = std::chrono::microseconds(2000);
        auto next_tick = Clock::now();
        while (!stop_requested) {
            // CURRENT 模式：零前馈力矩 + 重力补偿 g_force + 摩擦补偿 fric_force
            if (arm.low_current_command(std::vector<double>(dof, 0.0), state, 0.0, 0.0, 1.0, 1.0) <
                1)
                return emergency_exit(arm);
            // 夹爪零力矩（有夹爪才下发）
            if (use_gripper && arm.low_set_end_effector_ctr({0.0}, {0.0}, {0.0}, state) < 1)
                return emergency_exit(arm);
            next_tick += period;
            std::this_thread::sleep_until(next_tick);
        }

        emergency_exit(arm);
    } catch (...) {
        emergency_exit(arm);
    }
}

// 4. 完整 PF 位置/力矩混合控制示例。
void pf_control(carm::CArmSingleCol& arm) {
    const int dof = arm.get_config().dof;
    if (dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    carm::RobotLowData state;
    stop_requested = 0;
    try {
        if (!prepare(arm, state)) {
            emergency_exit(arm);
            return;
        }

        // PF 模式 + 夹爪 PF：三个来回，去程张开、回程闭合。
        if (arm.low_set_robot_mode(kPfMode) < 1) return emergency_exit(arm);
        if (has_gripper(arm) && arm.low_set_end_effector_mode(kEeffPfMode) < 1)
            return emergency_exit(arm);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // 前馈力矩由控制器内部计算：m_force/c_force/g_force 分别为惯性/科氏/重力补偿系数
        auto pf_command = [&](const std::vector<double>& p,
                              const std::vector<double>& v,
                              carm::RobotLowData& s) {
            return arm.low_pf_command(p, v, std::vector<double>(dof, 0.0), s, 1.0, 1.0, 1.0, 0.0);
        };

        for (int round = 0; round < kRoundTrips; ++round) {
            if (stop_requested) break;
            if (!move_segment(arm,
                              state,
                              pf_command,
                              kMotionStart,
                              kMotionTarget,
                              kGripperClose,
                              kGripperOpen))
                break;
            if (!move_segment(arm,
                              state,
                              pf_command,
                              kMotionTarget,
                              kMotionStart,
                              kGripperOpen,
                              kGripperClose))
                break;
        }

        emergency_exit(arm);
    } catch (...) {
        emergency_exit(arm);
    }
}

// 5. 低层运动学 / 雅可比 / 零空间 / 伺服状态查询示例。
void kine_demo(carm::CArmSingleCol& arm) {
    const int dof = arm.get_config().dof;
    if (dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    carm::RobotLowData state;
    if (arm.low_refresh(state) < 1) {
        std::cerr << "刷新底层状态失败。\n";
        return;
    }
    std::vector<double> pos = state.joint_pos;
    if (pos.size() < static_cast<std::size_t>(dof)) {
        pos.assign(dof, 0.0);
    }

    // 1. 伺服状态
    carm::ServoStatus servo;
    if (arm.low_get_servo_status(servo) >= 1) {
        std::cout << "伺服状态：dof=" << servo.dof << "\n";
    }

    // 2. 正运动学
    std::array<double, 7> quat_pose{};
    if (arm.low_get_forward_kine(pos, quat_pose) >= 1) {
        std::cout << "正运动学位姿(x,y,z,qx,qy,qz,qw)：";
        for (double v : quat_pose) std::cout << v << " ";
        std::cout << "\n";
    }

    // 3. 逆运动学（以正解位姿为目标，当前关节角为参考）
    std::vector<double> jnt;
    if (arm.low_get_inverse_kine(quat_pose, pos, jnt) >= 1) {
        std::cout << "逆运动学关节角(rad)：";
        for (double v : jnt) std::cout << v << " ";
        std::cout << "\n";
    }

    // 4. 雅可比矩阵
    int tool = -1;
    carm::RobotMatrix jac;
    if (arm.low_get_jacobian(pos, tool, jac) >= 1) {
        std::cout << "雅可比矩阵(" << jac.rows << "x" << jac.cols << ")，工具号 " << tool << "\n";
    }

    // 5. 零空间矩阵
    int tool2 = -1;
    carm::RobotMatrix ns;
    if (arm.low_get_nullspace(pos, 0.001, tool2, ns) >= 1) {
        std::cout << "零空间矩阵(" << ns.rows << "x" << ns.cols << ")\n";
    }

    // 6. 动力学（惯性/科氏/重力/摩擦）
    const TrajectoryPoint dpoint{pos, std::vector<double>(dof, 0.0), std::vector<double>(dof, 0.0)};
    std::vector<double> inertia, coriolis, gravity, friction;
    if (dynamics(arm, dpoint, inertia, coriolis, gravity, friction)) {
        std::cout << "惯性项：";
        for (double v : inertia) std::cout << v << " ";
        std::cout << "\n";
        std::cout << "重力项：";
        for (double v : gravity) std::cout << v << " ";
        std::cout << "\n";
    }
}

// 6. 低层末端执行器控制示例。
void eeff_demo(carm::CArmSingleCol& arm) {
    const int dof = arm.get_config().dof;
    if (dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    if (!has_gripper(arm)) {
        std::cout << "未检测到已使能的夹爪，跳过末端执行器控制示例。\n";
        return;
    }
    carm::RobotLowData state;
    stop_requested = 0;
    try {
        if (arm.set_low_mode(true) < 1) return emergency_exit(arm);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (arm.low_reset(20) < 1) return emergency_exit(arm);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        if (arm.low_set_servo_enable(true) < 1) return emergency_exit(arm);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));

        if (arm.low_set_end_effector_mode(kEeffPfMode) < 1) {
            std::cerr << "设置末端执行器模式失败。\n";
            return emergency_exit(arm);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        std::cout << "末端执行器循环控制中，按 Ctrl+C 提前结束。\n";
        const int sample_count = static_cast<int>(3.0 / kControlPeriod);
        const auto period = std::chrono::microseconds(2000);
        auto next_tick = Clock::now();
        for (int i = 0; i < sample_count; ++i) {
            if (stop_requested) break;
            if (arm.low_set_end_effector_ctr({kGripperClose}, {0.0}, {kGripperTau}, state) < 1) break;
            next_tick += period;
            std::this_thread::sleep_until(next_tick);
        }

        emergency_exit(arm);
    } catch (...) {
        emergency_exit(arm);
    }
}

void print_usage(const char* program) {
    std::cout << "用法: " << program << " <控制器IP> <pv|mit|drag|pf|kine|eeff> --run\n"
              << "示例: " << program << " 10.42.0.101 pv --run\n";
}

int main(int argc, char* argv[]) {
    if (argc != 4 || std::string(argv[3]) != "--run") {
        print_usage(argv[0]);
        return 2;
    }

    const std::string ip = argv[1];
    const std::string mode = argv[2];
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    try {
        carm::CArmSingleCol arm(ip, kServerPort, kConnectTimeout);
        if (!arm.is_connected()) {
            if (arm.connect(ip, kServerPort, kConnectTimeout) < 1) {
                std::cerr << "连接失败。\n";
                return 1;
            }
        }
        if (mode == "pv") {
            pv_control(arm);
        } else if (mode == "mit") {
            mit_control(arm);
        } else if (mode == "drag") {
            drag_control(arm);
        } else if (mode == "pf") {
            pf_control(arm);
        } else if (mode == "kine") {
            kine_demo(arm);
        } else if (mode == "eeff") {
            eeff_demo(arm);
        } else {
            print_usage(argv[0]);
            return 2;
        }
        std::cout << "示例执行完成。\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "错误：" << error.what() << '\n';
        return 1;
    }
}
