/**
 * @file dual_low_mode_demo.cpp
 * @brief CArmDualBot Low Mode 客户调用示例（人形双臂）
 *
 * 在单臂 low_mode_demo 基础上扩展为双臂版本：左右臂同时进入 Low Mode，
 * 分别复位/使能、回到起点，并同步执行 PV / MIT / 拖动 / PF
 * 四种底层控制。每个控制函数完整展示以下流程：
 * 进入 Low Mode -> 复位/使能 -> 回到起点 -> 执行控制 -> 退出 Low Mode -> 急停。
 * 机械臂无抱闸，示例全程不下使能，避免失能后下坠。
 * 安全参数默认无需设置，如需自定义可调用 set_low_safety()。
 *
 * 运行前必须确认机械臂工作空间内无人、急停可用。
 * 示例目标位置和控制参数必须结合实际机械臂重新评估。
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

#include "arm_control_sdk/carm_dual.h"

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
constexpr int kEeffPfMode = 4;         // 夹爪 PF 模式（夹爪仅支持此模式）

// ---- 示例用可调常数（静态常量），客户可按现场修改 ----
constexpr int kServerPort = 8090;            // 控制器端口
constexpr double kConnectTimeout = 1.0;      // 连接超时(s)
constexpr double kWatchdogTimeout = 1000.0;  // 看门狗超时(ms)
const std::vector<double> kPosGapLimit =
        {0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};  // 各关节相邻指令位置差上限(rad)
const std::vector<double> kVelGapLimit =
        {0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1};  // 各关节相邻指令速度差上限(rad/s)
const std::vector<double> kTauLimit =
        {30.0, 30.0, 15.0, 10.0, 10.0, 10.0, 10.0};  // 各关节力矩上限(Nm)
// MIT 位置增益(kp)与阻尼(kd)默认值（D 系列 7 轴，各关节数组）。
const std::vector<double> kMitKpD7 =
        {100.0, 100.0, 50.0, 50.0, 20.0, 20.0, 20.0};                        // 位置增益(Nm/rad)
const std::vector<double> kMitKdD7 = {10.0, 10.0, 2.0, 2.0, 1.0, 1.0, 1.0};  // 阻尼(Nm*s/rad)
// 运动起点(关节零位)与左右终点(目标位置)，客户应按现场修改。
const std::vector<double> kMotionStart = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
const std::vector<double> kMotionTargetLeft = {-0.2, 0.2, 0.2, -0.2, 0.2, -0.2, 0.2};
const std::vector<double> kMotionTargetRight = {-0.2, -0.2, -0.2, -0.2, -0.2, -0.2, -0.2};

volatile std::sig_atomic_t stop_requested = 0;

void signal_handler(int) {
    // Ctrl+C 只中断当前控制阶段，随后仍退出 Low Mode 并急停。
    stop_requested = 1;
}

enum class Side { kLeft, kRight };

const char* side_name(Side side) { return side == Side::kLeft ? "左臂" : "右臂"; }

struct TrajectoryPoint {
    std::vector<double> position;      // rad
    std::vector<double> velocity;      // rad/s
    std::vector<double> acceleration;  // rad/s^2
};

// 左右臂运行上下文：各自自由度和底层状态。
struct DualArm {
    int left_dof = 0;
    int right_dof = 0;
    carm::RobotLowData left_state;
    carm::RobotLowData right_state;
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

/*************************** 左右臂分发封装 ***************************/

int get_dof(carm::CArmDualBot& bot, Side side) {
    return side == Side::kLeft ? bot.get_left_config().dof : bot.get_right_config().dof;
}

bool low_set_safety_params(carm::CArmDualBot& bot,
                           Side side,
                           const carm::LowSafetyParams& updates,
                           carm::LowSafetyParams& current) {
    return side == Side::kLeft ? bot.low_left_set_safety_params(updates, current) >= 1
                               : bot.low_right_set_safety_params(updates, current) >= 1;
}

bool low_reset(carm::CArmDualBot& bot, Side side, int cnt) {
    return side == Side::kLeft ? bot.low_left_reset(cnt) >= 1 : bot.low_right_reset(cnt) >= 1;
}

bool low_set_servo_enable(carm::CArmDualBot& bot, Side side, bool status) {
    return side == Side::kLeft ? bot.low_left_set_servo_enable(status) >= 1
                               : bot.low_right_set_servo_enable(status) >= 1;
}

bool low_set_robot_mode(carm::CArmDualBot& bot, Side side, int mode) {
    return side == Side::kLeft ? bot.low_left_set_robot_mode(mode) >= 1
                               : bot.low_right_set_robot_mode(mode) >= 1;
}

bool low_refresh(carm::CArmDualBot& bot, Side side, carm::RobotLowData& state) {
    return side == Side::kLeft ? bot.low_left_refresh(state) >= 1
                               : bot.low_right_refresh(state) >= 1;
}

bool low_pv_command(carm::CArmDualBot& bot,
                    Side side,
                    const std::vector<double>& pos,
                    const std::vector<double>& vel,
                    carm::RobotLowData& state) {
    return side == Side::kLeft ? bot.low_left_pv_command(pos, vel, state) >= 1
                               : bot.low_right_pv_command(pos, vel, state) >= 1;
}

bool low_mit_command(carm::CArmDualBot& bot,
                     Side side,
                     const std::vector<double>& pos,
                     const std::vector<double>& vel,
                     const std::vector<double>& tau,
                     const std::vector<double>& kp,
                     const std::vector<double>& kd,
                     carm::RobotLowData& state,
                     double m_force = 0.0,
                     double c_force = 0.0,
                     double g_force = 0.0,
                     double fric_force = 0.0) {
    return side == Side::kLeft
                   ? bot.low_left_mit_command(
                             pos, vel, tau, kp, kd, state, m_force, c_force, g_force, fric_force) >=
                             1
                   : bot.low_right_mit_command(
                             pos, vel, tau, kp, kd, state, m_force, c_force, g_force, fric_force) >=
                             1;
}

bool low_pf_command(carm::CArmDualBot& bot,
                    Side side,
                    const std::vector<double>& pos,
                    const std::vector<double>& vel,
                    const std::vector<double>& tau,
                    carm::RobotLowData& state,
                    double m_force = 0.0,
                    double c_force = 0.0,
                    double g_force = 0.0,
                    double fric_force = 0.0) {
    return side == Side::kLeft
                   ? bot.low_left_pf_command(
                             pos, vel, tau, state, m_force, c_force, g_force, fric_force) >= 1
                   : bot.low_right_pf_command(
                             pos, vel, tau, state, m_force, c_force, g_force, fric_force) >= 1;
}

bool low_current_command(carm::CArmDualBot& bot,
                         Side side,
                         const std::vector<double>& tau,
                         carm::RobotLowData& state,
                         double m_force = 0.0,
                         double c_force = 0.0,
                         double g_force = 0.0,
                         double fric_force = 0.0) {
    return side == Side::kLeft ? bot.low_left_current_command(
                                         tau, state, m_force, c_force, g_force, fric_force) >= 1
                               : bot.low_right_current_command(
                                         tau, state, m_force, c_force, g_force, fric_force) >= 1;
}

// 返回惯性、科氏、重力和摩擦力矩，单位均为 Nm。
bool low_get_dynamics(carm::CArmDualBot& bot,
                      Side side,
                      const TrajectoryPoint& point,
                      std::vector<double>& inertia,
                      std::vector<double>& coriolis,
                      std::vector<double>& gravity,
                      std::vector<double>& friction) {
    int tool = -1;
    const bool ok = side == Side::kLeft ? bot.low_left_get_dynamics(point.position,
                                                                    point.velocity,
                                                                    point.acceleration,
                                                                    tool,
                                                                    inertia,
                                                                    coriolis,
                                                                    gravity,
                                                                    friction) >= 1
                                        : bot.low_right_get_dynamics(point.position,
                                                                     point.velocity,
                                                                     point.acceleration,
                                                                     tool,
                                                                     inertia,
                                                                     coriolis,
                                                                     gravity,
                                                                     friction) >= 1;
    if (!ok) return false;
    return inertia.size() == point.position.size() && coriolis.size() == point.position.size() &&
           gravity.size() == point.position.size() && friction.size() == point.position.size();
}

/*************************** 通用流程函数 ***************************/

// 在 PV 模式下，左右臂同时从当前位置缓慢回到全零关节位置。
bool back_home(carm::CArmDualBot& bot, DualArm& arm) {
    if (!low_refresh(bot, Side::kLeft, arm.left_state)) return false;
    if (!low_refresh(bot, Side::kRight, arm.right_state)) return false;
    if (arm.left_state.joint_pos.size() != static_cast<std::size_t>(arm.left_dof) ||
        arm.left_state.joint_pos.empty()) {
        return false;
    }
    if (arm.right_state.joint_pos.size() != static_cast<std::size_t>(arm.right_dof) ||
        arm.right_state.joint_pos.empty()) {
        return false;
    }

    const std::vector<double> left_home(arm.left_dof, 0.0);
    const std::vector<double> right_home(arm.right_dof, 0.0);
    const auto left_points = trajectory(arm.left_state.joint_pos, left_home, kBackHomeTime);
    const auto right_points = trajectory(arm.right_state.joint_pos, right_home, kBackHomeTime);
    const auto period = std::chrono::microseconds(static_cast<long long>(kControlPeriod * 1e6));
    auto next_tick = Clock::now();
    std::cout << "开始 back_home：左右臂将缓慢回到关节零位。\n";
    // 左右臂轨迹点数一致（相同周期与时长），按下标同步下发。
    for (std::size_t index = 0; index < left_points.size(); ++index) {
        if (stop_requested) {
            return false;
        }
        if (!low_pv_command(bot,
                            Side::kLeft,
                            left_points[index].position,
                            left_points[index].velocity,
                            arm.left_state) ||
            !low_pv_command(bot,
                            Side::kRight,
                            right_points[index].position,
                            right_points[index].velocity,
                            arm.right_state)) {
            return false;
        }
        next_tick += period;
        std::this_thread::sleep_until(next_tick);
    }
    std::cout << "back_home 完成。\n";
    return true;
}

// 进入 Low Mode、复位/使能、切 PV 并回到起点。任一环节失败返回 false。
bool prepare(carm::CArmDualBot& bot, DualArm& arm) {
    if (bot.set_low_mode(true) < 1) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    for (Side side : {Side::kLeft, Side::kRight}) {
        if (!low_reset(bot, side, 20)) return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    for (Side side : {Side::kLeft, Side::kRight}) {
        if (!low_set_servo_enable(bot, side, true)) return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    for (Side side : {Side::kLeft, Side::kRight}) {
        if (!low_set_robot_mode(bot, side, kPvMode)) return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    return back_home(bot, arm);
}

// 检测某侧是否安装且已使能夹爪（末端执行器）。
bool has_gripper(carm::CArmDualBot& bot, Side side) {
    return side == Side::kLeft ? bot.get_left_eeff_connect() && bot.get_left_eeff_state() == 1
                               : bot.get_right_eeff_connect() && bot.get_right_eeff_state() == 1;
}

// 单段运动：左右臂各自 start→goal，夹爪随轨迹比例 grip_from→grip_to。
bool move_segment_dual(carm::CArmDualBot& bot,
                       DualArm& arm,
                       const std::function<bool(const std::vector<double>&,
                                                const std::vector<double>&,
                                                const std::vector<double>&,
                                                const std::vector<double>&,
                                                carm::RobotLowData&,
                                                carm::RobotLowData&)>& command,
                       const std::vector<double>& left_start,
                       const std::vector<double>& left_goal,
                       const std::vector<double>& right_start,
                       const std::vector<double>& right_goal,
                       double grip_from,
                       double grip_to) {
    const bool use_gripper_l = has_gripper(bot, Side::kLeft);
    const bool use_gripper_r = has_gripper(bot, Side::kRight);
    const auto left_points = trajectory(left_start, left_goal, kMotionTime);
    const auto right_points = trajectory(right_start, right_goal, kMotionTime);
    const auto period = std::chrono::microseconds(2000);
    auto next_tick = Clock::now();
    const std::size_t last = left_points.empty() ? 0 : left_points.size() - 1;
    for (std::size_t index = 0; index < left_points.size(); ++index) {
        if (stop_requested) return false;
        const double ratio = last == 0 ? 0.0 : static_cast<double>(index) / last;
        if (!command(left_points[index].position,
                     left_points[index].velocity,
                     right_points[index].position,
                     right_points[index].velocity,
                     arm.left_state,
                     arm.right_state))
            return false;
        if (use_gripper_l || use_gripper_r) {
            const std::vector<double> grip{grip_from + (grip_to - grip_from) * ratio};
            if (use_gripper_l &&
                bot.low_left_set_end_effector_ctr(grip, {0.0}, {kGripperTau}, arm.left_state) < 1)
                return false;
            if (use_gripper_r &&
                bot.low_right_set_end_effector_ctr(grip, {0.0}, {kGripperTau}, arm.right_state) < 1)
                return false;
        }
        next_tick += period;
        std::this_thread::sleep_until(next_tick);
    }
    return true;
}

void emergency_exit(carm::CArmDualBot& bot) {
    // 急停是非 low 接口：必须先退出 Low Mode 才能调用。
    // 全程不下使能（机械臂无抱闸，下使能会下坠）。
    bot.set_low_mode(false);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    bot.emergency_stop();
}

// 单独设置左右臂 Low Mode 安全参数。非必须：不调用时使用控制器当前默认安全参数，
// 控制流程（进入 Low Mode -> 复位/使能 -> 回到起点 -> 控制）不依赖本函数。
// 如需自定义安全阈值，可在进入 Low Mode 后、复位前调用一次。
bool set_low_safety(carm::CArmDualBot& bot) {
    for (Side side : {Side::kLeft, Side::kRight}) {
        carm::LowSafetyParams updates;
        updates.low_watchdog_timeout = kWatchdogTimeout;
        updates.low_pos_gap_limit = kPosGapLimit;
        updates.low_vel_gap_limit = kVelGapLimit;
        updates.low_tau_limit = kTauLimit;
        carm::LowSafetyParams current;
        if (!low_set_safety_params(bot, side, updates, current)) return false;
    }
    return true;
}

}  // namespace

// 1. 完整 PV 位置/速度控制示例（左右臂同步）。
void pv_control(carm::CArmDualBot& bot) {
    DualArm arm;
    arm.left_dof = bot.get_left_config().dof;
    arm.right_dof = bot.get_right_config().dof;
    if (arm.left_dof <= 0 || arm.right_dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    stop_requested = 0;
    try {
        if (!prepare(bot, arm)) {
            emergency_exit(bot);
            return;
        }

        // PV 控制 + 夹爪 PF：三个来回，去程张开、回程闭合。
        if ((has_gripper(bot, Side::kLeft) && bot.low_left_set_end_effector_mode(kEeffPfMode) < 1) ||
            (has_gripper(bot, Side::kRight) && bot.low_right_set_end_effector_mode(kEeffPfMode) < 1))
            return emergency_exit(bot);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        auto pv_command = [&](const std::vector<double>& lp,
                              const std::vector<double>& lv,
                              const std::vector<double>& rp,
                              const std::vector<double>& rv,
                              carm::RobotLowData& ls,
                              carm::RobotLowData& rs) {
            return low_pv_command(bot, Side::kLeft, lp, lv, ls) &&
                   low_pv_command(bot, Side::kRight, rp, rv, rs);
        };

        for (int round = 0; round < kRoundTrips; ++round) {
            if (stop_requested) break;
            if (!move_segment_dual(bot,
                                   arm,
                                   pv_command,
                                   kMotionStart,
                                   kMotionTargetLeft,
                                   kMotionStart,
                                   kMotionTargetRight,
                                   kGripperClose,
                                   kGripperOpen))
                break;
            if (!move_segment_dual(bot,
                                   arm,
                                   pv_command,
                                   kMotionTargetLeft,
                                   kMotionStart,
                                   kMotionTargetRight,
                                   kMotionStart,
                                   kGripperOpen,
                                   kGripperClose))
                break;
        }

        emergency_exit(bot);
    } catch (...) {
        emergency_exit(bot);
    }
}

// 2. 完整 MIT 位置/速度/力矩综合控制示例（左右臂同步）。
void mit_control(carm::CArmDualBot& bot) {
    DualArm arm;
    arm.left_dof = bot.get_left_config().dof;
    arm.right_dof = bot.get_right_config().dof;
    if (arm.left_dof <= 0 || arm.right_dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    stop_requested = 0;
    try {
        if (!prepare(bot, arm)) {
            emergency_exit(bot);
            return;
        }

        // MIT 控制：tau=M*qdd+C+G，kp/kd 分别为刚度和阻尼。
        for (Side side : {Side::kLeft, Side::kRight}) {
            if (!low_set_robot_mode(bot, side, kMitMode)) {
                emergency_exit(bot);
                return;
            }
        }
        if ((has_gripper(bot, Side::kLeft) && bot.low_left_set_end_effector_mode(kEeffPfMode) < 1) ||
            (has_gripper(bot, Side::kRight) && bot.low_right_set_end_effector_mode(kEeffPfMode) < 1))
            return emergency_exit(bot);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        const std::vector<double>& left_kp = kMitKpD7;   // Nm/rad
        const std::vector<double>& left_kd = kMitKdD7;   // Nm*s/rad
        const std::vector<double>& right_kp = kMitKpD7;  // Nm/rad
        const std::vector<double>& right_kd = kMitKdD7;  // Nm*s/rad

        // 前馈力矩由控制器内部计算：m_force/c_force/g_force 分别为惯性/科氏/重力补偿系数
        auto mit_command = [&](const std::vector<double>& lp,
                               const std::vector<double>& lv,
                               const std::vector<double>& rp,
                               const std::vector<double>& rv,
                               carm::RobotLowData& ls,
                               carm::RobotLowData& rs) {
            return low_mit_command(bot,
                                   Side::kLeft,
                                   lp,
                                   lv,
                                   std::vector<double>(arm.left_dof, 0.0),
                                   left_kp,
                                   left_kd,
                                   ls,
                                   0.0,
                                   0.0,
                                   1.0,
                                   0.0) &&
                   low_mit_command(bot,
                                   Side::kRight,
                                   rp,
                                   rv,
                                   std::vector<double>(arm.right_dof, 0.0),
                                   right_kp,
                                   right_kd,
                                   rs,
                                   0.0,
                                   0.0,
                                   1.0,
                                   0.0);
        };

        for (int round = 0; round < kRoundTrips; ++round) {
            if (stop_requested) break;
            if (!move_segment_dual(bot,
                                   arm,
                                   mit_command,
                                   kMotionStart,
                                   kMotionTargetLeft,
                                   kMotionStart,
                                   kMotionTargetRight,
                                   kGripperClose,
                                   kGripperOpen))
                break;
            if (!move_segment_dual(bot,
                                   arm,
                                   mit_command,
                                   kMotionTargetLeft,
                                   kMotionStart,
                                   kMotionTargetRight,
                                   kMotionStart,
                                   kGripperOpen,
                                   kGripperClose))
                break;
        }

        emergency_exit(bot);
    } catch (...) {
        emergency_exit(bot);
    }
}

// 3. 完整 CURRENT 重力补偿拖动控制示例（左右臂同步）。
void drag_control(carm::CArmDualBot& bot) {
    DualArm arm;
    arm.left_dof = bot.get_left_config().dof;
    arm.right_dof = bot.get_right_config().dof;
    if (arm.left_dof <= 0 || arm.right_dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    stop_requested = 0;
    try {
        if (!prepare(bot, arm)) {
            emergency_exit(bot);
            return;
        }

        // CURRENT 模式只下发重力补偿力矩，操作者可拖动机械臂；夹爪同样重力补偿。
        for (Side side : {Side::kLeft, Side::kRight}) {
            if (!low_set_robot_mode(bot, side, kCurrentMode)) {
                emergency_exit(bot);
                return;
            }
        }
        const bool use_gripper_l = has_gripper(bot, Side::kLeft);
        const bool use_gripper_r = has_gripper(bot, Side::kRight);
        if ((use_gripper_l && bot.low_left_set_end_effector_mode(kEeffPfMode) < 1) ||
            (use_gripper_r && bot.low_right_set_end_effector_mode(kEeffPfMode) < 1))
            return emergency_exit(bot);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        std::cout << "拖动控制进行中，按 Ctrl+C 结束。\n";
        const auto period = std::chrono::microseconds(2000);
        auto next_tick = Clock::now();
        while (!stop_requested) {
            // CURRENT 模式：零前馈力矩 + 重力补偿 g_force + 摩擦补偿 fric_force
            if (!low_current_command(bot,
                                     Side::kLeft,
                                     std::vector<double>(arm.left_dof, 0.0),
                                     arm.left_state,
                                     0.0,
                                     0.0,
                                     1.0,
                                     1.0) ||
                !low_current_command(bot,
                                     Side::kRight,
                                     std::vector<double>(arm.right_dof, 0.0),
                                     arm.right_state,
                                     0.0,
                                     0.0,
                                     1.0,
                                     1.0)) {
                emergency_exit(bot);
                return;
            }
            // 夹爪零力矩（有夹爪才下发）
            if ((use_gripper_l &&
                 bot.low_left_set_end_effector_ctr({0.0}, {0.0}, {0.0}, arm.left_state) < 1) ||
                (use_gripper_r &&
                 bot.low_right_set_end_effector_ctr({0.0}, {0.0}, {0.0}, arm.right_state) < 1))
                return emergency_exit(bot);
            next_tick += period;
            std::this_thread::sleep_until(next_tick);
        }

        emergency_exit(bot);
    } catch (...) {
        emergency_exit(bot);
    }
}

// 4. 完整 PF 位置/力矩混合控制示例（左右臂同步）。
void pf_control(carm::CArmDualBot& bot) {
    DualArm arm;
    arm.left_dof = bot.get_left_config().dof;
    arm.right_dof = bot.get_right_config().dof;
    if (arm.left_dof <= 0 || arm.right_dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    stop_requested = 0;
    try {
        if (!prepare(bot, arm)) {
            emergency_exit(bot);
            return;
        }

        // PF 模式 + 夹爪 PF：三个来回，去程张开、回程闭合。
        for (Side side : {Side::kLeft, Side::kRight}) {
            if (!low_set_robot_mode(bot, side, kPfMode)) {
                emergency_exit(bot);
                return;
            }
        }
        if ((has_gripper(bot, Side::kLeft) && bot.low_left_set_end_effector_mode(kEeffPfMode) < 1) ||
            (has_gripper(bot, Side::kRight) && bot.low_right_set_end_effector_mode(kEeffPfMode) < 1))
            return emergency_exit(bot);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        // 前馈力矩由控制器内部计算：m_force/c_force/g_force 分别为惯性/科氏/重力补偿系数
        auto pf_command = [&](const std::vector<double>& lp,
                              const std::vector<double>& lv,
                              const std::vector<double>& rp,
                              const std::vector<double>& rv,
                              carm::RobotLowData& ls,
                              carm::RobotLowData& rs) {
            return low_pf_command(bot,
                                  Side::kLeft,
                                  lp,
                                  lv,
                                  std::vector<double>(arm.left_dof, 0.0),
                                  ls,
                                  1.0,
                                  1.0,
                                  1.0,
                                  0.0) &&
                   low_pf_command(bot,
                                  Side::kRight,
                                  rp,
                                  rv,
                                  std::vector<double>(arm.right_dof, 0.0),
                                  rs,
                                  1.0,
                                  1.0,
                                  1.0,
                                  0.0);
        };

        for (int round = 0; round < kRoundTrips; ++round) {
            if (stop_requested) break;
            if (!move_segment_dual(bot,
                                   arm,
                                   pf_command,
                                   kMotionStart,
                                   kMotionTargetLeft,
                                   kMotionStart,
                                   kMotionTargetRight,
                                   kGripperClose,
                                   kGripperOpen))
                break;
            if (!move_segment_dual(bot,
                                   arm,
                                   pf_command,
                                   kMotionTargetLeft,
                                   kMotionStart,
                                   kMotionTargetRight,
                                   kMotionStart,
                                   kGripperOpen,
                                   kGripperClose))
                break;
        }

        emergency_exit(bot);
    } catch (...) {
        emergency_exit(bot);
    }
}

// 5. 低层运动学 / 雅可比 / 零空间 / 伺服状态查询示例（左右臂）。
void kine_demo(carm::CArmDualBot& bot) {
    DualArm arm;
    arm.left_dof = bot.get_left_config().dof;
    arm.right_dof = bot.get_right_config().dof;
    if (arm.left_dof <= 0 || arm.right_dof <= 0) throw std::runtime_error("无法获取机械臂自由度");

    if (bot.low_left_refresh(arm.left_state) < 1 || bot.low_right_refresh(arm.right_state) < 1) {
        std::cerr << "刷新底层状态失败。\n";
        return;
    }
    std::vector<double> left_pos = arm.left_state.joint_pos;
    std::vector<double> right_pos = arm.right_state.joint_pos;
    if (left_pos.size() < static_cast<std::size_t>(arm.left_dof))
        left_pos.assign(arm.left_dof, 0.0);
    if (right_pos.size() < static_cast<std::size_t>(arm.right_dof))
        right_pos.assign(arm.right_dof, 0.0);

    // 1. 伺服状态
    carm::ServoStatus ls, rs;
    if (bot.low_left_get_servo_status(ls) >= 1 && bot.low_right_get_servo_status(rs) >= 1) {
        std::cout << "左臂伺服状态 dof=" << ls.dof << "，右臂 dof=" << rs.dof << "\n";
    }

    // 2. 正运动学
    std::array<double, 7> lp{}, rp{};
    if (bot.low_left_get_forward_kine(left_pos, lp) >= 1 &&
        bot.low_right_get_forward_kine(right_pos, rp) >= 1) {
        std::cout << "左臂正解：";
        for (double v : lp) std::cout << v << " ";
        std::cout << "\n";
        std::cout << "右臂正解：";
        for (double v : rp) std::cout << v << " ";
        std::cout << "\n";
    }

    // 3. 逆运动学（以正解位姿为目标，当前关节角为参考）
    std::vector<double> lj, rj;
    if (bot.low_left_get_inverse_kine(lp, left_pos, lj) >= 1) {
        std::cout << "左臂逆解：";
        for (double v : lj) std::cout << v << " ";
        std::cout << "\n";
    }
    if (bot.low_right_get_inverse_kine(rp, right_pos, rj) >= 1) {
        std::cout << "右臂逆解：";
        for (double v : rj) std::cout << v << " ";
        std::cout << "\n";
    }

    // 4. 雅可比矩阵
    int lt = -1, rt = -1;
    carm::RobotMatrix ljac, rjac;
    if (bot.low_left_get_jacobian(left_pos, lt, ljac) >= 1)
        std::cout << "左臂雅可比(" << ljac.rows << "x" << ljac.cols << ")\n";
    if (bot.low_right_get_jacobian(right_pos, rt, rjac) >= 1)
        std::cout << "右臂雅可比(" << rjac.rows << "x" << rjac.cols << ")\n";

    // 5. 零空间矩阵
    int lt2 = -1, rt2 = -1;
    carm::RobotMatrix lns, rns;
    if (bot.low_left_get_nullspace(left_pos, 0.001, lt2, lns) >= 1)
        std::cout << "左臂零空间(" << lns.rows << "x" << lns.cols << ")\n";
    if (bot.low_right_get_nullspace(right_pos, 0.001, rt2, rns) >= 1)
        std::cout << "右臂零空间(" << rns.rows << "x" << rns.cols << ")\n";

    // 6. 动力学（惯性/科氏/重力/摩擦）
    const TrajectoryPoint lpoint{left_pos,
                                 std::vector<double>(arm.left_dof, 0.0),
                                 std::vector<double>(arm.left_dof, 0.0)};
    const TrajectoryPoint rpoint{right_pos,
                                 std::vector<double>(arm.right_dof, 0.0),
                                 std::vector<double>(arm.right_dof, 0.0)};
    std::vector<double> li, lc, lg, lf, ri, rc, rg, rf;
    if (low_get_dynamics(bot, Side::kLeft, lpoint, li, lc, lg, lf) &&
        low_get_dynamics(bot, Side::kRight, rpoint, ri, rc, rg, rf)) {
        std::cout << "左臂重力项：";
        for (double v : lg) std::cout << v << " ";
        std::cout << "\n";
        std::cout << "右臂重力项：";
        for (double v : rg) std::cout << v << " ";
        std::cout << "\n";
    }
}

// 6. 低层末端执行器控制示例（左右臂）。
void eeff_demo(carm::CArmDualBot& bot) {
    DualArm arm;
    arm.left_dof = bot.get_left_config().dof;
    arm.right_dof = bot.get_right_config().dof;
    if (arm.left_dof <= 0 || arm.right_dof <= 0) throw std::runtime_error("无法获取机械臂自由度");
    const bool use_gripper_l = has_gripper(bot, Side::kLeft);
    const bool use_gripper_r = has_gripper(bot, Side::kRight);
    if (!use_gripper_l && !use_gripper_r) {
        std::cout << "未检测到已使能的夹爪，跳过末端执行器控制示例。\n";
        return;
    }
    stop_requested = 0;
    try {
        if (bot.set_low_mode(true) < 1) return emergency_exit(bot);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        if (bot.low_left_reset(20) < 1 || bot.low_right_reset(20) < 1) return emergency_exit(bot);
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
        if (bot.low_left_set_servo_enable(true) < 1 || bot.low_right_set_servo_enable(true) < 1)
            return emergency_exit(bot);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));

        if ((use_gripper_l && bot.low_left_set_end_effector_mode(kEeffPfMode) < 1) ||
            (use_gripper_r && bot.low_right_set_end_effector_mode(kEeffPfMode) < 1)) {
            std::cerr << "设置末端执行器模式失败。\n";
            return emergency_exit(bot);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));

        std::cout << "左右末端执行器循环控制中，按 Ctrl+C 提前结束。\n";
        const int sample_count = static_cast<int>(3.0 / kControlPeriod);
        const auto period = std::chrono::microseconds(2000);
        auto next_tick = Clock::now();
        for (int i = 0; i < sample_count; ++i) {
            if (stop_requested) break;
            if ((use_gripper_l &&
                 bot.low_left_set_end_effector_ctr(
                         {kGripperClose}, {0.0}, {kGripperTau}, arm.left_state) < 1) ||
                (use_gripper_r &&
                 bot.low_right_set_end_effector_ctr(
                         {kGripperClose}, {0.0}, {kGripperTau}, arm.right_state) < 1))
                break;
            next_tick += period;
            std::this_thread::sleep_until(next_tick);
        }

        emergency_exit(bot);
    } catch (...) {
        emergency_exit(bot);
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
        carm::CArmDualBot bot(ip, kServerPort, kConnectTimeout);
        if (!bot.is_connected()) {
            if (bot.connect(ip, kServerPort, kConnectTimeout) < 1) {
                std::cerr << "连接失败。\n";
                return 1;
            }
        }
        if (mode == "pv") {
            pv_control(bot);
        } else if (mode == "mit") {
            mit_control(bot);
        } else if (mode == "drag") {
            drag_control(bot);
        } else if (mode == "pf") {
            pf_control(bot);
        } else if (mode == "kine") {
            kine_demo(bot);
        } else if (mode == "eeff") {
            eeff_demo(bot);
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
