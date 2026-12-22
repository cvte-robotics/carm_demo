/**
 * @file quintic_traj.h
 * @brief 五次多项式（Quintic）轨迹工具，供 tracking_demo 各示例复用。
 *
 * 采用「端点位置连续、端点速度与加速度均为零」的五次多项式：
 *   s(u)      = 10*u^3 - 15*u^4 + 6*u^5        (u = t/T, u∈[0,1])
 *   s'(u)     = (30*u^2 - 60*u^3 + 30*u^4) / T
 *   s''(u)    = (60*u - 180*u^2 + 120*u^3) / T^2
 *
 * 该曲线保证起止时刻速度/加速度平滑为零，适合用来模拟需要高频下发的跟踪轨迹。
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

namespace traj {

/// 把 u 限制到 [0,1]（不依赖 C++17 的 std::clamp，兼容更多编译环境）。
inline double clamp01(double u) {
    return u < 0.0 ? 0.0 : (u > 1.0 ? 1.0 : u);
}

/// 轨迹采样点：位置 / 速度 / 加速度（各维度与关节自由度一致）。
struct Point {
    std::vector<double> pos;  ///< 位置 (rad 或 m)
    std::vector<double> vel;  ///< 速度 (rad/s 或 m/s)
    std::vector<double> acc;  ///< 加速度 (rad/s^2 或 m/s^2)
};

/// 单自由度五次多项式位置系数 s(u)。
inline double blend_pos(double u) {
    u = clamp01(u);
    const double u2 = u * u, u3 = u2 * u, u4 = u3 * u, u5 = u4 * u;
    return 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
}

/// 单自由度五次多项式速度系数 s'(u)（含 1/T 归一化）。
inline double blend_vel(double u, double duration) {
    u = clamp01(u);
    const double u2 = u * u, u3 = u2 * u, u4 = u3 * u;
    return (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / duration;
}

/// 单自由度五次多项式加速度系数 s''(u)（含 1/T^2 归一化）。
inline double blend_acc(double u, double duration) {
    u = clamp01(u);
    const double u2 = u * u, u3 = u2 * u;
    return (60.0 * u - 180.0 * u2 + 120.0 * u3) / (duration * duration);
}

/// 逐维度做 start -> goal 的五次插值，elapsed 为已运行时间、duration 为总时长。
inline Point interpolate(const std::vector<double>& start,
                         const std::vector<double>& goal,
                         double elapsed,
                         double duration) {
    const double u = clamp01(elapsed / duration);
    const std::size_t n = start.size();
    Point p;
    p.pos.resize(n);
    p.vel.resize(n);
    p.acc.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        const double delta = goal[i] - start[i];
        p.pos[i] = start[i] + delta * blend_pos(u);
        p.vel[i] = delta * blend_vel(u, duration);
        p.acc[i] = delta * blend_acc(u, duration);
    }
    return p;
}

/// 以 period 秒为采样周期，生成 start -> goal 的完整五次轨迹（含起点与终点）。
inline std::vector<Point> trajectory(const std::vector<double>& start,
                                     const std::vector<double>& goal,
                                     double duration,
                                     double period) {
    const int sample_count = static_cast<int>(std::ceil(duration / period));
    std::vector<Point> points;
    points.reserve(sample_count + 1);
    for (int i = 0; i <= sample_count; ++i) {
        const double elapsed = std::min(i * period, duration);
        points.push_back(interpolate(start, goal, elapsed, duration));
    }
    return points;
}

/// 生成 rounds 个来回（start -> goal -> start）的完整跟踪路径。
inline std::vector<Point> build_path(const std::vector<double>& start,
                                     const std::vector<double>& goal,
                                     double duration,
                                     double period,
                                     int rounds) {
    std::vector<Point> path;
    for (int round = 0; round < rounds; ++round) {
        auto forward = trajectory(start, goal, duration, period);
        auto backward = trajectory(goal, start, duration, period);
        path.insert(path.end(), forward.begin(), forward.end());
        path.insert(path.end(), backward.begin(), backward.end());
    }
    return path;
}

/// 计算夹爪目标位置：每个来回在 close（限位，闭合）与 open（0，张开）之间线性往返。
/// @param index   路径点下标（对应 build_path 返回的扁平路径）
/// @param seg_len 单段（start -> goal）的点数
inline double gripper_target(int index, int seg_len, double close, double open) {
    const int seg = index / seg_len;
    const int within = index % seg_len;
    const double ratio = (seg_len <= 1) ? 0.0 : static_cast<double>(within) / (seg_len - 1);
    return (seg % 2 == 0) ? close + (open - close) * ratio   // 去程：limit -> 0
                          : open + (close - open) * ratio;   // 回程：0 -> limit
}

}  // namespace traj
