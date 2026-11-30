#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "arm_control_sdk/data_type_def.h"

// Map an end-effector position from the master's limits to the slave's limits.
inline double map_gripper_position(const carm::EndEffectorConfig& master_config,
                                   const carm::EndEffectorConfig& slave_config,
                                   const std::vector<double>& master_positions) {
    if (slave_config.limit_lower.empty() || slave_config.limit_upper.empty()) return 0.0;
    const double slave_lower = slave_config.limit_lower.front();
    const double slave_upper = slave_config.limit_upper.front();
    if (master_config.limit_lower.empty() || master_config.limit_upper.empty() ||
        master_positions.empty())
        return slave_lower;
    const double master_lower = master_config.limit_lower.front();
    const double master_upper = master_config.limit_upper.front();
    if (!std::isfinite(master_positions.front()) || !std::isfinite(master_lower) ||
        !std::isfinite(master_upper) || !std::isfinite(slave_lower) ||
        !std::isfinite(slave_upper) || master_upper <= master_lower || slave_upper < slave_lower) {
        return slave_lower;
    }

    const double normalized = std::clamp(
            (master_positions.front() - master_lower) / (master_upper - master_lower), 0.0, 1.0);
    return slave_lower + normalized * (slave_upper - slave_lower);
}

// Indices whose signs change when mirroring joint and Cartesian targets.
inline constexpr std::array<std::size_t, 3> kJointMirrorIndices{0, 3, 5};
inline constexpr std::array<std::size_t, 3> kPoseMirrorIndices{1, 3, 5};

inline void mirror_joint_target(std::vector<double>& target) {
    if (target.size() != 6) return;
    for (const auto index : kJointMirrorIndices) target[index] = -target[index];
}

inline void mirror_pose_target(std::vector<double>& target) {
    if (target.size() <= kPoseMirrorIndices.back()) return;
    for (const auto index : kPoseMirrorIndices) target[index] = -target[index];
}
