/**
 * @file carm_takeover_teleop.cpp
 * @author huangyujun@cvte.com
 * @brief 接管遥操作主功能类实现（双臂 / 四臂通用）
 * @copyright Copyright (c) 2026 CVTE
 */
#include "carm_takeover_teleop.h"

#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <iostream>
#include <utility>

#include "gripper_mapping.h"

namespace {

/// 判定「推理信号是否仍在运行」的时间窗口：超过该时长未收到推理信号，视为已停止。
constexpr std::int64_t kInferenceIdleWindowNs = 1000000000LL;  // 1s

}  // namespace

bool CArmTakeoverTeleop::initialize() {
    const std::size_t n = cfg_.pairs.size();
    if (n == 0) {
        std::cout << "未配置臂对" << std::endl;
        return false;
    }
    pairs_.resize(n);

    std::cout << "夹持力：" << cfg_.clamping_force << "; 镜像："
              << (cfg_.mirror_control ? "是" : "否") << std::endl;

    try {
        for (std::size_t i = 0; i < n; ++i) {
            const auto& pc = cfg_.pairs[i];
            auto& pair = pairs_[i];
            std::cout << "臂对" << i << "：主臂 " << pc.master_ip << " / 从臂 " << pc.slave_ip
                      << std::endl;

            // 主从臂同一 IP（双臂控制器）时主臂用 arm_index=1，否则 0；从臂始终 0
            pair.master = std::make_shared<carm::CArmSingleCol>(
                    pc.master_ip, 8090, 1, pc.master_ip == pc.slave_ip ? 1 : 0);
            pair.slave = std::make_shared<carm::CArmSingleCol>(pc.slave_ip, 8090, 1);

            auto on_err = [this](int code, const std::string& msg) {
                error_flag_ = true;
                if (code == 3001)
                    std::cout << "收到警告, msg = " << msg << std::endl;
                else
                    std::cout << "收到错误, code = " << code << ", msg = " << msg << std::endl;
            };
            pair.master->register_error_cbk("onCarmError", on_err);
            pair.slave->register_error_cbk("onCarmError", on_err);

            if (pair.master->set_ready() != 1 || pair.slave->set_ready() != 1) {
                std::cout << "臂对" << i << " 连接失败，请检查 IP" << std::endl;
                return false;
            }
        }

        sleep(1);

        for (auto& pair : pairs_) {
            pair.master_eeff = pair.master->get_eeff_config();
            pair.slave_eeff = pair.slave->get_eeff_config();
            pair.dof = pair.master->get_config().dof;
            if (pair.dof <= 0) pair.dof = static_cast<int>(pair.master->get_joint_pos().size());
            if (pair.dof <= 0) pair.dof = 6;
        }
    } catch (const std::exception& e) {
        std::cout << "初始化失败: " << e.what() << std::endl;
        return false;
    }

    if (!moveToHomePosition()) {
        std::cout << "初始化同步位置失败" << std::endl;
        return false;
    }
    return true;
}

bool CArmTakeoverTeleop::moveToHomePosition() {
    std::cout << "初始化到安全位置（零位）..." << std::endl;
    for (std::size_t i = 0; i < pairs_.size(); ++i) {
        auto& pair = pairs_[i];
        const auto& pc = cfg_.pairs[i];
        std::vector<double> home(pair.dof, 0.0);

        if (pair.master->move_joint(home, -1, true) < 1) return false;
        if (pair.slave->move_joint(home, -1, true) < 1) return false;

        // 已安装夹爪才设置夹爪，未安装则跳过（避免 set_eeff 报错）
        bool master_has_gripper = pair.master->get_eeff_connect();
        bool slave_has_gripper = pair.slave->get_eeff_connect();
        use_gripper_ = use_gripper_ && master_has_gripper && slave_has_gripper &&
                       pair.master->get_eeff_state() == 1 &&
                       pair.slave->get_eeff_state() == 1;

        if (master_has_gripper)
            pair.master->set_eeff({pc.master_gripper_open}, {0.0}, {cfg_.clamping_force});
        if (slave_has_gripper)
            pair.slave->set_eeff({pc.slave_gripper_open}, {0.0}, {cfg_.clamping_force});
    }
    sleep(1);
    return true;
}

bool CArmTakeoverTeleop::moveJ(int pair_index, const std::vector<double>& joint_target) {
    if (pair_index < 0 || pair_index >= static_cast<int>(pairs_.size())) return false;
    auto& pair = pairs_[pair_index];

    // CArmSingleCol::move_joint(is_sync=true) 内部阻塞至任务完成
    if (pair.master->move_joint(joint_target, -1, true) < 1) {
        std::cerr << "[moveJ] 臂对" << pair_index << " 主臂 move_joint 失败" << std::endl;
        return false;
    }
    if (pair.slave->move_joint(joint_target, -1, true) < 1) {
        std::cerr << "[moveJ] 臂对" << pair_index << " 从臂 move_joint 失败" << std::endl;
        return false;
    }
    return true;
}

bool CArmTakeoverTeleop::switchToTeleop() {
    std::lock_guard<std::mutex> lk(transition_mutex_);
    return switchToTeleopLocked();
}

bool CArmTakeoverTeleop::switchToInference() {
    std::lock_guard<std::mutex> lk(transition_mutex_);
    if (state_ == State::kInference) return true;
    return switchToInferenceLocked();
}

bool CArmTakeoverTeleop::switchToTeleopLocked() {
    if (state_ == State::kTeleop) return true;

    std::cout << "[遥操] 切换到遥操状态：主臂拖动，从臂跟随" << std::endl;
    // 先置闲，让推理数据流停止路由，避免回放持续 tracking 阻塞 task_stop
    state_ = State::kIdle;

    for (std::size_t p = 0; p < pairs_.size(); ++p) {
        auto& pair = pairs_[p];
        pair.master->task_stop();
        pair.slave->task_stop();

        if (pair.master->set_control_mode(3) != 1 || pair.slave->set_control_mode(2) != 1) {
            std::cerr << "[遥操] 臂对" << p << " 设置控制模式失败" << std::endl;
            return false;
        }
    }

    registerTeleopCallbacks();
    state_ = State::kTeleop;
    std::cout << "[遥操] 已进入遥操状态" << std::endl;
    return true;
}

bool CArmTakeoverTeleop::switchToInferenceLocked() {
    if (state_ == State::kInference) return true;

    std::cout << "[推理] 切换到推理状态：模型驱动从臂，主臂镜像跟随" << std::endl;
    releaseTeleopCallbacks();

    for (std::size_t p = 0; p < pairs_.size(); ++p) {
        auto& pair = pairs_[p];
        pair.master->task_stop();
        pair.slave->task_stop();

        if (pair.master->set_control_mode(2) != 1 || pair.slave->set_control_mode(2) != 1) {
            std::cerr << "[推理] 臂对" << p << " 设置控制模式失败" << std::endl;
            return false;
        }
    }

    state_ = State::kInference;
    std::cout << "[推理] 已进入推理状态，等待模型数据流" << std::endl;
    return true;
}

void CArmTakeoverTeleop::registerTeleopCallbacks() {
    for (std::size_t p = 0; p < pairs_.size(); ++p) {
        auto& pair = pairs_[p];
        if (pair.callbacks_registered) continue;

        // 夹爪位置实时缓存（与关节角回调同源，由同一状态更新线程串行派发）
        pair.master->register_eeff_cbk(
                [this, p](double, std::vector<double> eeff_pos, std::vector<double>,
                          std::vector<double>) {
                    pairs_[p].latest_eeff_pos = std::move(eeff_pos);
                });
        // 关节角实时回调：主臂被拖动时把关节角 + 最新夹爪位置路由给从臂
        pair.master->register_joint_cbk(
                [this, p](double, std::vector<double> joint_pos, std::vector<double>,
                          std::vector<double>) {
                    routeMasterToSlave(static_cast<int>(p), joint_pos, pairs_[p].latest_eeff_pos);
                });

        pair.callbacks_registered = true;
    }
}

void CArmTakeoverTeleop::releaseTeleopCallbacks() {
    for (auto& pair : pairs_) {
        if (!pair.callbacks_registered) continue;
        pair.master->release_joint_cbk();
        pair.master->release_eeff_cbk();
        pair.callbacks_registered = false;
    }
}

int CArmTakeoverTeleop::pushInferenceTarget(int pair_index,
                                            const std::vector<double>& joint_target,
                                            const std::vector<double>& gripper_target) {
    noteInferenceSignal();

    if (pair_index < 0 || pair_index >= static_cast<int>(pairs_.size())) return -1;
    if (state_.load() != State::kInference) return -1;
    return routeInferenceToSlave(pair_index, joint_target, gripper_target);
}

void CArmTakeoverTeleop::noteInferenceSignal() {
    last_inference_ns_.store(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count(),
                             std::memory_order_relaxed);
}

bool CArmTakeoverTeleop::inferenceSignalRunning() const {
    const std::int64_t last = last_inference_ns_.load(std::memory_order_relaxed);
    if (last == 0) return false;
    const std::int64_t now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count();
    return (now - last) < kInferenceIdleWindowNs;
}

int CArmTakeoverTeleop::routeMasterToSlave(int pair_index,
                                           const std::vector<double>& joint,
                                           const std::vector<double>& gripper) {
    try {
        auto& pair = pairs_[pair_index];
        double g = -1;
        if (use_gripper_) {
            double mapped = map_gripper_position(pair.master_eeff, pair.slave_eeff, gripper);
            if (mapped >= 0.0) g = mapped;
        }

        std::vector<double> target = joint;
        if (cfg_.mirror_control) mirror_joint_target(target);
        return pair.slave->track_joint(target, g);
    } catch (const std::exception& e) {
        std::cout << "routeMasterToSlave error: " << e.what() << std::endl;
        return -1;
    }
}

int CArmTakeoverTeleop::routeInferenceToSlave(int pair_index,
                                              const std::vector<double>& joint,
                                              const std::vector<double>& gripper) {
    try {
        auto& pair = pairs_[pair_index];
        double g = -1;
        if (use_gripper_ && !gripper.empty()) g = gripper.front();
        int rc = pair.slave->track_joint(joint, g);

        std::vector<double> master_target = joint;
        if (cfg_.mirror_control) mirror_joint_target(master_target);
        pair.master->track_joint(master_target, -1);
        return rc;
    } catch (const std::exception& e) {
        std::cout << "routeInferenceToSlave error: " << e.what() << std::endl;
        return -1;
    }
}

void CArmTakeoverTeleop::shutdown() {
    state_ = State::kIdle;
    releaseTeleopCallbacks();

    std::cout << "退出，臂恢复为位置模式." << std::endl;
    for (auto& pair : pairs_) {
        if (!pair.master || !pair.slave) continue;
        pair.master->task_stop();
        pair.slave->task_stop();
        pair.master->set_control_mode(1);
        pair.slave->set_control_mode(1);
    }
}
