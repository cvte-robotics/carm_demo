/**
 * @file carm_takeover_teleop.h
 * @author huangyujun@cvte.com
 * @brief 接管遥操作主功能类（双臂 / 四臂通用）
 * @version 1.0
 * @date 2026-11-10
 * @copyright Copyright (c) 2026 CVTE
 */
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "arm_control_sdk/carm_cobot.h"
#include "arm_control_sdk/data_type_def.h"

/**
 * @brief 接管遥操作管理器：封装 N 对（主臂 + 从臂）的遥操 / 推理逻辑。
 *
 * 两种工作状态由 demo 层（键盘）切换：
 *  - 遥操（Teleop）：人拖主臂，从臂跟随主臂；
 *  - 推理（Inference）：模型数据流驱动从臂，主臂镜像跟随从臂。
 */
class CArmTakeoverTeleop {
public:
    enum class State { kIdle = -1, kTeleop = 0, kInference = 1 };

    struct Config {
        /// 一对臂（主臂 + 从臂）
        struct Pair {
            std::string master_ip;
            std::string slave_ip;
            double master_gripper_open = 0.05;  // 初始化时主臂夹爪张开位置
            double slave_gripper_open = 0.06;   // 初始化时从臂夹爪张开位置
        };
        std::vector<Pair> pairs;       // 臂对列表：1 对 = 双臂，2 对 = 四臂
        double clamping_force = 30.0;  // 夹爪力矩
        bool mirror_control = false;   // 镜像遥操
    };

    explicit CArmTakeoverTeleop(const Config& cfg) : cfg_(cfg) {}
    ~CArmTakeoverTeleop() { shutdown(); }

    /// 连接、上使能并回零
    bool initialize();

    /// 切换到遥操状态：主臂拖动，从臂跟随
    bool switchToTeleop();
    /// 切换到推理状态：模型驱动从臂，主臂镜像跟随
    bool switchToInference();

    State state() const { return state_.load(); }
    bool hasError() const { return error_flag_.load(); }

    /// 最近 1s 内是否收到过推理信号（供切换前 y/n 确认）
    bool inferenceSignalRunning() const;

    /// 模型推理数据流入口：向指定臂对注入目标轨迹，非推理态自动丢弃。
    /// @param pair_index     臂对编号（0 ~ pairs 数量 - 1）
    /// @param joint_target   目标关节角度（弧度）
    /// @param gripper_target 目标夹爪位置（可选，空表示不控制夹爪）
    /// @return 1 成功；-1 状态不允许或参数非法
    int pushInferenceTarget(int pair_index,
                            const std::vector<double>& joint_target,
                            const std::vector<double>& gripper_target = {});

    /// 让指定臂对（主臂 + 从臂）阻塞移动到目标关节角。
    /// @return true 成功；false 参数非法或运动失败
    bool moveJ(int pair_index, const std::vector<double>& joint_target);

    /// 停止并恢复位置模式
    void shutdown();

private:
    struct ArmPair {
        std::shared_ptr<carm::CArmSingleCol> master;
        std::shared_ptr<carm::CArmSingleCol> slave;
        carm::EndEffectorConfig master_eeff;
        carm::EndEffectorConfig slave_eeff;
        int dof = 6;
        std::vector<double> latest_eeff_pos;  // 主臂夹爪位置缓存（由 eeff 回调更新）
        bool callbacks_registered = false;
    };

    // 内部不加锁版本，调用方需持有 transition_mutex_
    bool switchToTeleopLocked();
    bool switchToInferenceLocked();

    /// 在主臂上注册 / 注销关节角 + 夹爪实时回调，用于遥操路由
    void registerTeleopCallbacks();
    void releaseTeleopCallbacks();

    void noteInferenceSignal();
    /// 主臂关节角 / 夹爪实时数据路由到从臂跟随（遥操态）
    int routeMasterToSlave(int pair_index,
                           const std::vector<double>& joint,
                           const std::vector<double>& gripper);
    int routeInferenceToSlave(int pair_index,
                              const std::vector<double>& joint,
                              const std::vector<double>& gripper);

    bool moveToHomePosition();

    Config cfg_;
    std::vector<ArmPair> pairs_;
    std::atomic<State> state_{State::kIdle};
    std::atomic<bool> error_flag_{false};
    std::mutex transition_mutex_;
    std::atomic<std::int64_t> last_inference_ns_{0};
    bool use_gripper_ = true;
};
