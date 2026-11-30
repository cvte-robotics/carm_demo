/**
 * @file takeover_demo.h
 * @author huangyujun@cvte.com
 * @brief 接管遥操作 demo 运行入口（双臂 / 四臂通用）
 * @copyright Copyright (c) 2026 CVTE
 */
#pragma once

#include <string>

#include "carm_takeover_teleop.h"

/**
 * @brief 运行一个接管遥操作 demo：初始化、进入遥操、键盘切换与回放控制。
 * @param cfg         臂对配置（1 对 = 双臂，2 对 = 四臂）
 * @param arm_count   回放注入的臂对数
 * @param replay_path rec.jsonl 回放路径，空表示不启用
 * @return 进程退出码
 */
int runTakeoverDemo(const CArmTakeoverTeleop::Config& cfg,
                    int arm_count,
                    const std::string& replay_path);
