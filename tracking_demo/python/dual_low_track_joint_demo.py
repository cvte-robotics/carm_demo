#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双臂 Low Mode 关节跟踪示例（五次多项式轨迹，高频下发）。

在单臂 low_track_joint_demo 基础上扩展为双臂版本：左右臂同时进入 Low Mode，
分别以五次多项式轨迹跟踪各自的关节目标（与 dual_low_mode_demo 的目标一致），
在 Low Mode 下以固定周期高频下发 PV / MIT 指令。

流程（左右臂同步）：
  连接 -> set_ready -> move_joint 回到轨迹起点 -> 进入 Low Mode -> 复位/使能
  -> 按所选控制模式高频跟踪轨迹 -> 退出 Low Mode -> 急停。

控制模式通过 --mode 选择：
  pv  : 底层 PV 位置/速度控制（low_left/right_pv_command）
  mit : 底层 MIT 位置/速度/力矩控制（low_left/right_mit_command，带重力补偿）

用法:
    python3 dual_low_track_joint_demo.py --ip 10.42.0.101 --mode mit --run
"""
import argparse
import signal
import time

from carm import CArmDualBot
from tracking_traj import build_path, gripper_target

PORT = 8090
PV_MODE = 1
MIT_MODE = 2
EEFF_PF_MODE = 4      # 末端执行器 PF 模式（夹爪正常控制）
GRIPPER_TAU = 2.0     # 夹爪力矩(Nm)

# 轨迹目标关节角：与 hello_world_demo/dual_low_mode_demo.py 的目标一致（D 系列 7 轴）。
MOTION_TARGET_LEFT = [-0.2, 0.2, 0.2, -0.2, 0.2, -0.2, 0.2]
MOTION_TARGET_RIGHT = [-0.2, -0.2, -0.2, -0.2, -0.2, -0.2, -0.2]
# MIT 增益（D 系列 7 轴，逐关节）。
MIT_KP = [100.0, 100.0, 50.0, 50.0, 20.0, 20.0, 20.0]
MIT_KD = [10.0, 10.0, 2.0, 2.0, 1.0, 1.0, 1.0]

STOP = False


def _signal_handler(sig, frame):
    global STOP
    print("\n捕获到 Ctrl+C，正在退出...")
    STOP = True


signal.signal(signal.SIGINT, _signal_handler)
signal.signal(signal.SIGTERM, _signal_handler)

def fit(vec, dof):
    out = [0.0] * dof
    for i in range(min(dof, len(vec))):
        out[i] = vec[i]
    return out


def sleep_until(t):
    delta = t - time.monotonic()
    if delta > 0:
        time.sleep(delta)


def emergency_exit(bot):
    bot.set_low_mode(False)
    time.sleep(0.2)
    bot.emergency_stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ip", default="10.42.0.101", help="控制器 IP 地址")
    parser.add_argument("--port", type=int, default=PORT, help="控制器端口")
    parser.add_argument("--mode", choices=("pv", "mit"), default="mit",
                        help="控制模式：pv | mit")
    parser.add_argument("--rounds", type=int, default=1, help="来回次数")
    parser.add_argument("--duration", type=float, default=3.0, help="单程运动时长(s)")
    parser.add_argument("--period-ms", type=float, default=10.0,
                        help="控制周期(ms)，10ms=100Hz 高频下发")
    parser.add_argument("--run", action="store_true",
                        help="确认完成现场安全检查并允许机械臂运动")
    args = parser.parse_args()
    if not args.run:
        parser.error("完成现场安全检查后必须显式传入 --run")

    bot = CArmDualBot(args.ip, args.port, 1)
    if not bot.is_connected() and bot.connect(args.ip, args.port, 1) < 1:
        print("连接失败。")
        return 1
    if bot.set_ready() < 1:
        print("set_ready 失败。")
        return 1
    time.sleep(1)

    left_dof = int(bot.get_left_config().get("dof", 0)) or 7
    right_dof = int(bot.get_right_config().get("dof", 0)) or 7
    start_l = [0.0] * left_dof
    start_r = [0.0] * right_dof
    target_l = fit(MOTION_TARGET_LEFT, left_dof)
    target_r = fit(MOTION_TARGET_RIGHT, right_dof)
    kp_l = fit(MIT_KP, left_dof)
    kd_l = fit(MIT_KD, left_dof)
    kp_r = fit(MIT_KP, right_dof)
    kd_r = fit(MIT_KD, right_dof)

    # 检测左右臂是否安装且已使能夹爪：有则同步做夹爪开合，否则只控机械臂。
    eeff_cfg_l = bot.get_left_eeff_config() or {}
    eeff_cfg_r = bot.get_right_eeff_config() or {}
    use_gripper_l = bot.get_left_eeff_connect() and bot.get_left_eeff_state() == 1
    use_gripper_r = bot.get_right_eeff_connect() and bot.get_right_eeff_state() == 1
    # 夹爪目标：闭合取上限位(limit)，张开取 0；示例让夹爪从 limit 走到 0。
    upper_l = eeff_cfg_l.get("eeff_upper", []) or []
    upper_r = eeff_cfg_r.get("eeff_upper", []) or []
    gripper_close_l = upper_l[0] if upper_l else 1.5
    gripper_close_r = upper_r[0] if upper_r else 1.5
    gripper_open = 0.0
    print("夹爪：左臂", "已安装并已使能" if use_gripper_l else "未安装或未使能",
          "，右臂", "已安装并已使能" if use_gripper_r else "未安装或未使能")

    # 测试开始前必须用 move_joint 把左右臂都回到轨迹起点（关节零位）。
    print("move_joint 左右臂回到轨迹起点（关节零位）...")
    if bot.move_left_joint(start_l) < 1 or bot.move_right_joint(start_r) < 1:
        print("move_joint 回到起点失败。")
        return 1
    time.sleep(1)

    period = args.period_ms / 1000.0
    path_l = build_path(start_l, target_l, args.duration, period, args.rounds)
    path_r = build_path(start_r, target_r, args.duration, period, args.rounds)
    seg_len = len(path_l) // (2 * args.rounds)  # 单段点数，用于计算夹爪目标
    print(f"轨迹点数={len(path_l)}，控制周期={args.period_ms}ms，模式={args.mode}")

    # 进入 Low Mode：复位 -> 使能 -> 切模式（左右臂）。
    if bot.set_low_mode(True) < 1:
        emergency_exit(bot)
        return 1
    time.sleep(0.2)
    if bot.low_left_reset(20) < 1 or bot.low_right_reset(20) < 1:
        emergency_exit(bot)
        return 1
    time.sleep(1.0)
    if bot.low_left_set_servo_enable(True) < 1 or bot.low_right_set_servo_enable(True) < 1:
        emergency_exit(bot)
        return 1
    time.sleep(0.3)
    robot_mode = PV_MODE if args.mode == "pv" else MIT_MODE
    if bot.low_left_set_robot_mode(robot_mode) < 1 or bot.low_right_set_robot_mode(robot_mode) < 1:
        emergency_exit(bot)
        return 1
    # 有夹爪则设置末端执行器为 PF 模式（正常位置控制）。
    if use_gripper_l and bot.low_left_set_end_effector_mode(EEFF_PF_MODE) < 1:
        emergency_exit(bot)
        return 1
    if use_gripper_r and bot.low_right_set_end_effector_mode(EEFF_PF_MODE) < 1:
        emergency_exit(bot)
        return 1
    time.sleep(0.2)

    # 高频下发轨迹：左右臂每个周期各发一条指令。
    left_state, right_state = {}, {}
    next_tick = time.monotonic()
    print("开始高频关节跟踪（Ctrl+C 提前结束）...")
    for i, (pl, pr) in enumerate(zip(path_l, path_r)):
        if STOP:
            break
        if args.mode == "pv":
            ret_l = bot.low_left_pv_command(pl["pos"], pl["vel"], left_state)
            ret_r = bot.low_right_pv_command(pr["pos"], pr["vel"], right_state)
        else:
            ret_l = bot.low_left_mit_command(pl["pos"], pl["vel"], [0.0] * left_dof,
                                             kp_l, kd_l, left_state,
                                             m_force=0.0, c_force=0.0, g_force=1.0)
            ret_r = bot.low_right_mit_command(pr["pos"], pr["vel"], [0.0] * right_dof,
                                              kp_r, kd_r, right_state,
                                              m_force=0.0, c_force=0.0, g_force=1.0)
        if ret_l < 1 or ret_r < 1:
            print("指令下发失败，停止。")
            break
        # 有夹爪则同步下发夹爪目标：每个来回从 limit(闭合) 走到 0(张开)。
        if use_gripper_l:
            grip = gripper_target(i, seg_len, gripper_close_l, gripper_open)
            if bot.low_left_set_end_effector_ctr([grip], [0.0], [GRIPPER_TAU], left_state) < 1:
                print("左臂夹爪指令下发失败，停止。")
                break
        if use_gripper_r:
            grip = gripper_target(i, seg_len, gripper_close_r, gripper_open)
            if bot.low_right_set_end_effector_ctr([grip], [0.0], [GRIPPER_TAU], right_state) < 1:
                print("右臂夹爪指令下发失败，停止。")
                break
        next_tick += period
        sleep_until(next_tick)

    emergency_exit(bot)
    bot.disconnect()
    print("示例执行完成。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
