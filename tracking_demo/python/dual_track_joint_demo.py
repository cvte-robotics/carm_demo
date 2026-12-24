#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双臂关节跟踪（track_left/right_joint）示例（五次多项式关节轨迹，高频下发）。

在单臂 track_joint_demo 基础上扩展为双臂版本：左右臂各自以 move_joint 回到零位，
用五次多项式生成关节轨迹（目标与 dual_low_mode_demo 一致），随后以固定周期高频调用
track_left_joint / track_right_joint 完成同步关节跟踪。

控制模式通过 --mode 选择：
  pos : 位置模式（set_control_mode 1）
  mit : MIT 模式（set_control_mode 2，并设置左右臂运动参数 kp/kd）

用法:
    python3 dual_track_joint_demo.py --ip 10.42.0.101 --mode mit --run
"""
import argparse
import signal
import time

from carm import CArmDualBot
from tracking_traj import build_path, gripper_target

PORT = 8090
MODE_POSITION = 1
MODE_MIT = 2

# 轨迹目标关节角：与 hello_world_demo/dual_low_mode_demo.py 的目标一致（D 系列 7 轴）。
MOTION_TARGET_LEFT = [-0.2, 0.2, 0.2, -0.2, 0.2, -0.2, 0.2]
MOTION_TARGET_RIGHT = [-0.2, -0.2, -0.2, -0.2, -0.2, -0.2, -0.2]
# MIT 增益（D 系列 7 轴，与 track_joint 一致）。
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
    """把固定长度关节角数组裁剪/补零到实际自由度。"""
    out = [0.0] * dof
    for i in range(min(dof, len(vec))):
        out[i] = vec[i]
    return out


def sleep_until(t):
    delta = t - time.monotonic()
    if delta > 0:
        time.sleep(delta)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--ip", default="10.42.0.101", help="控制器 IP 地址")
    parser.add_argument("--port", type=int, default=PORT, help="控制器端口")
    parser.add_argument("--mode", choices=("pos", "mit"), default="mit",
                        help="控制模式：pos | mit")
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

    # 生成左右臂关节空间的五次多项式路径（rounds 个来回）。
    period = args.period_ms / 1000.0
    path_l = build_path(start_l, target_l, args.duration, period, args.rounds)
    path_r = build_path(start_r, target_r, args.duration, period, args.rounds)
    seg_len = len(path_l) // (2 * args.rounds)  # 单段点数，用于计算夹爪目标
    print(f"轨迹点数={len(path_l)}，控制周期={args.period_ms}ms，模式={args.mode}")

    # 设置控制模式；MIT 模式下额外设置左右臂运动参数 kp/kd。
    mode = MODE_POSITION if args.mode == "pos" else MODE_MIT
    if bot.set_control_mode(mode) < 1:
        print("设置控制模式失败。")
        return 1
    if mode == MODE_MIT:
        bot.set_left_motion_params(kp_l, kd_l)
        bot.set_right_motion_params(kp_r, kd_r)
    time.sleep(0.2)

    # 高频 track_joint：左右臂每周期各下发一条关节指令。
    next_tick = time.monotonic()
    print("开始高频关节跟踪（Ctrl+C 提前结束）...")
    for i, (pl, pr) in enumerate(zip(path_l, path_r)):
        if STOP:
            break
        # 有夹爪则随轨迹同步开合（eeff_pos 为夹爪两指间隔），否则不更新夹爪(-1)。
        eeff_pos_l = gripper_target(i, seg_len, gripper_close_l, gripper_open) if use_gripper_l else -1.0
        eeff_pos_r = gripper_target(i, seg_len, gripper_close_r, gripper_open) if use_gripper_r else -1.0
        if bot.track_left_joint(pl["pos"], eeff_pos_l) < 1 or bot.track_right_joint(pr["pos"], eeff_pos_r) < 1:
            print("track_joint 下发失败，停止。")
            break
        next_tick += period
        sleep_until(next_tick)

    # 停止跟踪并恢复位置模式后断开。
    bot.task_stop()
    bot.set_control_mode(MODE_POSITION)
    bot.disconnect()
    print("示例执行完成。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
