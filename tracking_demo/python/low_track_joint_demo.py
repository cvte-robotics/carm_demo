#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单臂 Low Mode 关节跟踪示例（五次多项式轨迹，高频下发）。

用五次多项式（端点速度/加速度为零）生成一条关节空间轨迹，起始点为关节零位，
目标点为 low_mode_demo 的 kMotionTarget（[1.0, 1.5, -1.5, 1.0, -1.0, 1.0]），
在 Low Mode 下以固定周期高频下发 PV / MIT 指令完成关节跟踪，模拟需要高频
跟踪的路径（如视觉伺服、遥操作回放等场景）。

流程：
  连接 -> set_ready -> move_joint 回到轨迹起点 -> 进入 Low Mode -> 复位/使能
  -> 按所选控制模式高频跟踪轨迹 -> 退出 Low Mode -> 急停。

控制模式通过 --mode 选择：
  pv  : 底层 PV 位置/速度控制（low_pv_command）
  mit : 底层 MIT 位置/速度/力矩控制（low_mit_command，带重力补偿）

用法:
    python3 low_track_joint_demo.py --ip 10.42.0.101 --mode mit --run
"""
import argparse
import signal
import time

from carm import CArmSingleCol
from tracking_traj import build_path, gripper_target

PORT = 8090
PV_MODE = 1
MIT_MODE = 2
EEFF_PF_MODE = 4      # 末端执行器 PF 模式（夹爪正常控制）
GRIPPER_TAU = 2.0     # 夹爪力矩(Nm)

# 轨迹目标关节角：与 hello_world_demo/low_mode_demo.py 的 MOTION_TARGET 一致（A 系列 6 轴）。
MOTION_TARGET = [1.0, 1.5, -1.5, 1.0, -1.0, 1.0]
# MIT 位置增益(kp, Nm/rad)与阻尼(kd, Nm*s/rad)，逐关节可调。
MIT_KP = [80.0, 80.0, 80.0, 50.0, 50.0, 50.0]
MIT_KD = [5.0, 5.0, 5.0, 1.0, 1.0, 1.0]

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
    """按绝对时间睡到 t，避免累积误差。"""
    delta = t - time.monotonic()
    if delta > 0:
        time.sleep(delta)


def emergency_exit(arm):
    """退出 Low Mode 并急停（急停是非 low 接口，必须先退出 Low Mode）。"""
    arm.set_low_mode(False)
    time.sleep(0.2)
    arm.emergency_stop()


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

    arm = CArmSingleCol(args.ip, args.port, 1)
    if not arm.is_connected() and arm.connect(args.ip, args.port, 1) < 1:
        print("连接失败。")
        return 1
    if arm.set_ready() < 1:
        print("set_ready 失败。")
        return 1
    time.sleep(1)

    dof = int(arm.get_config().get("dof", 0)) or 6
    start = [0.0] * dof
    target = fit(MOTION_TARGET, dof)
    kp = fit(MIT_KP, dof)
    kd = fit(MIT_KD, dof)

    # 检测是否安装且已使能夹爪：有则同步做夹爪开合，否则只控机械臂。
    eeff_cfg = arm.get_eeff_config() or {}
    use_gripper = arm.get_eeff_connect() and arm.get_eeff_state() == 1
    # 夹爪目标：闭合取上限位(limit)，张开取 0；示例让夹爪从 limit 走到 0。
    eeff_upper = eeff_cfg.get("eeff_upper", []) or []
    gripper_close = eeff_upper[0] if eeff_upper else 1.5  # 限位（闭合）
    gripper_open = 0.0                                     # 张开
    print("夹爪：", "已安装并已使能" if use_gripper else "未安装或未使能，仅关节跟踪")

    # 测试开始前必须用 move_joint 回到测试路径的起始点（关节零位）。
    print("move_joint 回到轨迹起点（关节零位）...")
    if arm.move_joint(start) < 1:
        print("move_joint 回到起点失败。")
        return 1
    time.sleep(1)

    period = args.period_ms / 1000.0
    path = build_path(start, target, args.duration, period, args.rounds)
    seg_len = len(path) // (2 * args.rounds)  # 单段点数，用于计算夹爪目标
    print(f"轨迹点数={len(path)}，控制周期={args.period_ms}ms，模式={args.mode}")

    # 进入 Low Mode：复位 -> 使能 -> 切模式。
    if arm.set_low_mode(True) < 1:
        emergency_exit(arm)
        return 1
    time.sleep(0.2)
    if arm.low_reset(20) < 1:
        emergency_exit(arm)
        return 1
    time.sleep(1.0)
    if arm.low_set_servo_enable(True) < 1:
        emergency_exit(arm)
        return 1
    time.sleep(0.3)
    robot_mode = PV_MODE if args.mode == "pv" else MIT_MODE
    if arm.low_set_robot_mode(robot_mode) < 1:
        emergency_exit(arm)
        return 1
    # 有夹爪则设置末端执行器为 PF 模式（正常位置控制）。
    if use_gripper and arm.low_set_end_effector_mode(EEFF_PF_MODE) < 1:
        emergency_exit(arm)
        return 1
    time.sleep(0.2)

    # 高频下发轨迹：PV 直接下发位置/速度；MIT 额外带 kp/kd 与重力补偿。
    state = {}
    next_tick = time.monotonic()
    print("开始高频关节跟踪（Ctrl+C 提前结束）...")
    for i, p in enumerate(path):
        if STOP:
            break
        if args.mode == "pv":
            ret = arm.low_pv_command(p["pos"], p["vel"], state)
        else:
            ret = arm.low_mit_command(p["pos"], p["vel"], [0.0] * dof, kp, kd, state,
                                      m_force=0.0, c_force=0.0, g_force=1.0)
        if ret < 1:
            print("指令下发失败，停止。")
            break
        # 有夹爪则同步下发夹爪目标：每个来回从 limit(闭合) 走到 0(张开)。
        if use_gripper:
            grip = gripper_target(i, seg_len, gripper_close, gripper_open)
            if arm.low_set_end_effector_ctr([grip], [0.0], [GRIPPER_TAU], state) < 1:
                print("夹爪指令下发失败，停止。")
                break
        next_tick += period
        sleep_until(next_tick)

    # 退出 Low Mode 并急停（全程不下使能，机械臂无抱闸）。
    emergency_exit(arm)
    arm.disconnect()
    print("示例执行完成。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
