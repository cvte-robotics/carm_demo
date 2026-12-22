#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单臂位姿跟踪（track_pose）示例（五次多项式笛卡尔轨迹，高频下发）。

用五次多项式生成一条笛卡尔空间位姿轨迹：起始位姿为 move_joint 回零后的当前
法兰位姿，目标位姿在此基础上平移 (--dx, --dy, --dz)（默认 +Z 0.10m），姿态保持
不变。随后以固定周期高频调用 track_pose 完成位姿跟踪，演示高层「实时跟随位姿」接口。

流程：
  连接 -> set_ready -> move_joint 回到轨迹起点 -> 读取起始位姿 -> 生成五次轨迹
  -> 设置控制模式 -> 高频 track_pose 跟踪 -> 停止并恢复位置模式。

控制模式通过 --mode 选择：
  pos : 位置模式（set_control_mode 1）
  mit : MIT 模式（set_control_mode 2，并设置运动参数 kp/kd）

用法:
    python3 track_pose_demo.py --ip 10.42.0.101 --mode mit --run
"""
import argparse
import signal
import time

from carm import CArmSingleCol
from tracking_traj import build_path, gripper_target

PORT = 8090
MODE_POSITION = 1
MODE_MIT = 2

# MIT 增益（A 系列 6 轴，与 track_joint 一致）。
MIT_KP = [80.0, 80.0, 80.0, 50.0, 50.0, 50.0]
MIT_KD = [5.0, 5.0, 5.0, 1.0, 0.2, 0.2]

STOP = False


def _signal_handler(sig, frame):
    global STOP
    print("\n捕获到 Ctrl+C，正在退出...")
    STOP = True


signal.signal(signal.SIGINT, _signal_handler)
signal.signal(signal.SIGTERM, _signal_handler)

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
    parser.add_argument("--dx", type=float, default=0.0, help="目标相对起点 X 平移(m)")
    parser.add_argument("--dy", type=float, default=0.0, help="目标相对起点 Y 平移(m)")
    parser.add_argument("--dz", type=float, default=0.10, help="目标相对起点 Z 平移(m)")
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
    zero = [0.0] * dof

    # 检测是否安装且已使能夹爪：有则同步做夹爪开合，否则只控机械臂。
    eeff_cfg = arm.get_eeff_config() or {}
    use_gripper = arm.get_eeff_connect() and arm.get_eeff_state() == 1
    # 夹爪目标：闭合取上限位(limit)，张开取 0；示例让夹爪从 limit 走到 0。
    eeff_upper = eeff_cfg.get("eeff_upper", []) or []
    gripper_close = eeff_upper[0] if eeff_upper else 1.5  # 限位（闭合）
    gripper_open = 0.0                                     # 张开
    print("夹爪：", "已安装并已使能" if use_gripper else "未安装或未使能，仅位姿跟踪")

    # 测试开始前必须用 move_joint 回到轨迹起点（关节零位）。
    print("move_joint 回到轨迹起点（关节零位）...")
    if arm.move_joint(zero) < 1:
        print("move_joint 回到起点失败。")
        return 1
    time.sleep(1)

    # 读取当前法兰位姿作为轨迹起点，姿态在跟踪过程中保持不变。
    start_pose = arm.get_cart_pose()
    start_pos = start_pose[0:3]
    goal_pos = [start_pose[0] + args.dx, start_pose[1] + args.dy, start_pose[2] + args.dz]
    print(f"起始位姿 (x,y,z)=({start_pos[0]:.4f}, {start_pos[1]:.4f}, {start_pos[2]:.4f})")
    print(f"目标位姿 (x,y,z)=({goal_pos[0]:.4f}, {goal_pos[1]:.4f}, {goal_pos[2]:.4f})")

    # 生成位置上的五次多项式路径（rounds 个来回），姿态四元数保持不变。
    period = args.period_ms / 1000.0
    path = build_path(start_pos, goal_pos, args.duration, period, args.rounds)
    seg_len = len(path) // (2 * args.rounds)  # 单段点数，用于计算夹爪目标
    print(f"轨迹点数={len(path)}，控制周期={args.period_ms}ms，模式={args.mode}")

    # 设置控制模式；MIT 模式下额外设置运动参数 kp/kd。
    mode = MODE_POSITION if args.mode == "pos" else MODE_MIT
    if arm.set_control_mode(mode) < 1:
        print("设置控制模式失败。")
        return 1
    if mode == MODE_MIT:
        arm.set_motion_params(MIT_KP, MIT_KD)
    time.sleep(0.2)

    # 高频 track_pose：把轨迹点位置 + 固定四元数拼成 7 维位姿后下发。
    quat = start_pose[3:7]
    next_tick = time.monotonic()
    print("开始高频位姿跟踪（Ctrl+C 提前结束）...")
    for i, p in enumerate(path):
        if STOP:
            break
        pose = p["pos"][0:3] + quat
        # 有夹爪则随轨迹同步开合（eeff_pos 为夹爪两指间隔），否则不更新夹爪(-1)。
        eeff_pos = gripper_target(i, seg_len, gripper_close, gripper_open) if use_gripper else -1.0
        if arm.track_pose(pose, eeff_pos) < 1:
            print("track_pose 下发失败，停止。")
            break
        next_tick += period
        sleep_until(next_tick)

    # 停止跟踪并恢复位置模式后断开。
    arm.task_stop()
    arm.set_control_mode(MODE_POSITION)
    arm.disconnect()
    print("示例执行完成。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
