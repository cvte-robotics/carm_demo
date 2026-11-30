#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单臂摇操作 low（底层透传 MIT）版本 —— Python 版（Carm 内核版）。

人拖主臂，从臂用 Low Mode 的 MIT 指令实时跟随主臂的关节角 / 关节速度，
夹爪跟随主臂夹爪位置：
  - 主臂：底层 CURRENT 模式，零前馈力矩 + 重力补偿，可被直接拖拽（backdrivable）；
  - 从臂：底层 MIT 模式，以主臂实际关节角 / 关节速度为 MIT 目标，配合逐关节
    位置刚度 kp 与阻尼 kd 完成跟随；
  - 夹爪：从臂用 low_set_end_effector_ctr 按比例跟随主臂夹爪位置。

启动前先用高层 move_joint 把主从臂同步到零点，再进入 low_mode，避免进入
low_mode 后主从初始偏差导致从臂跳变。

使用 Carm 内核类（不用 CArmSingleCol 包装，避免 low 接口 ok/low 传不出的问题）。

用法:
    python3 low_teleop.py -i 10.42.0.102 -s 10.42.0.101
"""
import argparse
import os
import signal
import sys
import time
from carm import Carm

PORT = 8090
G_FORCE = 1.0              # 重力补偿系数（1.0 = 完全补偿）
GRIPPER_FORCE = 1.0       # 从臂夹爪跟随力（Nm）

# 从臂 6 轴 MIT 跟随增益（>0），逐关节可调；自由度不足时截断、多余补 0
KP_SLAVE = [80.0, 80.0, 80.0, 50.0, 50.0, 50.0]
KD_SLAVE = [5.0, 5.0, 5.0, 1.0, 0.1, 0.1]

# 底层运行模式枚举（与 low_set_robot_mode 文档一致）
MODE_MIT = 2
MODE_CURRENT = 3
EEFF_MODE_POS = 4  # 底层夹爪位置控制模式（与 test_low_sdk 一致）

_ctrl_c = False


def _signal_handler(sig, frame):
    global _ctrl_c
    print("\n捕获到 Ctrl+C，正在退出...")
    _ctrl_c = True


signal.signal(signal.SIGINT, _signal_handler)


def fit_dof(values, dof):
    """把常量数组适配到指定自由度（截断或补零）。"""
    out = [0.0] * dof
    for i in range(min(dof, len(values))):
        out[i] = values[i]
    return out


def low_prepare(carm, mode, cnt=20):
    """进入底层透传模式：low_mode → 复位 → 伺服使能 → 设置运行模式。"""
    if not carm.set_low_mode(True):
        print("  ✗ 进入 low_mode 失败")
        return False
    time.sleep(0.2)
    carm.low_reset(cnt)
    time.sleep(0.3)
    if not carm.low_set_servo_enable(True):
        print("  ✗ 伺服使能失败")
        return False
    time.sleep(0.3)
    carm.low_refresh()
    if not carm.low_set_robot_mode(mode):
        print(f"  ✗ 设置底层运行模式 {mode} 失败")
        return False
    time.sleep(0.2)
    return True


def low_cleanup(carm):
    """退出底层透传模式：下使能 + 关闭 low_mode + 断开。"""
    try:
        carm.low_set_servo_enable(False)
    except Exception:
        pass
    try:
        carm.set_low_mode(False)
    except Exception:
        pass
    carm.disconnect()


def connect_arm(ip, arm_index):
    """连接并等待状态就绪，返回 Carm 实例（失败返回 None）。"""
    carm = Carm(addr=ip, arm_index=arm_index, port=PORT)
    if not carm.connect(ip, PORT, timeout=3):
        print(f"  ✗ 连接 {ip}:{PORT} 失败")
        return None
    for _ in range(30):
        if carm.arm_dof > 0:
            break
        time.sleep(0.1)
    if carm.arm_dof <= 0:
        print(f"  ✗ {ip} 未返回臂自由度信息")
        carm.disconnect()
        return None
    # 预取关节限位与末端配置，避免首次底层指令在控制环内阻塞请求
    carm.get_limits()
    carm.get_eeff_config()
    print(f"  ✓ 已连接 {ip}:{PORT}，arm_index={arm_index}，dof={carm.arm_dof}")
    return carm


def main():
    parser = argparse.ArgumentParser(
        description="单臂摇操作 low —— 底层透传 MIT 模式",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("-i", "--master-ip", default="10.42.0.102", help="主臂 IP")
    parser.add_argument("-s", "--slave-ip", default="10.42.0.101", help="从臂 IP")
    parser.add_argument("-g", "--gripper-scale", type=float, default=1.0,
                        help="夹爪映射比例，缩放主臂夹爪开合（默认 1.0 全量映射）")
    parser.add_argument("-f", "--frequency", type=float, default=200.0,
                        help="控制频率（Hz），默认 200")
    args = parser.parse_args()

    # 双臂控制器（主从同 IP）时主臂为第二臂 arm_index=1，否则均为 0
    master_index = 1 if args.master_ip == args.slave_ip else 0

    dt = 1.0 / args.frequency  # 控制周期（s）

    print(f"连接主臂 {args.master_ip} ...")
    master = connect_arm(args.master_ip, master_index)
    if master is None:
        return 1
    print(f"连接从臂 {args.slave_ip} ...")
    slave = connect_arm(args.slave_ip, 0)
    if slave is None:
        master.disconnect()
        return 1

    # 错误回调：控制器上报错误/警告时停止
    error_flag = [False]

    def on_error(info):
        error_flag[0] = True
        code = info.get("error", 0)
        msg = info.get("errMsg", "")
        if code == 3001:
            print(f"收到警告, msg = {msg}")
        else:
            print(f"收到错误, code = {code}, msg = {msg}")

    master.on_error(on_error)
    slave.on_error(on_error)

    # 复位到高层模式，避免上次异常退出残留 low mode
    master.set_low_mode(False)
    slave.set_low_mode(False)

    dof = master.arm_dof or 6
    print(f"主臂自由度 dof={dof}")

    # 高层复位、上使能，然后用 move_joint 把主从臂同步到零点
    if not master.set_ready() or not slave.set_ready():
        print("✗ set_ready 失败")
        master.disconnect()
        slave.disconnect()
        return 1
    time.sleep(1.0)

    zero = [0.0] * dof
    print("主从臂 move_joint 同步到零点 ...")
    if not master.move_joint(zero, -1, True) or not slave.move_joint(zero, -1, True):
        print("✗ 同步位置失败")
        master.disconnect()
        slave.disconnect()
        return 1
    time.sleep(1.0)

    kp = fit_dof(KP_SLAVE, dof)
    kd = fit_dof(KD_SLAVE, dof)

    print("主臂进入电流拖动模式 ...")
    if not low_prepare(master, MODE_CURRENT):
        low_cleanup(slave)
        return 1
    print("从臂进入 MIT 跟随模式 ...")
    if not low_prepare(slave, MODE_MIT):
        low_cleanup(master)
        return 1

    # 夹爪遥操：从 low 状态读取夹爪连接/使能
    use_gripper = (master.low_gripper_connected and slave.low_gripper_connected
                   and master.low_gripper_enable and slave.low_gripper_enable)
    print(f"夹爪遥操：{'启用' if use_gripper else '未安装或未使能，仅关节跟随'}"
          f"，映射比例={args.gripper_scale}")

    # 从臂夹爪进入位置控制模式，用于跟随主臂夹爪
    if use_gripper:
        if not slave.low_set_end_effector_mode(EEFF_MODE_POS):
            print("✗ 从臂夹爪设置位置模式失败，仅关节跟随")
            use_gripper = False
        time.sleep(0.2)

    print(f"主臂拖动、从臂跟随中（{args.frequency:.0f} Hz）。按 Ctrl+C 退出。")

    time.sleep(0.2)
    master.low_refresh()
    slave.low_refresh()
    time.sleep(0.2)

    next_t = time.monotonic()
    try:
        while not _ctrl_c and not error_flag[0]:
            next_t += dt

            # 1) 主臂电流模式漂浮（零力矩 + 重力补偿），读取其实际关节角 / 速度与夹爪
            master.low_current_command(zero, g_force=G_FORCE)
            pos = master.low_joint_pos
            vel = master.low_joint_vel
            if len(pos) >= dof:
                pos = list(pos[:dof])
                vel = list(vel[:dof]) if len(vel) >= dof else [0.0] * dof

                # 2) 从臂 MIT 跟随主臂实际关节角 / 速度
                slave.low_mit_command(pos, vel, zero, kp, kd, g_force=G_FORCE)

                # 3) 从臂夹爪跟随主臂夹爪位置（直接按比例，直接控电机）
                if use_gripper:
                    gripper_pos = master.low_gripper_pos
                    slave.low_set_end_effector_ctr([args.gripper_scale * gripper_pos],
                                                   [0.0], [GRIPPER_FORCE])

            # 4) 定时
            sleep_s = next_t - time.monotonic()
            if sleep_s > 0:
                time.sleep(sleep_s)
    finally:
        print("\n退出，恢复并断开连接 ...")
        low_cleanup(master)
        low_cleanup(slave)
        print("已退出。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
