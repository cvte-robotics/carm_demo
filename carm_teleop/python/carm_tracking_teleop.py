#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""单臂摇操作 tracking（跟随）版本 —— 高层 track_joint，Python 版（回调驱动）。

人拖主臂，从臂用高层的 track_joint 实时跟随主臂关节角与夹爪：
  - 主臂：控制模式 3（关节拖动），关节与夹爪均可被操作者直接拖拽；
  - 从臂：控制模式 2（MIT），周期性下发 track_joint 跟随主臂实际关节角，
    夹爪按主从限位映射后一并跟随。

发送函数（track_joint）注册到主臂关节角更新回调里，由状态更新驱动，不再轮询。

对应 C++ 的 carm_tracking_teleop.cpp，使用 CArmSingleCol 类。

用法:
    python3 carm_tracking_teleop.py -i 10.42.0.102 -s 10.42.0.101
"""
import argparse
import os
import signal
import sys
import time
from carm import CArmSingleCol 

PORT = 8090

# 控制模式枚举（与 set_control_mode 文档一致）
MODE_POSITION = 1
MODE_MIT = 2
MODE_DRAG = 3
GRIPPER_FORCE = 20.0       # 从臂夹爪跟随力（N）

# 从臂 6 轴 MIT 跟随增益（>0），逐关节可调；自由度不足时截断、多余补 0
KP_SLAVE = [80.0, 80.0, 80.0, 50.0, 50.0, 50.0]
KD_SLAVE = [5.0, 5.0, 5.0, 1.0, 0.2, 0.2]

_ctrl_c = False


def _signal_handler(sig, frame):
    global _ctrl_c
    print("\n捕获到 Ctrl+C，正在退出...")
    _ctrl_c = True


signal.signal(signal.SIGINT, _signal_handler)
signal.signal(signal.SIGTERM, _signal_handler)

def connect_arm(ip, arm_index):
    """连接单只臂，返回 CArmSingleCol 实例（失败返回 None）。"""
    arm = CArmSingleCol(ip, PORT, 3, arm_index)
    if arm.connect(ip, PORT, 3) != 1:
        print(f"  ✗ 连接 {ip}:{PORT} 失败")
        return None
    print(f"  ✓ 已连接 {ip}:{PORT}，arm_index={arm_index}")
    return arm


def main():
    parser = argparse.ArgumentParser(
        description="单臂摇操作 tracking —— 高层 track_joint（回调驱动）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("-i", "--master-ip", default="10.42.0.102", help="主臂 IP")
    parser.add_argument("-s", "--slave-ip", default="10.42.0.101", help="从臂 IP")
    parser.add_argument("-g", "--gripper-scale", type=float, default=1.0,
                        help="夹爪映射比例，缩放主臂夹爪开合（默认 1.0）")
    args = parser.parse_args()

    # 双臂控制器（主从同 IP）时主臂为第二臂 arm_index=1，否则均为 0
    master_index = 1 if args.master_ip == args.slave_ip else 0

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

    def on_error(code, msg):
        error_flag[0] = True
        if code == 3001:
            print(f"收到警告, msg = {msg}")
        else:
            print(f"收到错误, code = {code}, msg = {msg}")

    master.register_error_cbk("onCarmError", on_error)
    slave.register_error_cbk("onCarmError", on_error)

    # 复位并上使能（set_ready = 清错 + 上使能 + 控制模式 0）
    if master.set_ready() != 1 or slave.set_ready() != 1:
        print("✗ set_ready 失败")
        master.disconnect()
        slave.disconnect()
        return 1
    time.sleep(1.0)

    # 等待周期状态上报，拿到臂自由度
    dof = master.get_status().get("arm_dof", 0)
    if dof <= 0:
        dof = len(master.get_joint_pos()) or 6
    print(f"主臂自由度 dof={dof}")

    # 用 move_joint 把主从臂同步到零点
    zero = [0.0] * dof
    print("主从臂 move_joint 同步到零点 ...")
    if master.move_joint(zero) != 1 or slave.move_joint(zero) != 1:
        print("✗ 同步位置失败")
        master.disconnect()
        slave.disconnect()
        return 1
    time.sleep(1.0)

    # 夹爪遥操：主从均安装并已使能才跟随夹爪，否则只做关节跟随
    slave_eeff = slave.get_eeff_config()
    use_gripper = (master.get_eeff_connect() and slave.get_eeff_connect()
                   and master.get_eeff_state() == 1 and slave.get_eeff_state() == 1)
    print(f"夹爪遥操：{'启用' if use_gripper else '未安装或未使能，仅关节跟随'}"
          f"，映射比例={args.gripper_scale}")

    # 主臂拖动模式，从臂 MIT 跟随模式
    if master.set_control_mode(MODE_DRAG) != 1 or slave.set_control_mode(MODE_MIT) != 1:
        print("✗ 设置控制模式失败")
        master.disconnect()
        slave.disconnect()
        return 1

    # 主臂夹爪位置缓存（eeff 回调更新，与关节回调同源、同一状态线程串行派发）
    latest_eeff = []
    if use_gripper:
        master.set_gripper(0.0, GRIPPER_FORCE)
        slave.set_gripper(0.0, GRIPPER_FORCE)

    def on_master_eeff(t, eeff_pos, eeff_vel, eeff_tau):
        nonlocal latest_eeff
        latest_eeff = list(eeff_pos) if eeff_pos else []

    def on_master_joint(t, joint_pos, joint_vel, joint_tau):
        # 发送函数：把主臂关节角 + 夹爪按比例下发到从臂
        if not joint_pos:
            return
        eeff_pos = -1.0
        if use_gripper and latest_eeff:
            eeff_pos = args.gripper_scale * latest_eeff[0]
            if slave_eeff.get("eeff_lower"):
                eeff_pos = max(eeff_pos, float(slave_eeff["eeff_lower"][0]))
            if slave_eeff.get("eeff_upper"):
                eeff_pos = min(eeff_pos, float(slave_eeff["eeff_upper"][0]))
        slave.track_joint(joint_pos, eeff_pos)

    # 把发送函数注册到更新回调里
    if use_gripper:
        master.register_eeff_cbk(on_master_eeff)
    slave.set_motion_params(KP_SLAVE, KD_SLAVE)
    master.register_joint_cbk(on_master_joint)

    print("主臂拖动、从臂跟随中（回调驱动）。按 Ctrl+C 退出。")
    try:
        while not _ctrl_c and not error_flag[0]:
            time.sleep(0.1)
    finally:
        print("\n退出，恢复位置模式并断开连接 ...")
        try:
            master.release_error_cbk("onCarmError")
            slave.release_error_cbk("onCarmError")
        except Exception:
            pass
        try:
            master.release_joint_cbk()
        except Exception:
            pass
        try:
            if use_gripper:
                master.release_eeff_cbk()
        except Exception:
            pass
        try:
            slave.task_stop()
            master.task_stop()
        except Exception:
            pass
        try:
            slave.set_control_mode(MODE_POSITION)
            master.set_control_mode(MODE_POSITION)
        except Exception:
            pass
        try:
            master.disconnect()
            slave.disconnect()
        except Exception:
            pass
        print("已退出。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
