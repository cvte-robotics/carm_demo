#!/usr/bin/env python3
"""接管遥操作主功能类（双臂 / 四臂通用）—— Python 版。

对应 C++ 的 ``carm_takeover_teleop.h/.cpp``，封装 N 对（主臂 + 从臂）的
遥操 / 推理逻辑：
  - 遥操（Teleop）：人拖主臂，从臂跟随主臂；
  - 推理（Inference）：模型数据流驱动从臂，主臂镜像跟随从臂。
"""
import math
import os
import sys
import threading
import time
from dataclasses import dataclass, field
from enum import IntEnum

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', '..', 'carm_python'))
from carm import Carm  # noqa: E402

# 镜像关节目标时取反的轴号（对应 gripper_mapping.h 的 kJointMirrorIndices）
_JOINT_MIRROR_INDICES = (0, 3, 5)
# 判定「推理信号是否仍在运行」的时间窗口：超过该时长未收到推理信号，视为已停止
_INFERENCE_IDLE_WINDOW_NS = 1_000_000_000  # 1s


def map_gripper_position(master_cfg, slave_cfg, master_positions):
    """把主臂夹爪位置映射到从臂夹爪坐标（对应 gripper_mapping.h）。"""
    if not master_cfg or not slave_cfg:
        return 0.0
    slave_lower = slave_cfg.get("eeff_lower", [])
    slave_upper = slave_cfg.get("eeff_upper", [])
    if not slave_lower or not slave_upper:
        return 0.0
    slave_l = float(slave_lower[0])
    slave_u = float(slave_upper[0])
    master_lower = master_cfg.get("eeff_lower", [])
    master_upper = master_cfg.get("eeff_upper", [])
    if not master_lower or not master_upper or not master_positions:
        return slave_l
    master_l = float(master_lower[0])
    master_u = float(master_upper[0])
    mp = float(master_positions[0])
    if not (math.isfinite(mp) and math.isfinite(master_l) and math.isfinite(master_u)
            and math.isfinite(slave_l) and math.isfinite(slave_u)
            and master_u > master_l and slave_u >= slave_l):
        return slave_l
    normalized = max(0.0, min(1.0, (mp - master_l) / (master_u - master_l)))
    return slave_l + normalized * (slave_u - slave_l)


def mirror_joint_target(target):
    """镜像关节目标（就地修改，对应 gripper_mapping.h 的 mirror_joint_target）。"""
    if len(target) != 6:
        return
    for idx in _JOINT_MIRROR_INDICES:
        target[idx] = -target[idx]


@dataclass
class PairConfig:
    """一对臂（主臂 + 从臂）的连接配置。"""
    master_ip: str
    slave_ip: str
    master_gripper_open: float = 0.05  # 初始化时主臂夹爪张开位置
    slave_gripper_open: float = 0.06   # 初始化时从臂夹爪张开位置


@dataclass
class Config:
    """接管遥操作配置。"""
    pairs: list = field(default_factory=list)  # 臂对列表：1 对 = 双臂，2 对 = 四臂
    clamping_force: float = 30.0               # 夹爪力矩
    mirror_control: bool = False               # 镜像遥操


class _ArmPair:
    def __init__(self):
        self.master = None
        self.slave = None
        self.master_eeff = None
        self.slave_eeff = None
        self.dof = 6


class CArmTakeoverTeleop:
    """接管遥操作管理器。"""

    class State(IntEnum):
        IDLE = -1
        TELEOP = 0
        INFERENCE = 1

    def __init__(self, cfg):
        self._cfg = cfg
        self._pairs = []
        self._state = self.State.IDLE
        self._error_flag = False
        self._lock = threading.Lock()
        self._last_inference_ns = 0
        self._use_gripper = True
        self._running = True
        self._teleop_stop = threading.Event()
        self._teleop_thread = None

    # ------------------------------------------------------------------ #
    #  初始化 / 关闭
    # ------------------------------------------------------------------ #
    def initialize(self):
        n = len(self._cfg.pairs)
        if n == 0:
            print("未配置臂对")
            return False
        self._pairs = [_ArmPair() for _ in range(n)]

        print(f"夹持力：{self._cfg.clamping_force}; "
              f"镜像：{'是' if self._cfg.mirror_control else '否'}")

        for i, pc in enumerate(self._cfg.pairs):
            pair = self._pairs[i]
            print(f"臂对{i}：主臂 {pc.master_ip} / 从臂 {pc.slave_ip}")
            master_arm_index = 1 if pc.master_ip == pc.slave_ip else 0
            pair.master = Carm(addr=pc.master_ip, arm_index=master_arm_index, port=8090)
            pair.slave = Carm(addr=pc.slave_ip, arm_index=0, port=8090)
            pair.master.on_error(self._on_error)
            pair.slave.on_error(self._on_error)
            time.sleep(0.1)  # 避免两个实例同时连接出现端口冲突
            if not pair.master.set_ready(timeout_ms=3000) or \
                    not pair.slave.set_ready(timeout_ms=3000):
                print(f"臂对{i} 连接失败，请检查 IP")
                return False

        time.sleep(1)
        for pair in self._pairs:
            pair.master_eeff = pair.master.get_eeff_config()
            pair.slave_eeff = pair.slave.get_eeff_config()
            dof = pair.master.arm_dof
            if dof <= 0:
                dof = len(pair.master.joint_pos)
            if dof <= 0:
                dof = 6
            pair.dof = dof

        if not self._move_to_home():
            print("初始化同步位置失败")
            return False
        return True

    def _move_to_home(self):
        print("初始化到安全位置（零位）...")
        for i, pair in enumerate(self._pairs):
            pc = self._cfg.pairs[i]
            home = [0.0] * pair.dof
            if not pair.master.move_joint(home, is_sync=True, speed=50):
                return False
            if not pair.slave.move_joint(home, is_sync=True, speed=50):
                return False

            master_has_gripper = pair.master.end_effector_is_connect
            slave_has_gripper = pair.slave.end_effector_is_connect
            self._use_gripper = (self._use_gripper and master_has_gripper
                                 and slave_has_gripper
                                 and pair.master.end_effector_state == 1
                                 and pair.slave.end_effector_state == 1)

            if master_has_gripper:
                pair.master.set_gripper(pc.master_gripper_open,
                                        tau=self._cfg.clamping_force)
            if slave_has_gripper:
                pair.slave.set_gripper(pc.slave_gripper_open,
                                       tau=self._cfg.clamping_force)
        time.sleep(1)
        return True

    def shutdown(self):
        self._running = False
        self._state = self.State.IDLE
        self._stop_teleop_thread()
        for pair in self._pairs:
            if pair.master is None or pair.slave is None:
                continue
            pair.master.stop_task(at_once=True)
            pair.slave.stop_task(at_once=True)
            pair.master.set_control_mode(1)  # 位置模式
            pair.slave.set_control_mode(1)
            pair.master.disconnect()
            pair.slave.disconnect()

    # ------------------------------------------------------------------ #
    #  状态切换
    # ------------------------------------------------------------------ #
    def switch_to_teleop(self):
        with self._lock:
            return self._switch_to_teleop_locked()

    def switch_to_inference(self):
        with self._lock:
            if self._state == self.State.INFERENCE:
                return True
            return self._switch_to_inference_locked()

    def _switch_to_teleop_locked(self):
        if self._state == self.State.TELEOP:
            return True
        self._stop_teleop_thread()
        print("[遥操] 切换到遥操状态：主臂拖动，从臂跟随")
        self._state = self.State.IDLE  # 先置闲，让推理数据流停止路由
        for pair in self._pairs:
            pair.master.stop_task(at_once=True)
            pair.slave.stop_task(at_once=True)
            if not pair.master.set_control_mode(3) or \
                    not pair.slave.set_control_mode(2):
                print("[遥操] 设置控制模式失败")
                return False
        self._state = self.State.TELEOP
        self._start_teleop_thread()
        print("[遥操] 已进入遥操状态")
        return True

    def _switch_to_inference_locked(self):
        if self._state == self.State.INFERENCE:
            return True
        self._stop_teleop_thread()
        print("[推理] 切换到推理状态：模型驱动从臂，主臂镜像跟随")
        for pair in self._pairs:
            pair.master.stop_task(at_once=True)
            pair.slave.stop_task(at_once=True)
            if not pair.master.set_control_mode(2) or \
                    not pair.slave.set_control_mode(2):
                print("[推理] 设置控制模式失败")
                return False
        self._state = self.State.INFERENCE
        print("[推理] 已进入推理状态，等待模型数据流")
        return True

    # ------------------------------------------------------------------ #
    #  状态查询
    # ------------------------------------------------------------------ #
    def state(self):
        return self._state

    def has_error(self):
        return self._error_flag

    def inference_signal_running(self):
        last = self._last_inference_ns
        if last == 0:
            return False
        return (time.monotonic_ns() - last) < _INFERENCE_IDLE_WINDOW_NS

    # ------------------------------------------------------------------ #
    #  推理数据流 / moveJ
    # ------------------------------------------------------------------ #
    def push_inference_target(self, pair_index, joint_target, gripper_target=None):
        self._note_inference_signal()
        if pair_index < 0 or pair_index >= len(self._pairs):
            return -1
        if self._state != self.State.INFERENCE:
            return -1
        return self._route_inference_to_slave(pair_index, joint_target,
                                              gripper_target or [])

    def move_j(self, pair_index, joint_target):
        if pair_index < 0 or pair_index >= len(self._pairs):
            return False
        pair = self._pairs[pair_index]
        # Python SDK 的 is_sync 等待无超时，等价于 C++ 的 move_joint + 阻塞等待
        if not pair.master.move_joint(list(joint_target), is_sync=True, speed=50):
            print(f"[moveJ] 臂对{pair_index} 主臂移动失败")
            return False
        if not pair.slave.move_joint(list(joint_target), is_sync=True, speed=50):
            print(f"[moveJ] 臂对{pair_index} 从臂移动失败")
            return False
        return True

    # ------------------------------------------------------------------ #
    #  内部：遥操线程 / 推理路由
    # ------------------------------------------------------------------ #
    def _start_teleop_thread(self):
        self._teleop_stop.clear()
        if self._teleop_thread is not None and self._teleop_thread.is_alive():
            return
        self._teleop_thread = threading.Thread(target=self._teleop_loop, daemon=True)
        self._teleop_thread.start()

    def _stop_teleop_thread(self):
        self._teleop_stop.set()
        if self._teleop_thread is not None and \
                self._teleop_thread.is_alive() and \
                self._teleop_thread is not threading.current_thread():
            self._teleop_thread.join(timeout=1.0)
        self._teleop_thread = None

    def _teleop_loop(self):
        while self._running and not self._teleop_stop.is_set():
            if self._state == self.State.TELEOP:
                for pair in self._pairs:
                    self._route_master_to_slave(pair)
            self._teleop_stop.wait(0.02)

    def _route_master_to_slave(self, pair):
        q = pair.master.joint_pos
        if not q or len(q) < pair.dof:
            return
        end_effector = None
        if self._use_gripper:
            g = map_gripper_position(pair.master_eeff, pair.slave_eeff,
                                     pair.master.end_effector_pos)
            if g >= 0.0:
                end_effector = g
        target = list(q)
        if self._cfg.mirror_control:
            mirror_joint_target(target)
        pair.slave.track_joint(target, end_effector=end_effector)

    def _route_inference_to_slave(self, pair_index, joint, gripper):
        pair = self._pairs[pair_index]
        end_effector = None
        if self._use_gripper and gripper:
            end_effector = gripper[0]
        pair.slave.track_joint(list(joint), end_effector=end_effector)

        master_target = list(joint)
        if self._cfg.mirror_control:
            mirror_joint_target(master_target)
        pair.master.track_joint(master_target, end_effector=None)
        return 1

    def _note_inference_signal(self):
        self._last_inference_ns = time.monotonic_ns()

    def _on_error(self, info):
        self._error_flag = True
        code = info.get("error", 0)
        msg = info.get("errMsg", "")
        if code == 3001:
            print(f"收到警告, msg = {msg}")
        else:
            print(f"收到错误, code = {code}, msg = {msg}")
