#!/usr/bin/env python3
"""CArmDualBot Low Mode 客户调用示例（人形双臂）。

在单臂 low_mode_demo 基础上扩展为双臂版本：左右臂同时进入 Low Mode，
分别复位/使能、回到起点，并同步执行 PV / MIT / 拖动 / PF
四种底层控制。每个控制函数完整展示：
进入 Low Mode -> 复位/使能 -> 回到起点 -> 执行控制 -> 退出 Low Mode -> 急停。
安全参数默认无需设置，如需自定义可调用 set_low_safety()。

运行前必须确认机械臂工作空间内无人、急停可用。机械臂无抱闸，示例全程
不下使能，避免失能后下坠。示例目标位置和控制参数必须结合实际机械臂重新评估。
"""

import argparse
import math
import signal
import time
from typing import Dict, List, Tuple

from carm import CArmDualBot


PV_MODE = 1
MIT_MODE = 2
CURRENT_MODE = 3
PF_MODE = 4

CONTROL_PERIOD = 0.01  # Python WebSocket 示例控制周期：5 ms
BACK_HOME_TIME = 5.0
MOTION_TIME = 3.0
ROUND_TRIPS = 3              # 运动来回次数
GRIPPER_CLOSE = 1.5          # 夹爪闭合位置(rad)
GRIPPER_OPEN = 0.0           # 夹爪张开位置(rad)
GRIPPER_TAU = 2.0            # 夹爪扭矩(Nm)
EEFF_PF_MODE = 4             # 夹爪 PF 模式（夹爪仅支持此模式）

# ---- 示例用可调常数（模块级常量），客户可按现场修改 ----
WATCHDOG_TIMEOUT = 1000.0  # 看门狗超时(ms)
POS_GAP_LIMIT = [0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1]  # 各关节相邻指令位置差上限(rad)
VEL_GAP_LIMIT = [0.1, 0.1, 0.1, 0.1, 0.1, 0.1, 0.1]  # 各关节相邻指令速度差上限(rad/s)
TAU_LIMIT = [30.0, 30.0, 15.0, 10.0, 10.0, 10.0, 10.0]  # 各关节力矩上限(Nm)
# MIT 位置增益(kp)与阻尼(kd)默认值（D 系列 7 轴，各关节数组）。
MIT_KP_D7 = [100.0, 100.0, 50.0, 50.0, 20.0, 20.0, 20.0]  # 位置增益(Nm/rad)
MIT_KD_D7 = [10.0, 10.0, 2.0, 2.0, 1.0, 1.0, 1.0]         # 阻尼(Nm*s/rad)
# 运动起点(关节零位)与左右终点(目标位置)，客户应按现场修改。
MOTION_START = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
MOTION_TARGET_LEFT = [-0.2, 0.2, 0.2, -0.2, 0.2, -0.2, 0.2]
MOTION_TARGET_RIGHT = [-0.2, -0.2, -0.2, -0.2, -0.2, -0.2, -0.2]

STOP_REQUESTED = False


def signal_handler(_signum, _frame) -> None:
    """Ctrl+C 只中断当前控制阶段，随后仍退出 Low Mode 并急停。"""
    global STOP_REQUESTED
    STOP_REQUESTED = True


def interpolate(start: List[float], goal: List[float], elapsed: float,
                duration: float) -> Tuple[List[float], List[float], List[float]]:
    """计算五次插值点，返回位置(rad)、速度(rad/s)、加速度(rad/s^2)。"""
    ratio = min(max(elapsed / duration, 0.0), 1.0)
    blend = 10.0 * ratio**3 - 15.0 * ratio**4 + 6.0 * ratio**5
    blend_d = (30.0 * ratio**2 - 60.0 * ratio**3 + 30.0 * ratio**4) / duration
    blend_dd = (60.0 * ratio - 180.0 * ratio**2 + 120.0 * ratio**3) / duration**2
    delta = [target - source for source, target in zip(start, goal)]
    position = [source + change * blend for source, change in zip(start, delta)]
    velocity = [change * blend_d for change in delta]
    acceleration = [change * blend_dd for change in delta]
    return position, velocity, acceleration


def trajectory(start: List[float], goal: List[float],
               duration: float) -> List[Tuple[List[float], List[float], List[float]]]:
    """生成固定周期的五次插值轨迹。"""
    sample_count = math.ceil(duration / CONTROL_PERIOD)
    return [
        interpolate(start, goal, min(index * CONTROL_PERIOD, duration), duration)
        for index in range(sample_count + 1)
    ]


def sleep_until(deadline: float) -> None:
    """按绝对时间等待，避免周期误差累积。"""
    delay = deadline - time.monotonic()
    if delay > 0.0:
        time.sleep(delay)


def make_arm(bot: CArmDualBot) -> Dict:
    """读取左右臂自由度并初始化各自的底层状态字典。"""
    return {
        "left_dof": int(bot.get_left_config().get("dof", 0)),
        "right_dof": int(bot.get_right_config().get("dof", 0)),
        "left_state": {},
        "right_state": {},
    }


# ---- 左右臂底层接口分发（显式 if/else，便于阅读演示） ----

def low_set_safety_params(bot: CArmDualBot, side: str, updates: dict,
                          current: dict) -> bool:
    """设置指定臂安全参数。"""
    if side == "left":
        return bot.low_left_set_safety_params(updates, current) >= 1
    return bot.low_right_set_safety_params(updates, current) >= 1


def low_pv_command(bot: CArmDualBot, side: str, pos: list, vel: list,
                   data: dict) -> bool:
    """发送指定臂 PV 指令。"""
    if side == "left":
        return bot.low_left_pv_command(pos, vel, data) >= 1
    return bot.low_right_pv_command(pos, vel, data) >= 1


def low_mit_command(bot: CArmDualBot, side: str, pos: list, vel: list,
                    tau: list, kp: list, kd: list, data: dict,
                    m_force: float = 0.0, c_force: float = 0.0,
                    g_force: float = 0.0, fric_force: float = 0.0) -> bool:
    """发送指定臂 MIT 指令。"""
    if side == "left":
        return bot.low_left_mit_command(pos, vel, tau, kp, kd, data,
                                        m_force, c_force, g_force, fric_force) >= 1
    return bot.low_right_mit_command(pos, vel, tau, kp, kd, data,
                                     m_force, c_force, g_force, fric_force) >= 1


def low_pf_command(bot: CArmDualBot, side: str, pos: list, vel: list,
                   tau: list, data: dict,
                   m_force: float = 0.0, c_force: float = 0.0,
                   g_force: float = 0.0, fric_force: float = 0.0) -> bool:
    """发送指定臂 PF 指令。"""
    if side == "left":
        return bot.low_left_pf_command(pos, vel, tau, data,
                                       m_force, c_force, g_force, fric_force) >= 1
    return bot.low_right_pf_command(pos, vel, tau, data,
                                    m_force, c_force, g_force, fric_force) >= 1


def low_current_command(bot: CArmDualBot, side: str, tau: list, data: dict,
                        m_force: float = 0.0, c_force: float = 0.0,
                        g_force: float = 0.0, fric_force: float = 0.0) -> bool:
    """发送指定臂 Current 指令。"""
    if side == "left":
        return bot.low_left_current_command(tau, data,
                                            m_force, c_force, g_force, fric_force) >= 1
    return bot.low_right_current_command(tau, data,
                                         m_force, c_force, g_force, fric_force) >= 1


def low_refresh(bot: CArmDualBot, side: str, data: dict) -> bool:
    """刷新指定臂底层状态。"""
    if side == "left":
        return bot.low_left_refresh(data) >= 1
    return bot.low_right_refresh(data) >= 1


def low_set_robot_mode(bot: CArmDualBot, side: str, mode: int) -> bool:
    """设置指定臂底层运行模式。"""
    if side == "left":
        return bot.low_left_set_robot_mode(mode) >= 1
    return bot.low_right_set_robot_mode(mode) >= 1


def low_set_servo_enable(bot: CArmDualBot, side: str, status: bool) -> bool:
    """设置指定臂伺服上/下使能。"""
    if side == "left":
        return bot.low_left_set_servo_enable(status) >= 1
    return bot.low_right_set_servo_enable(status) >= 1


def low_reset(bot: CArmDualBot, side: str, cnt: int) -> bool:
    """复位指定臂底层错误。"""
    if side == "left":
        return bot.low_left_reset(cnt) >= 1
    return bot.low_right_reset(cnt) >= 1


def get_joint_state(bot: CArmDualBot, side: str,
                    state: Dict) -> Tuple[List[float], List[float]]:
    """刷新并返回指定臂的关节位置(rad)和速度(rad/s)。"""
    if not low_refresh(bot, side, state):
        return [], []
    robot_state = state.get("RobotState", {})
    position = list(robot_state.get("joint_pos", []))
    velocity = list(robot_state.get("joint_vel", []))
    if not position or len(velocity) != len(position):
        return [], []
    return position, velocity


def dynamics(bot: CArmDualBot, side: str, position: List[float], velocity: List[float],
             acceleration: List[float]) -> Tuple[List[float], List[float], List[float], List[float]]:
    """返回指定臂的惯性、科氏、重力和摩擦力矩，单位均为 Nm。"""
    tool: List[int] = []
    inertia: List[float] = []
    coriolis: List[float] = []
    gravity: List[float] = []
    friction: List[float] = []
    if side == "left":
        ok = bot.low_left_get_dynamics(position, velocity, acceleration,
                                       tool, inertia, coriolis, gravity, friction)
    else:
        ok = bot.low_right_get_dynamics(position, velocity, acceleration,
                                        tool, inertia, coriolis, gravity, friction)
    if ok < 1:
        return [], [], [], []
    if not (len(inertia) == len(coriolis) == len(gravity) == len(friction) == len(position)):
        return [], [], [], []
    return inertia, coriolis, gravity, friction


def back_home(bot: CArmDualBot, arm: Dict) -> bool:
    """在 PV 模式下，左右臂同时从当前位置缓慢回到全零关节位置。"""
    left_start, _ = get_joint_state(bot, "left", arm["left_state"])
    right_start, _ = get_joint_state(bot, "right", arm["right_state"])
    if not left_start or not right_start:
        return False
    left_home = [0.0] * len(left_start)
    right_home = [0.0] * len(right_start)
    print("开始 back_home：左右臂将缓慢回到关节零位。")
    left_points = trajectory(left_start, left_home, BACK_HOME_TIME)
    right_points = trajectory(right_start, right_home, BACK_HOME_TIME)
    next_tick = time.monotonic()
    for (left_pos, left_vel, _), (right_pos, right_vel, _) in zip(left_points, right_points):
        if STOP_REQUESTED:
            return False
        if (not low_pv_command(bot, "left", left_pos, left_vel, arm["left_state"])
                or not low_pv_command(bot, "right",
                                      right_pos, right_vel, arm["right_state"])):
            return False
        next_tick += CONTROL_PERIOD
        sleep_until(next_tick)
    print("back_home 完成。")
    return True


def prepare(bot: CArmDualBot, arm: Dict) -> bool:
    """进入 Low Mode、复位/使能、切 PV 并回到起点。任一环节失败返回 False。"""
    if bot.set_low_mode(True) < 1:
        return False
    time.sleep(0.2)

    for side in ("left", "right"):
        if not low_reset(bot, side, 20):
            return False
    time.sleep(1.0)
    for side in ("left", "right"):
        if not low_set_servo_enable(bot, side, True):
            return False
    time.sleep(0.3)
    for side in ("left", "right"):
        if not low_set_robot_mode(bot, side, PV_MODE):
            return False
    time.sleep(0.2)

    return back_home(bot, arm)


def has_gripper(bot: CArmDualBot, side: str) -> bool:
    """检测指定臂是否安装且已使能夹爪（末端执行器）。"""
    if side == "left":
        return bool(bot.get_left_eeff_connect()) and bot.get_left_eeff_state() == 1
    return bool(bot.get_right_eeff_connect()) and bot.get_right_eeff_state() == 1


def move_segment_dual(bot: CArmDualBot, arm: Dict, command,
                      left_start: List[float], left_goal: List[float],
                      right_start: List[float], right_goal: List[float],
                      grip_from: float, grip_to: float) -> bool:
    """单段运动：左右臂各自 start→goal，夹爪随轨迹比例 grip_from→grip_to。"""
    use_gripper_l = has_gripper(bot, "left")
    use_gripper_r = has_gripper(bot, "right")
    left_points = trajectory(left_start, left_goal, MOTION_TIME)
    right_points = trajectory(right_start, right_goal, MOTION_TIME)
    last = len(left_points) - 1
    next_tick = time.monotonic()
    for index, ((left_pos, left_vel, _), (right_pos, right_vel, _)) in \
            enumerate(zip(left_points, right_points)):
        if STOP_REQUESTED:
            return False
        ratio = index / last if last else 0.0
        if not command(left_pos, left_vel, right_pos, right_vel,
                       arm["left_state"], arm["right_state"]):
            return False
        if use_gripper_l or use_gripper_r:
            grip = [grip_from + (grip_to - grip_from) * ratio]
            if (use_gripper_l
                    and bot.low_left_set_end_effector_ctr(grip, [0.0], [GRIPPER_TAU], arm["left_state"]) < 1):
                return False
            if (use_gripper_r
                    and bot.low_right_set_end_effector_ctr(grip, [0.0], [GRIPPER_TAU], arm["right_state"]) < 1):
                return False
        next_tick += CONTROL_PERIOD
        sleep_until(next_tick)
    return True


def emergency_exit(bot: CArmDualBot) -> None:
    """急停（需先退出 Low Mode）。全程不下使能，避免无抱闸时机械臂下坠。"""
    # 急停是非 low 接口：必须先退出 Low Mode 才能调用。
    bot.set_low_mode(False)
    time.sleep(0.2)
    bot.emergency_stop()


def set_low_safety(bot: CArmDualBot) -> bool:
    """单独设置左右臂 Low Mode 安全参数（默认值见文件开头常量）。

    非必须：不调用时使用控制器当前默认安全参数，控制流程不依赖本函数。
    如需自定义安全阈值，可在进入 Low Mode 后、复位前调用一次。
    """
    for side in ("left", "right"):
        current: Dict = {}
        if not low_set_safety_params(bot, side, {
            "low_watchdog_timeout": WATCHDOG_TIMEOUT,
            "low_pos_gap_limit": POS_GAP_LIMIT,
            "low_vel_gap_limit": VEL_GAP_LIMIT,
            "low_tau_limit": TAU_LIMIT,
        }, current):
            return False
    return True


def pv_control(bot: CArmDualBot) -> None:
    """完整演示 PV 位置/速度控制（左右臂同步）。"""
    global STOP_REQUESTED
    arm = make_arm(bot)
    if arm["left_dof"] <= 0 or arm["right_dof"] <= 0:
        raise RuntimeError("无法获取机械臂自由度")

    try:
        if not prepare(bot, arm):
            emergency_exit(bot)
            return

        # 夹爪走 PF 模式（有夹爪才设置）
        if ((has_gripper(bot, "left") and bot.low_left_set_end_effector_mode(EEFF_PF_MODE) < 1)
                or (has_gripper(bot, "right") and bot.low_right_set_end_effector_mode(EEFF_PF_MODE) < 1)):
            emergency_exit(bot)
            return
        time.sleep(0.2)

        def send_pv(lp, lv, rp, rv, ls, rs):
            return (low_pv_command(bot, "left", lp, lv, ls)
                    and low_pv_command(bot, "right", rp, rv, rs))

        for _ in range(ROUND_TRIPS):
            if STOP_REQUESTED:
                break
            if not move_segment_dual(bot, arm, send_pv,
                                     MOTION_START, MOTION_TARGET_LEFT,
                                     MOTION_START, MOTION_TARGET_RIGHT,
                                     GRIPPER_CLOSE, GRIPPER_OPEN):
                break
            if not move_segment_dual(bot, arm, send_pv,
                                     MOTION_TARGET_LEFT, MOTION_START,
                                     MOTION_TARGET_RIGHT, MOTION_START,
                                     GRIPPER_OPEN, GRIPPER_CLOSE):
                break

        emergency_exit(bot)
    finally:
        if bot.is_connected():
            bot.set_low_mode(False)


def mit_control(bot: CArmDualBot) -> None:
    """完整演示 MIT 位置/速度/力矩综合控制（左右臂同步）。"""
    global STOP_REQUESTED
    arm = make_arm(bot)
    if arm["left_dof"] <= 0 or arm["right_dof"] <= 0:
        raise RuntimeError("无法获取机械臂自由度")

    try:
        if not prepare(bot, arm):
            emergency_exit(bot)
            return

        for side in ("left", "right"):
            if not low_set_robot_mode(bot, side, MIT_MODE):
                emergency_exit(bot)
                return
        # 夹爪走 PF 模式（有夹爪才设置）
        if ((has_gripper(bot, "left") and bot.low_left_set_end_effector_mode(EEFF_PF_MODE) < 1)
                or (has_gripper(bot, "right") and bot.low_right_set_end_effector_mode(EEFF_PF_MODE) < 1)):
            emergency_exit(bot)
            return
        time.sleep(0.2)

        left_kp = list(MIT_KP_D7)   # Nm/rad
        left_kd = list(MIT_KD_D7)   # Nm*s/rad
        right_kp = list(MIT_KP_D7)  # Nm/rad
        right_kd = list(MIT_KD_D7)  # Nm*s/rad

        def send_mit(lp, lv, rp, rv, ls, rs):
            # 前馈力矩由控制器内部计算：m_force/c_force/g_force 分别为惯性/科氏/重力补偿系数
            return (low_mit_command(bot, "left", lp, lv, [0.0] * arm["left_dof"],
                                    left_kp, left_kd, ls,
                                    m_force=0.0, c_force=0.0, g_force=1.0)
                    and low_mit_command(bot, "right", rp, rv, [0.0] * arm["right_dof"],
                                        right_kp, right_kd, rs,
                                        m_force=0.0, c_force=0.0, g_force=1.0))

        for _ in range(ROUND_TRIPS):
            if STOP_REQUESTED:
                break
            if not move_segment_dual(bot, arm, send_mit,
                                     MOTION_START, MOTION_TARGET_LEFT,
                                     MOTION_START, MOTION_TARGET_RIGHT,
                                     GRIPPER_CLOSE, GRIPPER_OPEN):
                break
            if not move_segment_dual(bot, arm, send_mit,
                                     MOTION_TARGET_LEFT, MOTION_START,
                                     MOTION_TARGET_RIGHT, MOTION_START,
                                     GRIPPER_OPEN, GRIPPER_CLOSE):
                break

        emergency_exit(bot)
    finally:
        if bot.is_connected():
            bot.set_low_mode(False)


def drag_control(bot: CArmDualBot) -> None:
    """完整演示 CURRENT 重力补偿拖动控制（左右臂同步）。"""
    global STOP_REQUESTED
    arm = make_arm(bot)
    if arm["left_dof"] <= 0 or arm["right_dof"] <= 0:
        raise RuntimeError("无法获取机械臂自由度")

    try:
        if not prepare(bot, arm):
            emergency_exit(bot)
            return

        for side in ("left", "right"):
            if not low_set_robot_mode(bot, side, CURRENT_MODE):
                emergency_exit(bot)
                return
        # 夹爪只支持 PF 模式：拖动时给 0 力矩（有夹爪才设置）
        use_gripper_l = has_gripper(bot, "left")
        use_gripper_r = has_gripper(bot, "right")
        if ((use_gripper_l and bot.low_left_set_end_effector_mode(EEFF_PF_MODE) < 1)
                or (use_gripper_r and bot.low_right_set_end_effector_mode(EEFF_PF_MODE) < 1)):
            emergency_exit(bot)
            return
        time.sleep(0.2)
        print("拖动控制进行中，按 Ctrl+C 结束。")
        next_tick = time.monotonic()
        while not STOP_REQUESTED:
            # CURRENT 模式：零前馈力矩 + 重力补偿 g_force + 摩擦补偿 fric_force
            if (not low_current_command(bot, "left",
                                        [0.0] * arm["left_dof"], arm["left_state"],
                                        g_force=1.0, fric_force=1.0)
                    or not low_current_command(bot, "right",
                                               [0.0] * arm["right_dof"], arm["right_state"],
                                               g_force=1.0, fric_force=1.0)):
                print("拖动：CURRENT 指令失败，退出。")
                emergency_exit(bot)
                return
            # 夹爪零力矩（有夹爪才下发）
            if ((use_gripper_l
                 and bot.low_left_set_end_effector_ctr([0.0], [0.0], [0.0], arm["left_state"]) < 1)
                    or (use_gripper_r
                        and bot.low_right_set_end_effector_ctr([0.0], [0.0], [0.0], arm["right_state"]) < 1)):
                print("拖动：夹爪指令失败，退出。")
                emergency_exit(bot)
                return
            next_tick += CONTROL_PERIOD
            sleep_until(next_tick)

        emergency_exit(bot)
    finally:
        if bot.is_connected():
            bot.set_low_mode(False)


def pf_control(bot: CArmDualBot) -> None:
    """完整演示 PF 位置/力矩混合控制（左右臂同步）。"""
    global STOP_REQUESTED
    arm = make_arm(bot)
    if arm["left_dof"] <= 0 or arm["right_dof"] <= 0:
        raise RuntimeError("无法获取机械臂自由度")

    try:
        if not prepare(bot, arm):
            emergency_exit(bot)
            return

        for side in ("left", "right"):
            if not low_set_robot_mode(bot, side, PF_MODE):
                emergency_exit(bot)
                return
        # 夹爪走 PF 模式（有夹爪才设置）
        if ((has_gripper(bot, "left") and bot.low_left_set_end_effector_mode(EEFF_PF_MODE) < 1)
                or (has_gripper(bot, "right") and bot.low_right_set_end_effector_mode(EEFF_PF_MODE) < 1)):
            emergency_exit(bot)
            return
        time.sleep(0.2)

        def send_pf(lp, lv, rp, rv, ls, rs):
            # 前馈力矩由控制器内部计算：m_force/c_force/g_force 分别为惯性/科氏/重力补偿系数
            return (low_pf_command(bot, "left", lp, lv, [0.0] * arm["left_dof"], ls,
                                   m_force=1.0, c_force=1.0, g_force=1.0)
                    and low_pf_command(bot, "right", rp, rv, [0.0] * arm["right_dof"], rs,
                                       m_force=1.0, c_force=1.0, g_force=1.0))

        for _ in range(ROUND_TRIPS):
            if STOP_REQUESTED:
                break
            if not move_segment_dual(bot, arm, send_pf,
                                     MOTION_START, MOTION_TARGET_LEFT,
                                     MOTION_START, MOTION_TARGET_RIGHT,
                                     GRIPPER_CLOSE, GRIPPER_OPEN):
                break
            if not move_segment_dual(bot, arm, send_pf,
                                     MOTION_TARGET_LEFT, MOTION_START,
                                     MOTION_TARGET_RIGHT, MOTION_START,
                                     GRIPPER_OPEN, GRIPPER_CLOSE):
                break

        emergency_exit(bot)
    finally:
        if bot.is_connected():
            bot.set_low_mode(False)


def kine_demo(bot: CArmDualBot) -> None:
    """演示低层运动学 / 雅可比 / 零空间 / 伺服状态查询接口（左右臂）。"""
    arm = make_arm(bot)
    if (bot.low_left_refresh(arm["left_state"]) < 1
            or bot.low_right_refresh(arm["right_state"]) < 1):
        print("刷新底层状态失败。")
        return
    left_pos = list(arm["left_state"].get("RobotState", {}).get("joint_pos", []))
    right_pos = list(arm["right_state"].get("RobotState", {}).get("joint_pos", []))
    if len(left_pos) < arm["left_dof"]:
        left_pos = [0.0] * arm["left_dof"]
    if len(right_pos) < arm["right_dof"]:
        right_pos = [0.0] * arm["right_dof"]

    # 1. 伺服状态
    ls, rs = {}, {}
    if bot.low_left_get_servo_status(ls) >= 1 and bot.low_right_get_servo_status(rs) >= 1:
        print("左臂伺服状态：", ls)
        print("右臂伺服状态：", rs)

    # 2. 正运动学
    lp, rp = [], []
    if (bot.low_left_get_forward_kine(left_pos, lp) >= 1
            and bot.low_right_get_forward_kine(right_pos, rp) >= 1):
        print("左臂正运动学位姿(x,y,z,qx,qy,qz,qw)：", lp)
        print("右臂正运动学位姿(x,y,z,qx,qy,qz,qw)：", rp)

    # 3. 逆运动学（以正解位姿为目标，当前关节角为参考）
    lj, rj = [], []
    if lp and bot.low_left_get_inverse_kine(lp, left_pos, lj) >= 1:
        print("左臂逆运动学关节角(rad)：", lj)
    if rp and bot.low_right_get_inverse_kine(rp, right_pos, rj) >= 1:
        print("右臂逆运动学关节角(rad)：", rj)

    # 4. 雅可比矩阵
    lt, lm, rt, rm = [], [], [], []
    if bot.low_left_get_jacobian(left_pos, lt, lm) >= 1:
        print(f"左臂雅可比矩阵（工具号 {lt}）：", lm)
    if bot.low_right_get_jacobian(right_pos, rt, rm) >= 1:
        print(f"右臂雅可比矩阵（工具号 {rt}）：", rm)

    # 5. 零空间矩阵
    lt2, lm2, rt2, rm2 = [], [], [], []
    if bot.low_left_get_nullspace(left_pos, 0.001, lt2, lm2) >= 1:
        print("左臂零空间矩阵：", lm2)
    if bot.low_right_get_nullspace(right_pos, 0.001, rt2, rm2) >= 1:
        print("右臂零空间矩阵：", rm2)

    # 6. 动力学（惯性/科氏/重力/摩擦）
    li, lc, lg, lf = dynamics(bot, "left", left_pos,
                              [0.0] * arm["left_dof"], [0.0] * arm["left_dof"])
    ri, rc, rg, rf = dynamics(bot, "right", right_pos,
                              [0.0] * arm["right_dof"], [0.0] * arm["right_dof"])
    if li:
        print("左臂惯性项：", li)
        print("左臂重力项：", lg)
    if ri:
        print("右臂惯性项：", ri)
        print("右臂重力项：", rg)


def eeff_demo(bot: CArmDualBot) -> None:
    """演示低层末端执行器控制（左右臂，末端位置模式循环控制）。"""
    use_gripper_l = has_gripper(bot, "left")
    use_gripper_r = has_gripper(bot, "right")
    if not use_gripper_l and not use_gripper_r:
        print("未检测到已使能的夹爪，跳过末端执行器控制示例。")
        return
    global STOP_REQUESTED
    STOP_REQUESTED = False
    arm = make_arm(bot)
    try:
        if bot.set_low_mode(True) < 1:
            emergency_exit(bot)
            return
        time.sleep(0.2)
        if not low_reset(bot, "left", 20) or not low_reset(bot, "right", 20):
            emergency_exit(bot)
            return
        time.sleep(1.0)
        if (not low_set_servo_enable(bot, "left", True)
                or not low_set_servo_enable(bot, "right", True)):
            emergency_exit(bot)
            return
        time.sleep(0.3)

        # 左右末端执行器进入 PF 模式（夹爪等，有夹爪才设置）
        if ((use_gripper_l and bot.low_left_set_end_effector_mode(EEFF_PF_MODE) < 1)
                or (use_gripper_r and bot.low_right_set_end_effector_mode(EEFF_PF_MODE) < 1)):
            print("设置末端执行器模式失败。")
            emergency_exit(bot)
            return
        time.sleep(0.2)

        print("左右末端执行器循环控制中（3 秒），可按 Ctrl+C 提前结束。")
        next_tick = time.monotonic()
        for _ in range(int(3.0 / CONTROL_PERIOD)):
            if STOP_REQUESTED:
                break
            # 夹爪闭合 GRIPPER_CLOSE(rad)、速度 0、扭矩 GRIPPER_TAU(Nm)（有夹爪才下发）
            if ((use_gripper_l
                 and bot.low_left_set_end_effector_ctr([GRIPPER_CLOSE], [0.0], [GRIPPER_TAU], arm["left_state"]) < 1)
                    or (use_gripper_r
                        and bot.low_right_set_end_effector_ctr([GRIPPER_CLOSE], [0.0], [GRIPPER_TAU], arm["right_state"]) < 1)):
                break
            next_tick += CONTROL_PERIOD
            sleep_until(next_tick)
    finally:
        if bot.is_connected():
            bot.set_low_mode(False)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("pv", "mit", "drag", "pf", "kine", "eeff"),
                        help="选择一个 Low Mode 控制示例")
    parser.add_argument("--ip", default="10.42.0.101", help="控制器 IP 地址")
    parser.add_argument("--run", action="store_true",
                        help="确认已完成现场安全检查并允许机械臂运动")
    args = parser.parse_args()
    if not args.run:
        parser.error("完成现场安全检查后必须显式传入 --run")
    return args


def main() -> int:
    args = parse_args()
    signal.signal(signal.SIGINT, signal_handler)
    signal.signal(signal.SIGTERM, signal_handler)
    bot = CArmDualBot(args.ip)
    controls = {
        "pv": pv_control,
        "mit": mit_control,
        "drag": drag_control,
        "pf": pf_control,
        "kine": kine_demo,
        "eeff": eeff_demo,
    }
    try:
        if not bot.is_connected():
            if bot.connect(args.ip) < 1:
                print("连接失败。")
                return 1
        controls[args.mode](bot)
        print("示例执行完成。")
        return 0
    except (RuntimeError, OSError) as error:
        print(f"错误：{error}")
        return 1
    finally:
        bot.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
