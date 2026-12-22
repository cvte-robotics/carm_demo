#!/usr/bin/env python3
"""CArmSingleCol Low Mode 客户调用示例。

本例分别提供 PV、MIT、拖动和 PF 四个控制函数。每个函数都完整展示：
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

from carm import CArmSingleCol


PV_MODE = 1
MIT_MODE = 2
CURRENT_MODE = 3
PF_MODE = 4

CONTROL_PERIOD = 0.01  # Python WebSocket 示例控制周期：5 ms
BACK_HOME_TIME = 3.0
MOTION_TIME = 3.0
ROUND_TRIPS = 3              # 运动来回次数
GRIPPER_CLOSE = 1.5          # 夹爪闭合位置(rad)
GRIPPER_OPEN = 0.0           # 夹爪张开位置(rad)
GRIPPER_TAU = 2.0            # 夹爪扭矩(Nm)
EEFF_PF_MODE = 4             # 夹爪 PF 模式（正常控制用）
EEFF_CURRENT_MODE = 3        # 夹爪 CURRENT 模式（拖动用）

# ---- 示例用可调常数（模块级常量），客户可按现场修改 ----
WATCHDOG_TIMEOUT = 1000.0  # 看门狗超时(ms)
POS_GAP_LIMIT = [0.1, 0.1, 0.1, 0.1, 0.1, 0.1]  # 各关节相邻指令位置差上限(rad)
VEL_GAP_LIMIT = [0.1, 0.1, 0.1, 0.1, 0.1, 0.1]  # 各关节相邻指令速度差上限(rad/s)
TAU_LIMIT = [30.0, 30.0, 15.0, 10.0, 10.0, 10.0]  # 各关节力矩上限(Nm)
# MIT 位置增益(kp)与阻尼(kd)默认值（A 系列 6 轴，各关节数组）。
MIT_KP_A6 = [80.0, 80.0, 80.0, 50.0, 50.0, 50.0]  # 位置增益(Nm/rad)
MIT_KD_A6 = [5.0, 5.0, 5.0, 1.0, 1.0, 1.0]       # 阻尼(Nm*s/rad)
# 运动起点(关节零位)与终点(目标位置)，客户应按现场修改。
MOTION_START = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
MOTION_TARGET = [1.0, 1.5, -1.5, 1.0, -1.0, 1.0]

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


def get_joint_state(arm: CArmSingleCol, state: Dict) -> Tuple[List[float], List[float]]:
    """刷新并返回关节位置(rad)和速度(rad/s)。"""
    if arm.low_refresh(state) < 1:
        return [], []
    robot_state = state.get("RobotState", {})
    position = list(robot_state.get("joint_pos", []))
    velocity = list(robot_state.get("joint_vel", []))
    if not position or len(velocity) != len(position):
        return [], []
    return position, velocity


def prepare(arm: CArmSingleCol, state: Dict) -> bool:
    """初始化：进入 Low Mode、复位/使能、切 PV 并回到起点。任一环节失败返回 False。"""
    if arm.set_low_mode(True) < 1:
        return False
    time.sleep(0.2)
    if arm.low_reset(20) < 1:
        return False
    time.sleep(1.0)
    if arm.low_set_servo_enable(True) < 1:
        return False
    time.sleep(0.3)
    if arm.low_set_robot_mode(PV_MODE) < 1:
        return False
    time.sleep(0.2)
    return back_home(arm, state)


def dynamics(arm: CArmSingleCol, position: List[float], velocity: List[float],
             acceleration: List[float]) -> Tuple[List[float], List[float], List[float], List[float]]:
    """返回惯性、科氏、重力和摩擦力矩，单位均为 Nm。"""
    tool: List[int] = []
    inertia: List[float] = []
    coriolis: List[float] = []
    gravity: List[float] = []
    friction: List[float] = []
    if arm.low_get_dynamics(position, velocity, acceleration,
                            tool, inertia, coriolis, gravity, friction) < 1:
        return [], [], [], []
    if not (len(inertia) == len(coriolis) == len(gravity) == len(friction) == len(position)):
        return [], [], [], []
    return inertia, coriolis, gravity, friction


def back_home(arm: CArmSingleCol, state: Dict) -> bool:
    """在 PV 模式下，从当前位置缓慢回到全零关节位置。"""
    start, _ = get_joint_state(arm, state)
    if not start:
        return False
    home = [0.0] * len(start)
    print("开始 back_home：机械臂将缓慢回到关节零位。")
    next_tick = time.monotonic()
    for position, velocity, _ in trajectory(start, home, BACK_HOME_TIME):
        if STOP_REQUESTED:
            return False
        if arm.low_pv_command(position, velocity, state) < 1:
            return False
        next_tick += CONTROL_PERIOD
        sleep_until(next_tick)
    print("back_home 完成。")
    return True


def has_gripper(arm: CArmSingleCol) -> bool:
    """检测是否安装且已使能夹爪（末端执行器）。"""
    return bool(arm.get_eeff_connect()) and arm.get_eeff_state() == 1


def move_segment(arm: CArmSingleCol, state: Dict, command, start: List[float],
                 goal: List[float], grip_from: float, grip_to: float) -> bool:
    """单段运动：机械臂 start→goal，夹爪随轨迹比例 grip_from→grip_to。"""
    use_gripper = has_gripper(arm)
    points = trajectory(start, goal, MOTION_TIME)
    last = len(points) - 1
    next_tick = time.monotonic()
    for index, (position, velocity, _) in enumerate(points):
        if STOP_REQUESTED:
            return False
        ratio = index / last if last else 0.0
        if command(position, velocity, state) < 1:
            return False
        if use_gripper:
            grip = [grip_from + (grip_to - grip_from) * ratio]
            if arm.low_set_end_effector_ctr(grip, [0.0], [GRIPPER_TAU], state) < 1:
                return False
        next_tick += CONTROL_PERIOD
        sleep_until(next_tick)
    return True


def emergency_exit(arm: CArmSingleCol) -> None:
    """急停（需先退出 Low Mode）。全程不下使能，避免无抱闸时机械臂下坠。"""
    # 急停是非 low 接口：必须先退出 Low Mode 才能调用。
    arm.set_low_mode(False)
    time.sleep(0.2)
    arm.emergency_stop()


def set_low_safety(arm: CArmSingleCol) -> bool:
    """单独设置 Low Mode 安全参数（默认值见文件开头常量）。

    非必须：不调用时使用控制器当前默认安全参数，控制流程不依赖本函数。
    如需自定义安全阈值，可在进入 Low Mode 后、复位前调用一次。
    """
    current: Dict = {}
    return arm.low_set_safety_params({
        "low_watchdog_timeout": WATCHDOG_TIMEOUT,
        "low_pos_gap_limit": POS_GAP_LIMIT,
        "low_vel_gap_limit": VEL_GAP_LIMIT,
        "low_tau_limit": TAU_LIMIT,
    }, current) >= 1


def pv_control(arm: CArmSingleCol) -> None:
    """完整演示 PV 位置/速度控制。"""
    global STOP_REQUESTED
    state: Dict = {}
    dof = int(arm.get_config().get("dof", 0))
    if dof <= 0:
        raise RuntimeError("无法获取机械臂自由度")

    try:
        # 初始化：进入 Low Mode、复位/使能、切 PV 并回到起点。
        if not prepare(arm, state):
            emergency_exit(arm)
            return

        # 3. PV 控制 + 夹爪 PF：三个来回，去程张开、回程闭合。
        if arm.low_set_robot_mode(PV_MODE) < 1:
            emergency_exit(arm)
            return
        if has_gripper(arm) and arm.low_set_end_effector_mode(EEFF_PF_MODE) < 1:
            emergency_exit(arm)
            return
        time.sleep(0.2)

        for _ in range(ROUND_TRIPS):
            if STOP_REQUESTED:
                break
            if not move_segment(arm, state, arm.low_pv_command,
                                MOTION_START, MOTION_TARGET, GRIPPER_CLOSE, GRIPPER_OPEN):
                break
            if not move_segment(arm, state, arm.low_pv_command,
                                MOTION_TARGET, MOTION_START, GRIPPER_OPEN, GRIPPER_CLOSE):
                break

        # 4. 控制结束后退出 Low Mode 并急停。
        emergency_exit(arm)
    finally:
        # 5. 无论正常结束还是发生异常，都退出 Low Mode（不下使能，避免机械臂下坠）。
        if arm.is_connected():
            arm.set_low_mode(False)


def mit_control(arm: CArmSingleCol) -> None:
    """完整演示 MIT 位置/速度/力矩综合控制。"""
    global STOP_REQUESTED
    state: Dict = {}
    dof = int(arm.get_config().get("dof", 0))
    if dof <= 0:
        raise RuntimeError("无法获取机械臂自由度")

    try:
        # 初始化：进入 Low Mode、复位/使能、切 PV 并回到起点。
        if not prepare(arm, state):
            emergency_exit(arm)
            return

        # 3. MIT 模式 + 夹爪 PF：三个来回，去程张开、回程闭合。
        if arm.low_set_robot_mode(MIT_MODE) < 1:
            emergency_exit(arm)
            return
        if has_gripper(arm) and arm.low_set_end_effector_mode(EEFF_PF_MODE) < 1:
            emergency_exit(arm)
            return
        time.sleep(0.2)
        kp = list(MIT_KP_A6)  # Nm/rad
        kd = list(MIT_KD_A6)  # Nm*s/rad

        def send_mit(pos, vel, data):
            # 前馈力矩由控制器内部计算：m_force/c_force/g_force 分别为惯性/科氏/重力补偿系数
            return arm.low_mit_command(pos, vel, [0.0] * dof, kp, kd, data,
                                       m_force=0.0, c_force=0.0, g_force=1.0)

        for _ in range(ROUND_TRIPS):
            if STOP_REQUESTED:
                break
            if not move_segment(arm, state, send_mit,
                                MOTION_START, MOTION_TARGET, GRIPPER_CLOSE, GRIPPER_OPEN):
                break
            if not move_segment(arm, state, send_mit,
                                MOTION_TARGET, MOTION_START, GRIPPER_OPEN, GRIPPER_CLOSE):
                break

        # 4. 控制结束后退出 Low Mode 并急停。
        emergency_exit(arm)
    finally:
        arm.set_low_mode(False)


def drag_control(arm: CArmSingleCol) -> None:
    """完整演示 CURRENT 重力补偿拖动控制。"""
    global STOP_REQUESTED
    state: Dict = {}
    dof = int(arm.get_config().get("dof", 0))
    if dof <= 0:
        raise RuntimeError("无法获取机械臂自由度")

    try:
        # 初始化：进入 Low Mode、复位/使能、切 PV 并回到起点。
        if not prepare(arm, state):
            emergency_exit(arm)
            return

        # 3. CURRENT 模式只下发重力补偿力矩，操作者可拖动机械臂；夹爪 CURRENT 模式给 0 力矩。
        if arm.low_set_robot_mode(CURRENT_MODE) < 1:
            emergency_exit(arm)
            return
        use_gripper = has_gripper(arm)
        if use_gripper and arm.low_set_end_effector_mode(EEFF_CURRENT_MODE) < 1:
            emergency_exit(arm)
            return
        time.sleep(0.2)
        print("拖动控制进行中，按 Ctrl+C 结束。")
        next_tick = time.monotonic()
        while not STOP_REQUESTED:
            # CURRENT 模式：零前馈力矩 + 重力补偿 g_force + 摩擦补偿 fric_force
            if arm.low_current_command([0.0] * dof, state, g_force=1.0, fric_force=1.0) < 1:
                print("拖动：CURRENT 指令失败，退出。")
                emergency_exit(arm)
                return
            # 夹爪：零力矩，随手臂一起被拖动（有夹爪才下发）
            if use_gripper and arm.low_set_end_effector_ctr([0.0], [0.0], [0.0], state) < 1:
                print("拖动：夹爪指令失败，退出。")
                emergency_exit(arm)
                return
            next_tick += CONTROL_PERIOD
            sleep_until(next_tick)

        # 4. 控制结束后退出 Low Mode 并急停。
        emergency_exit(arm)
    finally:
        arm.set_low_mode(False)


def pf_control(arm: CArmSingleCol) -> None:
    """完整演示 PF 位置/力矩混合控制。"""
    global STOP_REQUESTED
    state: Dict = {}
    dof = int(arm.get_config().get("dof", 0))
    if dof <= 0:
        raise RuntimeError("无法获取机械臂自由度")

    try:
        # 初始化：进入 Low Mode、复位/使能、切 PV 并回到起点。
        if not prepare(arm, state):
            emergency_exit(arm)
            return

        # 3. PF 模式 + 夹爪 PF：三个来回，去程张开、回程闭合。
        if arm.low_set_robot_mode(PF_MODE) < 1:
            emergency_exit(arm)
            return
        if has_gripper(arm) and arm.low_set_end_effector_mode(EEFF_PF_MODE) < 1:
            emergency_exit(arm)
            return
        time.sleep(0.2)

        def send_pf(pos, vel, data):
            # 前馈力矩由控制器内部计算：m_force/c_force/g_force 分别为惯性/科氏/重力补偿系数
            return arm.low_pf_command(pos, vel, [0.0] * dof, data,
                                      m_force=1.0, c_force=1.0, g_force=1.0)

        for _ in range(ROUND_TRIPS):
            if STOP_REQUESTED:
                break
            if not move_segment(arm, state, send_pf,
                                MOTION_START, MOTION_TARGET, GRIPPER_CLOSE, GRIPPER_OPEN):
                break
            if not move_segment(arm, state, send_pf,
                                MOTION_TARGET, MOTION_START, GRIPPER_OPEN, GRIPPER_CLOSE):
                break

        # 4. 控制结束后退出 Low Mode 并急停。
        emergency_exit(arm)
    finally:
        arm.set_low_mode(False)


def kine_demo(arm: CArmSingleCol) -> None:
    """演示低层运动学 / 雅可比 / 零空间 / 伺服状态查询接口（无需进入 Low Mode）。"""
    dof = int(arm.get_config().get("dof", 0))
    if dof <= 0:
        raise RuntimeError("无法获取机械臂自由度")
    state: Dict = {}
    if arm.low_refresh(state) < 1:
        print("刷新底层状态失败。")
        return
    pos = list(state.get("RobotState", {}).get("joint_pos", []))
    if len(pos) < dof:
        pos = [0.0] * dof

    # 1. 伺服状态
    print("--- low_get_servo_status ---")
    status: Dict = {}
    if arm.low_get_servo_status(status) >= 1:
        print("伺服状态：", status)

    # 2. 正运动学
    print("--- low_get_forward_kine ---")
    quat_pose: List[float] = []
    if arm.low_get_forward_kine(pos, quat_pose) >= 1:
        print("正运动学位姿(x,y,z,qx,qy,qz,qw)：", quat_pose)

    # 3. 逆运动学（以正解位姿为目标，当前关节角为参考）
    print("--- low_get_inverse_kine ---")
    if quat_pose:
        jnt: List[float] = []
        if arm.low_get_inverse_kine(quat_pose, pos, jnt) >= 1:
            print("逆运动学关节角(rad)：", jnt)

    # 4. 雅可比矩阵
    print("--- low_get_jacobian ---")
    tool: List[int] = []
    mat: List[float] = []
    if arm.low_get_jacobian(pos, tool, mat) >= 1:
        print(f"雅可比矩阵（工具号 {tool}）：", mat)

    # 5. 零空间矩阵
    print("--- low_get_nullspace ---")
    tool2: List[int] = []
    mat2: List[float] = []
    if arm.low_get_nullspace(pos, 0.001, tool2, mat2) >= 1:
        print("零空间矩阵：", mat2)

    # 6. 动力学（惯性/科氏/重力/摩擦）
    print("--- low_get_dynamics ---")
    inertia, coriolis, gravity, friction = dynamics(
        arm, pos, [0.0] * dof, [0.0] * dof)
    if inertia:
        print("惯性项：", inertia)
        print("科氏项：", coriolis)
        print("重力项：", gravity)
        print("摩擦项：", friction)


def eeff_demo(arm: CArmSingleCol) -> None:
    """演示低层末端执行器控制（进入 Low Mode，末端位置模式循环控制）。"""
    if not has_gripper(arm):
        print("未检测到已使能的夹爪，跳过末端执行器控制示例。")
        return
    global STOP_REQUESTED
    STOP_REQUESTED = False
    state: Dict = {}
    try:
        if arm.set_low_mode(True) < 1:
            emergency_exit(arm)
            return
        time.sleep(0.2)
        if arm.low_reset(20) < 1:
            emergency_exit(arm)
            return
        time.sleep(1.0)
        if arm.low_set_servo_enable(True) < 1:
            emergency_exit(arm)
            return
        time.sleep(0.3)

        # 末端执行器进入 PF 模式（夹爪等）
        if arm.low_set_end_effector_mode(EEFF_PF_MODE) < 1:
            print("设置末端执行器模式失败。")
            emergency_exit(arm)
            return
        time.sleep(0.2)

        print("末端执行器循环控制中（3 秒），可按 Ctrl+C 提前结束。")
        next_tick = time.monotonic()
        for _ in range(int(3.0 / CONTROL_PERIOD)):
            if STOP_REQUESTED:
                break
            # 夹爪闭合 GRIPPER_CLOSE(rad)、速度 0、扭矩 GRIPPER_TAU(Nm)
            if arm.low_set_end_effector_ctr([GRIPPER_CLOSE], [0.0], [GRIPPER_TAU], state) < 1:
                break
            next_tick += CONTROL_PERIOD
            sleep_until(next_tick)
    finally:
        arm.set_low_mode(False)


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
    arm = CArmSingleCol(args.ip)
    controls = {
        "pv": pv_control,
        "mit": mit_control,
        "drag": drag_control,
        "pf": pf_control,
        "kine": kine_demo,
        "eeff": eeff_demo,
    }
    try:
        if not arm.is_connected():
            if arm.connect(args.ip) < 1:
                print("连接失败。")
                return 1
        controls[args.mode](arm)
        print("示例执行完成。")
        return 0
    except (RuntimeError, OSError) as error:
        print(f"错误：{error}")
        return 1
    finally:
        arm.disconnect()


if __name__ == "__main__":
    raise SystemExit(main())
