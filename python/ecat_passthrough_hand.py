#!/usr/bin/env python3
"""基于 carm Python SDK 通过 ECAT RAW 透传控制 Tuoyuan LinkerHand O6。

The PDO layout comes from "PIC32 EtherCAT Slave.xml":

RxPDO (controller -> hand), 24 bytes:
  motor_pos[6], motor_speed[6], motor_torque[6], sensor_query[6]

TxPDO (hand -> controller), 188 bytes:
  position[6], speed[6], torque[6], current[6], temperature[6], fault[6],
  sensor_type, sensor_index, sensor_row, sensor_column,
  combined_force_1 (uint16 LE), combined_force_2 (uint16 LE),
  sensor_data[144]

Joint order:
  1 thumb bend, 2 thumb lateral, 3 index, 4 middle, 5 ring, 6 little

运动示例（依次执行全部张开、握住、竖大拇指三个整体动作）:
  左臂：
  python3 ecat_passthrough_hand.py pose --arm-index 0
  右臂：
  python3 ecat_passthrough_hand.py pose --arm-index 1

原始透传测试:

  python3 ecat_passthrough_hand.py roundtrip \
      --host 10.42.0.101 --port 8090 --arm-index 0 \
      --positions 0x80 0x80 0x80 0x80 0x80 0x80 \
      --speed 0xB4 --torque 0x32 --timeout-ms 500

  python3 ecat_passthrough_hand.py roundtrip \
      --host 10.42.0.101 --port 8090 --arm-index 0 \
      --positions 0xFE 0xFE 0xFE 0xFE 0xFE 0xFE \
      --speed 0xB4 --torque 0x32 --timeout-ms 500
"""

import argparse
import re
import sys
import time
from typing import Any, Dict, Optional, Sequence

from carm import CArmDualBot


CTRL_BYTES = 24
STATUS_BYTES = 188
JOINT_COUNT = 6
DEFAULT_SPEED = 0xB4
DEFAULT_TORQUE = 0x32
HOST = "10.42.0.101"
PORT = 8090
CONNECT_TIMEOUT = 3.0
JOINT_DELAY = 0.05
POSE_DELAY = 1.0
DEMO_POSES = ("open", "grip", "thumbs-up")

# 关节目标位置（0-255，设备相关，可按需调整）：0xFE 收紧、0x00 张开，
# 0x80 为初始中立位置（与后端测试程序示例一致）。
OPEN_POS = 0xFE
CLOSE_POS = 0xA0
INITIAL_POS = 0x80

# 各关节张开/收紧目标位置；JOINT_ORDER 与 PDO motor_pos[6] 一一对应。
JOINT_ORDER = ("thumb_1", "thumb_2", "index", "middle", "ring", "little")
JOINT_POSITIONS = {
    "thumb_1": {"open": OPEN_POS, "close": CLOSE_POS},
    "thumb_2": {"open": OPEN_POS, "close": CLOSE_POS},
    "index": {"open": OPEN_POS, "close": CLOSE_POS},
    "middle": {"open": OPEN_POS, "close": CLOSE_POS},
    "ring": {"open": OPEN_POS, "close": CLOSE_POS},
    "little": {"open": OPEN_POS, "close": CLOSE_POS},
}

JOINT_NAMES = {
    "thumb_1": "大拇指-1",
    "thumb_2": "大拇指-2",
    "index": "食指",
    "middle": "中指",
    "ring": "无名指",
    "little": "小指",
}

POSES = {
    "open": {
        "thumb_1": "open",
        "thumb_2": "open",
        "index": "open",
        "middle": "open",
        "ring": "open",
        "little": "open",
    },
    "grip": {
        "thumb_1": "close",
        "thumb_2": "close",
        "index": "close",
        "middle": "close",
        "ring": "close",
        "little": "close",
    },
    "thumbs-up": {
        "thumb_1": "open",
        "thumb_2": "open",
        "index": "close",
        "middle": "close",
        "ring": "close",
        "little": "close",
    },
}

POSE_NAMES = {
    "open": "全部张开",
    "grip": "握住",
    "thumbs-up": "竖大拇指",
}


def parse_byte(value: str) -> int:
    text = value.strip()
    try:
        number = int(text, 0)
    except ValueError:
        if re.fullmatch(r"[0-9a-fA-F]{1,2}", text):
            number = int(text, 16)
        else:
            raise argparse.ArgumentTypeError(f"invalid byte value: {value}")
    if not 0 <= number <= 0xFF:
        raise argparse.ArgumentTypeError(f"byte value must be in 0..255: {value}")
    return number


def parse_hex(value: str) -> bytes:
    cleaned = re.sub(r"0x", "", value, flags=re.IGNORECASE)
    cleaned = re.sub(r"[\s,:_-]", "", cleaned)
    if not re.fullmatch(r"[0-9a-fA-F]*", cleaned):
        raise ValueError("data contains a non-hex character")
    if len(cleaned) % 2:
        raise ValueError("data must contain complete bytes")
    return bytes.fromhex(cleaned)


def format_bytes(data: Sequence[int]) -> str:
    return " ".join(f"{value:02x}" for value in data)


def expand_six(values: Sequence[int], name: str) -> bytes:
    if len(values) == 1:
        return bytes(values * JOINT_COUNT)
    if len(values) == JOINT_COUNT:
        return bytes(values)
    raise ValueError(f"{name} requires either one value or six values")


def build_ctrl_payload(args: argparse.Namespace,
                       positions_override: Optional[Sequence[int]] = None) -> bytes:
    if args.data is not None:
        if positions_override is not None:
            raise ValueError("internal error: raw data cannot use a position override")
        payload = parse_hex(args.data)
        if len(payload) != CTRL_BYTES:
            raise ValueError(
                f"Tuoyuan O6 CTRL payload must be exactly {CTRL_BYTES} bytes "
                f"(got {len(payload)})"
            )
        return payload

    positions = positions_override if positions_override is not None else args.positions
    if positions is None:
        raise ValueError("send/roundtrip requires --positions or --data")
    if len(positions) != JOINT_COUNT:
        raise ValueError("--positions requires exactly six values")

    speeds = expand_six(args.speed, "--speed")
    torques = expand_six(args.torque, "--torque")
    sensor_query = bytes((
        args.sensor_index,
        args.sensor_row,
        args.sensor_column,
        0,
        0,
        0,
    ))
    payload = bytes(positions) + speeds + torques + sensor_query
    if len(payload) != CTRL_BYTES:
        raise AssertionError("invalid CTRL payload size")
    return payload


def parse_status_payload(payload: bytes) -> Dict[str, Any]:
    if len(payload) != STATUS_BYTES:
        raise ValueError(
            f"Tuoyuan O6 STATUS payload must be exactly {STATUS_BYTES} bytes "
            f"(got {len(payload)})"
        )

    return {
        "position": payload[0:6],
        "speed": payload[6:12],
        "torque": payload[12:18],
        "current": payload[18:24],
        "temperature": payload[24:30],
        "fault": payload[30:36],
        "sensor_type": payload[36],
        "sensor_index": payload[37],
        "sensor_row": payload[38],
        "sensor_column": payload[39],
        "combined_force_1": int.from_bytes(payload[40:42], "little"),
        "combined_force_2": int.from_bytes(payload[42:44], "little"),
        "sensor_data": payload[44:188],
    }


def print_ctrl(prefix: str, payload: bytes) -> None:
    print(f"{prefix} RAW ECAT CTRL len={len(payload)} data={format_bytes(payload)}")
    print(f"  position: {format_bytes(payload[0:6])}")
    print(f"  speed:    {format_bytes(payload[6:12])}")
    print(f"  torque:   {format_bytes(payload[12:18])}")
    print(f"  sensor:   {format_bytes(payload[18:24])}")


def print_status(prefix: str, payload: bytes, show_sensor_data: bool) -> None:
    status = parse_status_payload(payload)
    print(f"{prefix} RAW ECAT STATUS len={len(payload)}")
    for index, joint in enumerate(JOINT_ORDER):
        name = JOINT_NAMES[joint]
        print(
            f"  joint {index + 1} {name:14s}: "
            f"pos={status['position'][index]:3d} "
            f"speed={status['speed'][index]:3d} "
            f"torque={status['torque'][index]:3d} "
            f"current={status['current'][index]:3d} "
            f"temp={status['temperature'][index]:3d} "
            f"fault=0x{status['fault'][index]:02x}"
        )
    print(
        "  sensor: "
        f"type={status['sensor_type']} index={status['sensor_index']} "
        f"row={status['sensor_row']} column={status['sensor_column']} "
        f"force1={status['combined_force_1']} "
        f"force2={status['combined_force_2']}"
    )
    if show_sensor_data:
        print(f"  sensor_data[144]: {format_bytes(status['sensor_data'])}")


def raw_passthrough(robot: CArmDualBot, arm_index: int, mode: int,
                    payload: Optional[bytes], timeout_ms: int) -> tuple:
    """通过 SDK 新增接口执行 ECAT RAW 透传。

    :param robot: :class:`CArmDualBot` 实例。
    :param arm_index: 0 表示左手，1 表示右手。
    :param mode: 0-发送，1-接收，2-发送并等待响应。
    :param payload: 发送字节；mode=0/2 必填，mode=1 传 None。
    :param timeout_ms: mode=2 的后端响应超时；单位 ms。
    :return: ``(code, response_bytes)``。code 含义与 SDK 一致：
        1 成功；-1 SDK 通信失败；-2 后端拒绝或执行失败；-3 后端响应格式异常。
    """
    data = list(payload) if payload is not None else []
    if arm_index == 0:
        code = robot.set_left_ecat_raw_passthrough_data(mode, data, timeout_ms)
    elif arm_index == 1:
        code = robot.set_right_ecat_raw_passthrough_data(mode, data, timeout_ms)
    else:
        raise ValueError("arm_index must be 0 (left hand) or 1 (right hand)")
    return code, bytes(data)


def receive_status(robot: CArmDualBot, args: argparse.Namespace) -> bytes:
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        code, payload = raw_passthrough(robot, args.arm_index, 1, None, args.timeout_ms)
        if code == 1:
            parse_status_payload(payload)
            return payload
        if code != -2:
            raise RuntimeError(f"接收 ECAT RAW 状态失败，SDK 返回码: {code}")
        time.sleep(max(args.poll_ms, 0.0) / 1000.0)
    raise TimeoutError("no Tuoyuan O6 RAW STATUS payload was available")


def build_joint_payload(positions: Sequence[int], args: argparse.Namespace) -> bytes:
    """由 6 关节位置构建 24 字节 CTRL 载荷（pos[6]+speed[6]+torque[6]+sensor[6]）。"""
    speeds = expand_six(args.speed, "--speed")
    torques = expand_six(args.torque, "--torque")
    sensor_query = bytes((
        args.sensor_index,
        args.sensor_row,
        args.sensor_column,
        0,
        0,
        0,
    ))
    payload = bytes(positions) + speeds + torques + sensor_query
    if len(payload) != CTRL_BYTES:
        raise AssertionError("invalid CTRL payload size")
    return payload


def execute_pose(robot: CArmDualBot, args: argparse.Namespace, pose: str) -> None:
    """依次运动各手指关节，完成一个整体动作（参考 ecat2can_passthrough_hand）。

    每步仅更新目标关节的位置并发送完整 24 字节 CTRL 载荷，其余关节保持当前值，
    从而让各手指按顺序运动。
    """
    hand_name = "左手" if args.arm_index == 0 else "右手"
    print("执行动作：{}".format(POSE_NAMES[pose]))
    positions = [INITIAL_POS] * JOINT_COUNT  # 初始中立位置
    for index, joint in enumerate(JOINT_ORDER):
        state = POSES[pose][joint]
        positions[index] = JOINT_POSITIONS[joint][state]
        payload = build_joint_payload(positions, args)
        code, _ = raw_passthrough(robot, args.arm_index, 0, payload, args.timeout_ms)
        if code != 1:
            raise RuntimeError(
                "{}{}控制失败，状态={}，SDK返回码={}".format(
                    hand_name, JOINT_NAMES[joint], state, code
                )
            )
        print("  {:<8} {}".format(JOINT_NAMES[joint], state))
        if JOINT_DELAY > 0:
            time.sleep(JOINT_DELAY)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="SDK -> Tuoyuan LinkerHand O6 ECAT RAW passthrough "
                    "(CArmDualBot set_left/right_ecat_raw_passthrough_data)"
    )
    parser.add_argument(
        "action",
        nargs="?",
        default="pose",
        choices=("pose", "receive", "send", "roundtrip", "hold-init"),
        help="pose 为整体动作演示（默认），其余为原始透传测试",
    )
    parser.add_argument("--host", default=HOST)
    parser.add_argument("--port", type=int, default=PORT)
    parser.add_argument("--arm-index", type=int, default=0,
                        help="0 为左手，1 为右手")
    parser.add_argument(
        "--positions",
        type=parse_byte,
        nargs=JOINT_COUNT,
        metavar=("THUMB", "THUMB_LAT", "INDEX", "MIDDLE", "RING", "LITTLE"),
        help="six target positions, each 0..255",
    )
    parser.add_argument(
        "--speed",
        type=parse_byte,
        nargs="+",
        default=[DEFAULT_SPEED],
        help="one speed for all joints or six speeds; default 0xB4",
    )
    parser.add_argument(
        "--torque",
        type=parse_byte,
        nargs="+",
        default=[DEFAULT_TORQUE],
        help="one torque limit for all joints or six limits; default 0x32",
    )
    parser.add_argument("--sensor-index", type=parse_byte, default=0)
    parser.add_argument("--sensor-row", type=parse_byte, default=0)
    parser.add_argument("--sensor-column", type=parse_byte, default=0)
    parser.add_argument("--data", help="complete 24-byte CTRL payload in hex")
    parser.add_argument("--timeout", type=float, default=3.0)
    parser.add_argument("--timeout-ms", type=int, default=500)
    parser.add_argument("--poll-ms", type=float, default=10.0)
    parser.add_argument("--show-sensor-data", action="store_true")
    args = parser.parse_args()

    if args.arm_index not in (0, 1):
        parser.error("--arm-index must be 0 (left hand) or 1 (right hand)")
    if args.timeout <= 0:
        parser.error("--timeout must be positive")
    if not 1 <= args.timeout_ms <= 5000:
        parser.error("--timeout-ms must be in the range 1..5000")
    if args.data is not None and args.positions is not None:
        parser.error("--data cannot be combined with --positions")
    if args.action in ("pose", "receive", "hold-init") and args.data is not None:
        parser.error(f"{args.action} does not accept --data")
    if args.action in ("pose", "receive") and args.positions is not None:
        parser.error(f"{args.action} does not accept --positions")

    hand_name = "left" if args.arm_index == 0 else "right"
    try:
        robot = CArmDualBot(args.host, args.port, CONNECT_TIMEOUT)
        time.sleep(0.1)  # 等待控制器初始化
        try:
            if not robot.is_connected():
                raise RuntimeError(
                    f"连接控制器失败: {args.host}:{args.port}"
                )
            print(f"operating on {hand_name} hand (arm_index={args.arm_index})")

            if args.action == "pose":
                for index, pose in enumerate(DEMO_POSES):
                    execute_pose(robot, args, pose)
                    if index + 1 < len(DEMO_POSES) and POSE_DELAY > 0:
                        time.sleep(POSE_DELAY)
            elif args.action == "receive":
                payload = receive_status(robot, args)
                print_status("received:", payload, args.show_sensor_data)
            elif args.action == "hold-init":
                status_payload = receive_status(robot, args)
                status = parse_status_payload(status_payload)
                print_status("current:", status_payload, args.show_sensor_data)
                ctrl_payload = build_ctrl_payload(args, status["position"])
                code, _ = raw_passthrough(robot, args.arm_index, 0,
                                          ctrl_payload, args.timeout_ms)
                if code != 1:
                    raise RuntimeError(f"发送 hold/init 指令失败，SDK 返回码: {code}")
                print_ctrl("queued hold/init:", ctrl_payload)
            else:
                ctrl_payload = build_ctrl_payload(args)
                mode = 0 if args.action == "send" else 2
                code, response = raw_passthrough(robot, args.arm_index, mode,
                                                 ctrl_payload, args.timeout_ms)
                if code != 1:
                    raise RuntimeError(f"ECAT RAW 透传失败，SDK 返回码: {code}")
                print_ctrl("queued:" if mode == 0 else "request:", ctrl_payload)
                if mode == 2:
                    print_status("response:", response, args.show_sensor_data)
        finally:
            robot.disconnect()
    except (OSError, ValueError, RuntimeError, TimeoutError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
