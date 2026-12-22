#!/usr/bin/env python3
"""通过 carm Python SDK 测试 EtherCAT CAN/CAN FD 透传接口。

Examples:
  python3 test_ecat_passthrough.py send --can-id 0x123 --data "11 22 33"
  python3 test_ecat_passthrough.py receive --can-id 0 --timeout 5
  python3 test_ecat_passthrough.py roundtrip --can-fd --can-id 0x187E0100 \
      --flags 0x09 --data "01 02 03 04" --arm-index 0
"""

import argparse
from concurrent.futures import thread
import re
import sys
import time

from carm import CArmSingleCol


def parse_int(value: str) -> int:
    return int(value, 0)


def normalize_hex(value: str) -> str:
    value = re.sub(r"0x", "", value, flags=re.IGNORECASE)
    value = re.sub(r"[\s,:_-]", "", value)
    if not re.fullmatch(r"[0-9a-fA-F]*", value):
        raise ValueError("data contains a non-hex character")
    if len(value) % 2 != 0:
        raise ValueError("data must contain complete bytes")
    return value.lower()


def make_frame(args: argparse.Namespace) -> dict:
    frame = {
        "can_id": args.can_id,
        "can_fd": args.can_fd,
        "data": args.data,
    }
    if args.flags is not None:
        frame["flags"] = args.flags
    return frame


def print_frame(prefix: str, frame: dict) -> None:
    frame_type = "CANFD" if frame.get("can_fd", False) else "CAN"
    can_id = int(frame.get("can_id", 0))
    flags = int(frame.get("flags", 0))
    data = frame.get("data", [])
    payload = bytes.fromhex(data) if isinstance(data, str) else bytes(data)
    pretty_data = " ".join(f"{value:02x}" for value in payload)
    print(f"{prefix} {frame_type} id=0x{can_id:08X} flags=0x{flags:02X} "
          f"len={len(payload)} data={pretty_data}")


def send_frame(robot: CArmSingleCol, args: argparse.Namespace) -> None:
    frame = make_frame(args)
    code = robot.set_ecat_passthrough_data(0, frame)
    if code != 1:
        raise RuntimeError(f"发送透传帧失败，SDK 返回码: {code}")
    print_frame("queued:", frame)


def receive_frame(robot: CArmSingleCol, args: argparse.Namespace) -> bool:
    frame = {"can_fd": args.can_fd}
    code = robot.set_ecat_passthrough_data(1, frame)
    if code == -2:
        return False
    if code != 1:
        raise RuntimeError(f"接收透传帧失败，SDK 返回码: {code}")
    print_frame("received:", frame)
    return True


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Test arm_control -> EtherCAT board -> CAN/CAN FD passthrough")
    parser.add_argument("action", choices=("send", "receive", "roundtrip"))
    parser.add_argument("--host", default="10.42.0.101")
    parser.add_argument("--port", type=int, default=8090)
    parser.add_argument("--arm-index", type=int, default=0)
    parser.add_argument("--can-id", type=parse_int, default=0)
    parser.add_argument("--flags", type=parse_int,
                        help="EXT=0x01 RTR=0x02 BRS=0x08 ESI=0x10; "
                             "EXT is inferred from CAN ID when omitted")
    parser.add_argument("--can-fd", action="store_true")
    parser.add_argument("--data", default="")
    parser.add_argument("--timeout", type=float, default=3.0,
                        help="response/poll timeout in seconds")
    parser.add_argument("--poll-ms", type=float, default=10.0)
    args = parser.parse_args()

    try:
        args.data = normalize_hex(args.data)
        max_length = 64 if args.can_fd else 8
        if len(args.data) // 2 > max_length:
            raise ValueError(f"payload exceeds {max_length} bytes")
        if args.arm_index < 0:
            raise ValueError("arm-index must be non-negative")
        if args.can_id < 0 or args.can_id > 0x1FFFFFFF:
            raise ValueError("can-id must be in the range 0..0x1FFFFFFF")
        if args.flags is not None:
            if args.flags < 0 or args.flags > 0xFF:
                raise ValueError("flags must be in the range 0..0xFF")
            allowed_flags = 0x19 if args.can_fd else 0x03
            if args.flags & ~allowed_flags:
                raise ValueError("flags are invalid for the selected CAN frame type")
            if args.can_id > 0x7FF and not args.flags & 0x01:
                raise ValueError("extended CAN ID requires EXT flag 0x01")

        robot = CArmSingleCol(args.host, args.port, args.timeout, args.arm_index)
        time.sleep(0.1)  # 等待控制器初始化

        if not robot.is_connected():
            raise RuntimeError(f"连接控制器失败: {args.host}:{args.port}")
        try:
            if args.action in ("send", "roundtrip"):
                send_frame(robot, args)
            if args.action in ("receive", "roundtrip"):
                deadline = time.monotonic() + args.timeout
                while time.monotonic() < deadline:
                    if receive_frame(robot, args):
                        break
                    time.sleep(max(args.poll_ms, 0.0) / 1000.0)
                else:
                    raise TimeoutError("no frame was available in the receive queue")
        finally:
            robot.disconnect()
    except (OSError, ValueError, RuntimeError, TimeoutError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
