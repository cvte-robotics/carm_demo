#!/usr/bin/env python3
"""通过 EtherCAT-CAN 透传控制六自由度灵巧手。

直接运行时默认控制六轴单臂；传入 ``dual`` 时使用人形双臂控制器，分别
向左右手发送控制帧。程序依次执行全部张开、握住和竖大拇指三个整体动作。

NOTE: 本示例使用强脑灵巧手进行hand控制演示。
"""

import argparse
import sys
import time

from carm import (
    CArmDualBot,
    CArmSingleCol,
    ECAT_CAN_FLAG_BRS,
    ECAT_CAN_FLAG_EXTENDED,
)


# 单臂（六轴）与右手共用 0x7F 的 CAN ID，左手为 0x7E。
CAN_ID = 0x007F010F
RIGHT_CAN_ID = 0x007F010F
LEFT_CAN_ID = 0x007E010F
CAN_FLAGS = ECAT_CAN_FLAG_EXTENDED | ECAT_CAN_FLAG_BRS
HOST = "10.42.0.101"
PORT = 8090
ARM_INDEX = 0
CONNECT_TIMEOUT = 3.0
JOINT_DELAY = 0.05
POSE_DELAY = 1.0
DEMO_POSES = ("open", "grip", "thumbs-up")

# 指令末尾包含随关节和值变化的校验数据，因此保留设备提供的完整帧。
JOINT_COMMANDS = {
    "thumb_1": {
        "close": "7F10041C000306000001F403E8DB1400",
        "open": "7F10041C0003060000000003E89B1A00",
    },
    "thumb_2": {
        "close": "7F10041C000306000101F403E8E6D400",
        "open": "7F10041C0003060001000003E8A6DA00",
    },
    "index": {
        "close": "7F10041C000306000203E803E862AA00",
        "open": "7F10041C0003060002000003E8E2DA00",
    },
    "middle": {
        "close": "7F10041C000306000303E803E85F6A00",
        "open": "7F10041C0003060003000003E8DF1A00",
    },
    "ring": {
        "close": "7F10041C000306000403E803E8EAAA00",
        "open": "7F10041C0003060004000003E86ADA00",
    },
    "little": {
        "close": "7F10041C000306000503E803E8D76A00",
        "open": "7F10041C0003060005000003E8571A00",
    },
}

# 左手帧：CAN ID 高字节为 0x7E，与右手（0x7F）仅在首字节及校验字节不同。
LEFT_JOINT_COMMANDS = {
    "thumb_1": {
        "close": "7E10041C000306000003E803E819EB00",
        "open": "7E10041C0003060000000003E8999B00",
    },
    "thumb_2": {
        "close": "7E10041C000306000103E803E8242B00",
        "open": "7E10041C0003060001000003E8A45B00",
    },
    "index": {
        "close": "7E10041C000306000203E803E8602B00",
        "open": "7E10041C0003060002000003E8E05B00",
    },
    "middle": {
        "close": "7E10041C000306000303E803E85DEB00",
        "open": "7E10041C0003060003000003E8DD9B00",
    },
    "ring": {
        "close": "7E10041C000306000403E803E8E82B00",
        "open": "7E10041C0003060004000003E8685B00",
    },
    "little": {
        "close": "7E10041C000306000503E803E8D5EB00",
        "open": "7E10041C0003060005000003E8559B00",
    },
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


def parse_args():
    parser = argparse.ArgumentParser(
        description="通过 EtherCAT-CAN 透传控制单臂或人形双臂灵巧手"
    )
    parser.add_argument(
        "robot_type",
        nargs="?",
        choices=("single", "dual"),
        default="single",
        help="机器人类型：single 为六轴单臂（默认），dual 为人形双臂",
    )
    return parser.parse_args()


def create_robot(robot_type):
    if robot_type == "dual":
        return CArmDualBot(HOST, PORT, CONNECT_TIMEOUT)
    return CArmSingleCol(HOST, PORT, CONNECT_TIMEOUT, ARM_INDEX)


def send_joint_command(robot, joint, state):
    if isinstance(robot, CArmDualBot):
        targets = (
            ("左手", robot.set_left_ecat_passthrough_data,
             LEFT_CAN_ID, LEFT_JOINT_COMMANDS),
            ("右手", robot.set_right_ecat_passthrough_data,
             RIGHT_CAN_ID, JOINT_COMMANDS),
        )
    else:
        targets = (
            ("灵巧手", robot.set_ecat_passthrough_data, CAN_ID, JOINT_COMMANDS),
        )

    for hand_name, send_frame, can_id, commands in targets:
        frame = {
            "can_id": can_id,
            "flags": CAN_FLAGS,
            "can_fd": True,
            "data": commands[joint][state],
        }
        code = send_frame(0, frame)
        if code != 1:
            raise RuntimeError(
                "{}{}控制失败，状态={}，SDK返回码={}".format(
                    hand_name, JOINT_NAMES[joint], state, code
                )
            )
    print("  {:<8} {}".format(JOINT_NAMES[joint], state))


def execute_pose(robot, pose):
    print("执行动作：{}".format(POSE_NAMES[pose]))
    for joint, state in POSES[pose].items():
        send_joint_command(robot, joint, state)
        if JOINT_DELAY > 0:
            time.sleep(JOINT_DELAY)


def main():
    args = parse_args()
    robot = create_robot(args.robot_type)
    time.sleep(0.1)  # 等待控制器初始化
    try:
        if not robot.is_connected():
            raise RuntimeError("连接控制器失败: {}:{}".format(HOST, PORT))

        for index, pose in enumerate(DEMO_POSES):
            execute_pose(robot, pose)
            if index + 1 < len(DEMO_POSES) and POSE_DELAY > 0:
                time.sleep(POSE_DELAY)
    except (OSError, RuntimeError) as exc:
        print("error: {}".format(exc), file=sys.stderr)
        return 1
    finally:
        robot.disconnect()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
