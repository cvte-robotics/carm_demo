#!/usr/bin/env python3
"""四臂接管遥操作 demo（2 主臂 + 2 从臂）—— Python 版。

用法: python3 demo_takeover_4arm.py [选项]
"""
import argparse

from carm_takeover_teleop import Config, PairConfig
from takeover_demo import run_takeover_demo


def main():
    parser = argparse.ArgumentParser(
        description="四臂接管遥操作 demo（2 主臂 + 2 从臂）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("-i", "--master1-ip", default="10.42.0.102",
                        help="主臂1 IP")
    parser.add_argument("-s", "--slave1-ip", default="10.42.0.101",
                        help="从臂1 IP")
    parser.add_argument("-M", "--master2-ip", default="10.42.0.104",
                        help="主臂2 IP")
    parser.add_argument("-S", "--slave2-ip", default="10.42.0.103",
                        help="从臂2 IP")
    parser.add_argument("-f", "--force", type=float, default=30.0,
                        help="夹持力")
    parser.add_argument("-r", "--mirror", type=int, default=0,
                        help="镜像遥操（0/1）")
    parser.add_argument("-p", "--replay", default="",
                        help="回放 rec.jsonl 作为模拟推理信号")
    args = parser.parse_args()

    cfg = Config(pairs=[
        PairConfig(args.master1_ip, args.slave1_ip),
        PairConfig(args.master2_ip, args.slave2_ip),
    ])
    if args.force > 0.0:
        cfg.clamping_force = args.force
    else:
        print("夹持力必须大于0夹爪才能移动")
    cfg.mirror_control = args.mirror != 0

    return run_takeover_demo(cfg, 2, args.replay)


if __name__ == "__main__":
    raise SystemExit(main())
