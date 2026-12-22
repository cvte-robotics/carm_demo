# A3_takeover_teleop —— 双臂 / 四臂接管遥操作示例

> 本目录是**接管遥操作**Demo：把机械臂组织成「主臂 + 从臂」成对的遥操结构，
> 在**遥操**（人拖主臂、从臂跟随）与**推理**（模型数据流驱动从臂、主臂镜像跟随）
> 两种状态之间切换，并支持用录制的 `rec.jsonl` 数据回放来模拟推理信号。C++ 与
> Python 文件**一一对应**，双臂 / 四臂共用同一套实现，仅入口配置不同。

## Demo 一览

| Demo | C++ | Python | 说明 |
| --- | --- | --- | --- |
| 双臂接管 | `cpp/demo_takeover_dual.cpp` | `python/demo_takeover_dual.py` | 1 主臂 + 1 从臂 |
| 四臂接管 | `cpp/demo_takeover_4arm.cpp` | `python/demo_takeover_4arm.py` | 2 主臂 + 2 从臂 |
| 遥操主功能类（共用） | `cpp/carm_takeover_teleop.h/.cpp` | `python/carm_takeover_teleop.py` | 封装 N 对主从臂的遥操 / 推理逻辑 |
| 运行入口（共用） | `cpp/takeover_demo.h/.cpp` | `python/takeover_demo.py` | 键盘切换状态、回放控制 |

## 目录结构

```plaintext
A3_takeover_teleop/
├── cpp/
│   ├── CMakeLists.txt              # C++ 编译脚本
│   ├── carm_takeover_teleop.h      # 遥操主功能类（双臂/四臂通用）
│   ├── carm_takeover_teleop.cpp
│   ├── takeover_demo.h             # demo 运行入口（双臂/四臂通用）
│   ├── takeover_demo.cpp
│   ├── demo_takeover_dual.cpp      # 双臂入口（编译为 takeover_dual_demo）
│   ├── demo_takeover_4arm.cpp      # 四臂入口（编译为 takeover_4arm_demo）
│   └── gripper_mapping.h           # 主从夹爪位置映射
└── python/
    ├── carm_takeover_teleop.py     # 遥操主功能类（双臂/四臂通用）
    ├── takeover_demo.py            # demo 运行入口（双臂/四臂通用）
    ├── demo_takeover_dual.py       # 双臂入口
    └── demo_takeover_4arm.py       # 四臂入口
```

## 环境准备

```bash
# C++
source arm_control_sdk/setup.bash

# Python
pip install carm
```

## 编译（C++）

```bash
cd A3_takeover_teleop/cpp
mkdir -p build && cd build
cmake .. && make
# 生成两个可执行文件：takeover_dual_demo（双臂）、takeover_4arm_demo（四臂）
```

## 运行

参数含义：`-i/--master-ip` 主臂 IP、`-s/--slave-ip` 从臂 IP（四臂额外有
`-M/--master2-ip`、`-S/--slave2-ip`）、`-f/--force` 夹持力、`-r/--mirror` 镜像遥操、
`-p/--replay` 回放文件 `rec.jsonl`。

```bash
# 双臂接管（C++ / Python）
./takeover_dual_demo -i 10.42.0.102 -s 10.42.0.101
python3 demo_takeover_dual.py -i 10.42.0.102 -s 10.42.0.101

# 四臂接管（C++ / Python）
./takeover_4arm_demo -i 10.42.0.102 -s 10.42.0.101 -M 10.42.0.104 -S 10.42.0.103
python3 demo_takeover_4arm.py -i 10.42.0.102 -s 10.42.0.101 -M 10.42.0.104 -S 10.42.0.103

# 带推理信号回放
python3 demo_takeover_dual.py -i 10.42.0.102 -s 10.42.0.101 -p rec.jsonl
```

### 键盘控制

运行后程序进入交互状态，按键如下：

| 按键 | 功能 |
| --- | --- |
| `1` | 切换到遥操状态（人拖主臂、从臂跟随） |
| `2` | 切换到推理状态（模型数据流驱动从臂、主臂镜像跟随） |
| `p` | 播放回放（需先按 `2` 进入推理模式，且用 `-p` 指定回放文件） |
| `s` | 结束回放 |
| `空格` | 急停：仅切回遥操，不停止回放 |
| `q` | 退出 |

## 程序思路

1. **主从臂对抽象**：`CArmTakeoverTeleop` 用 `Config::pairs` 描述 N 对（主臂 + 从臂），
   1 对即双臂、2 对即四臂，遥操 / 推理逻辑与对数无关，因此双臂和四臂 Demo 只是入口
   `Config` 不同，核心实现完全复用。
2. **两种状态**：遥操时人拖主臂、从臂按关节（可选镜像，见 `gripper_mapping.h` /
   `_JOINT_MIRROR_INDICES`）与夹爪映射跟随；推理时反向，从臂由模型数据流驱动、
   主臂镜像跟随，用于采集演示或复现。
3. **回放注入**：`ReplayInjector` 读取 `rec.jsonl`，把录制到的关节角 + 夹爪位置按时间戳
   注入为模拟推理信号，可脱离真实模型验证整条链路；`p`/`s` 控制播放线程的启停
   （同一时刻最多一个回放线程）。
4. **安全**：切到推理前若检测到推理信号仍在运行会二次确认，避免机械臂跑飞；
   空格急停只切回遥操、不打断回放，便于快速接管。
