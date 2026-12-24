# tracking_demo —— 高频跟踪示例（五次多项式轨迹）

> 本目录演示**沿预定轨迹的高频跟踪**：用**五次多项式**（端点速度/加速度为零）规划一条
> 平滑路径，起点为关节零位、目标点为 `low_mode_demo` 的关节角，随后以固定周期高频下发
> 跟踪指令，模拟视觉伺服、遥操作回放等「需要高频下发」的跟踪场景。
>
> 包含三组示例，C++ 与 Python 文件**一一对应**，且**单臂 / 双臂分开**：
>
> - **Low Mode 关节跟踪**：在底层 Low Mode 下用 PV / MIT 指令高频跟踪关节轨迹；
> - **track_joint 关节跟踪**：用高层 `track_joint` 高频跟踪关节轨迹；
> - **track_pose 位姿跟踪**：用高层 `track_pose` 高频跟踪笛卡尔位姿轨迹。

## Demo 一览

| Demo | 单臂 | 双臂 | 说明 |
| --- | --- | --- | --- |
| Low Mode 关节跟踪 | `low_track_joint_demo` | `dual_low_track_joint_demo` | 底层 PV / MIT 高频跟踪五次关节轨迹 |
| 关节跟踪 | `track_joint_demo` | `dual_track_joint_demo` | 高层 `track_joint` 高频跟踪五次关节轨迹 |
| 位姿跟踪 | `track_pose_demo` | `dual_track_pose_demo` | 高层 `track_pose` 高频跟踪五次笛卡尔轨迹 |

> **测试前提**：各 Demo 在开始跟踪前都会先用 `move_joint` 把机械臂回到测试路径的
> **起始点**（关节零位），避免起点不匹配导致运动跳变。

## 目录结构

```plaintext
tracking_demo/
├── cpp/
│   ├── CMakeLists.txt                 # C++ 编译脚本
│   ├── quintic_traj.h                 # 五次多项式轨迹工具（共用头文件）
│   ├── low_track_joint_demo.cpp       # 单臂 Low Mode 关节跟踪
│   ├── dual_low_track_joint_demo.cpp  # 双臂 Low Mode 关节跟踪
│   ├── track_joint_demo.cpp           # 单臂 track_joint 关节跟踪
│   ├── dual_track_joint_demo.cpp      # 双臂 track_joint 关节跟踪
│   ├── track_pose_demo.cpp            # 单臂 track_pose 位姿跟踪
│   └── dual_track_pose_demo.cpp       # 双臂 track_pose 位姿跟踪
├── python/
│   ├── tracking_traj.py               # 五次多项式轨迹工具（共用模块）
│   ├── low_track_joint_demo.py        # 单臂 Low Mode 关节跟踪
│   ├── dual_low_track_joint_demo.py   # 双臂 Low Mode 关节跟踪
│   ├── track_joint_demo.py            # 单臂 track_joint 关节跟踪
│   ├── dual_track_joint_demo.py       # 双臂 track_joint 关节跟踪
│   ├── track_pose_demo.py             # 单臂 track_pose 位姿跟踪
│   └── dual_track_pose_demo.py        # 双臂 track_pose 位姿跟踪
└── README.md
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
cd tracking_demo/cpp
mkdir -p build && cd build
cmake .. && make
# 生成：low_track_joint_demo / dual_low_track_joint_demo / track_joint_demo / dual_track_joint_demo / track_pose_demo / dual_track_pose_demo
```

## 一、Low Mode 关节跟踪

以五次多项式生成「零位 → 目标关节角 → 零位」的关节轨迹，在 Low Mode 下高频下发。
目标关节角与 `low_mode_demo` 一致：单臂 `[1.0, 1.5, -1.5, 1.0, -1.0, 1.0]`（A 系列 6 轴），
双臂左 `[-0.2, 0.2, 0.2, -0.2, 0.2, -0.2, 0.2]`、右 `[-0.2×7]`（D 系列 7 轴）。

### 运行

```bash
# 单臂（C++ / Python）
./low_track_joint_demo --ip 10.42.0.101 --mode mit --run
python3 low_track_joint_demo.py --ip 10.42.0.101 --mode mit --run

# 双臂（C++ / Python）
./dual_low_track_joint_demo --ip 10.42.0.101 --mode pv --run
python3 dual_low_track_joint_demo.py --ip 10.42.0.101 --mode pv --run
```

### 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `--ip` | `10.42.0.101` | 控制器 IP |
| `--port` | `8090` | 控制器端口 |
| `--mode` | `mit` | 控制模式：`pv`（PV 位置/速度）/ `mit`（MIT 力位混合，带重力补偿） |
| `--rounds` | `1` | 来回次数 |
| `--duration` | `3.0` | 单程运动时长(s) |
| `--period-ms` | `10` | 控制周期(ms)，10ms=100Hz 高频下发 |
| `--run` | — | 必填，确认已完成现场安全检查 |

## 二、track_joint 关节跟踪

以五次多项式生成「零位 → 目标关节角 → 零位」的关节轨迹，用高层 `track_joint`（单臂）/
`track_left/right_joint`（双臂）高频跟踪。目标关节角与 Low Mode 关节跟踪一致。

### 运行

```bash
# 单臂（C++ / Python）
./track_joint_demo --ip 10.42.0.101 --mode mit --run
python3 track_joint_demo.py --ip 10.42.0.101 --mode mit --run

# 双臂（C++ / Python）
./dual_track_joint_demo --ip 10.42.0.101 --mode mit --run
python3 dual_track_joint_demo.py --ip 10.42.0.101 --mode mit --run
```

### 参数

与 `track_pose` 一致（`--mode` 支持 `pos` / `mit`，`--ip`、`--port`、`--rounds`、
`--duration`、`--period-ms`、`--run`），只是没有 `--dx / --dy / --dz`。

## 三、track_pose 位姿跟踪

以五次多项式生成「当前法兰位姿 → 平移 (--dx,--dy,--dz) 后的位姿 → 回起点」的笛卡尔轨迹，
姿态四元数保持不变，高频调用 `track_pose`（单臂）/ `track_left/right_pose`（双臂）跟踪。

### 运行

```bash
# 单臂（C++ / Python）
./track_pose_demo --ip 10.42.0.101 --mode mit --run
python3 track_pose_demo.py --ip 10.42.0.101 --mode mit --run

# 双臂（C++ / Python）
./dual_track_pose_demo --ip 10.42.0.101 --mode pos --run
python3 dual_track_pose_demo.py --ip 10.42.0.101 --mode pos --run
```

### 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `--mode` | `mit` | 控制模式：`pos`（位置模式）/ `mit`（MIT 模式，自动设置 kp/kd） |
| `--dx` / `--dy` / `--dz` | `0` / `0` / `0.10` | 目标位姿相对起点的平移量(m) |
| `--period-ms` | `10` | 控制周期(ms)，10ms=100Hz |
| 其余 | 同关节跟踪 | `--ip`、`--port`、`--rounds`、`--duration`、`--run` |

## 控制模式选择

各 Demo 都通过 `--mode` 提供控制模式选择：

- **Low Mode 关节跟踪**：`pv` 走底层位置/速度控制，`mit` 走底层 MIT（位置 + 速度 +
  力矩，带 kp/kd 与重力补偿），对应 `low_pv_command` / `low_mit_command`。
- **track_joint / track_pose**：`pos` 用位置模式（`set_control_mode(1)`），`mit` 用 MIT 模式
  （`set_control_mode(2)` 并设置运动参数 kp/kd）。

## 夹爪（末端执行器）

所有 Demo 运行时会先判断是否安装且已使能夹爪（`get_eeff_connect()` 且 `get_eeff_state() == 1`）：

- **有夹爪**：随轨迹同步开合 —— 每个来回夹爪从**限位（闭合，`limit_upper`）走到 0（张开）**，
  再回到限位。Low Mode 关节跟踪走 `low_set_end_effector_ctr`（末端执行器切 PF 模式），
  track_joint / track_pose 走 `track_joint` / `track_pose` 的 `eeff_pos` 参数。
- **无夹爪**：自动跳过所有夹爪接口，只控机械臂（track_joint / track_pose 的 `eeff_pos` 传 -1
  表示不更新夹爪）。

## 程序思路

1. **五次多项式轨迹**（见 `quintic_traj.h` / `tracking_traj.py`）：用
   `s(u) = 10u³ − 15u⁴ + 6u⁵` 在起点与终点之间插值，保证起止时刻速度、加速度均为零，
   避免启停冲击；轨迹按 `--period-ms` 采样成点序列后逐个高频下发。
2. **回到起点**：跟踪前先 `move_joint`（高层点到点）回到关节零位，使实际位置与轨迹
   首点一致，随后读取法兰位姿作为 `track_pose` 的轨迹起点。
3. **高频下发**：Low Mode 关节跟踪用 `low_pv_command` / `low_mit_command` 逐点下发；
   track_joint 直接逐点下发关节角；track_pose 把位置轨迹点 + 固定四元数拼成 7 维位姿后
   高频调用对应接口。
4. **安全**：默认要求显式 `--run` 才允许运动；Low Mode 示例全程不下使能（机械臂无抱闸），
   结束后退出 Low Mode 再急停；track_joint / track_pose 结束后 `task_stop` 并恢复位置模式。
