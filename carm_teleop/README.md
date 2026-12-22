# carm_teleop —— 单臂摇操作 / 遥操作跟随示例

> 本目录是**单臂摇操作（遥操作）**Demo：人直接拖拽「主臂」，从臂实时跟随主臂的
> 关节角与夹爪，实现一对一的示教跟随。针对「跟随」给出了两种实现路径，C++ 与
> Python 文件**一一对应**：
>
> - **高层跟随**（`track_joint`）：由规划器处理，发送接口简单；
> - **底层透传**（Low Mode MIT）：绕过规划、逐关节下发刚度/阻尼，跟随更直接、可控。

## Demo 一览

| Demo | C++ | Python | 说明 |
| --- | --- | --- | --- |
| 高层跟随摇操作 | `cpp/carm_tracking_teleop.cpp` | `python/carm_tracking_teleop.py` | 从臂用高层 `track_joint` 跟随主臂 |
| 底层 MIT 摇操作 | `cpp/carm_low_teleop.cpp` | `python/carm_low_teleop.py` | 从臂用 Low Mode MIT 指令跟随主臂 |
| 底层 MIT 摇操作（旧 SDK） | — | `python/low_teleop_old_sdk.py` | 适配旧版 SDK（无前馈补偿参数，客户端自算重力补偿） |

## 目录结构

```plaintext
carm_teleop/
├── cpp/
│   ├── CMakeLists.txt                 # C++ 编译脚本
│   ├── carm_tracking_teleop.cpp       # 高层 track_joint 跟随（回调驱动）
│   └── carm_low_teleop.cpp            # 底层 Low Mode MIT 跟随
└── python/
    ├── carm_tracking_teleop.py        # 高层 track_joint 跟随（回调驱动）
    ├── carm_low_teleop.py             # 底层 Low Mode MIT 跟随
    └── low_teleop_old_sdk.py          # 底层 MIT 跟随（旧版 SDK 适配，legacy）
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
cd carm_teleop/cpp
mkdir -p build && cd build
cmake .. && make
```

## 运行

参数含义：`-i/--master-ip` 主臂 IP（被拖的臂，默认 `10.42.0.102`）、
`-s/--slave-ip` 从臂 IP（跟随的臂，默认 `10.42.0.101`）、
`-g/--gripper-scale` 夹爪跟随缩放、`-f/--frequency` 控制频率（底层版）。

```bash
# 高层跟随（C++ / Python）
./carm_tracking_teleop -i 10.42.0.102 -s 10.42.0.101
python3 carm_tracking_teleop.py -i 10.42.0.102 -s 10.42.0.101

# 底层 MIT 跟随（C++ / Python）
./carm_low_teleop -i 10.42.0.102 -s 10.42.0.101
python3 carm_low_teleop.py -i 10.42.0.102 -s 10.42.0.101

# 底层 MIT 跟随（旧版 SDK）
python3 low_teleop_old_sdk.py -i 10.42.0.102 -s 10.42.0.101
```

## 程序思路

两个版本都把「人拖主臂、从臂跟随」拆成一致的**主从结构**：

1. **主臂进入可拖动状态**：高层版把主臂设为控制模式 3（关节拖动）；底层版把主臂设为
   CURRENT 模式，零前馈力矩 + 重力补偿（`g_force = 1.0`），实现 backdrivable 拖拽。
2. **从臂跟随**：
   - 高层版把主臂关节角更新回调里直接调用 `track_joint` 下发，**由状态回调驱动**，
     不另起轮询线程；
   - 底层版以主臂实际关节角 / 关节速度为 MIT 目标，配逐关节位置刚度 `kp` 与阻尼
     `kd`（`KP_SLAVE` / `KD_SLAVE`）完成跟随。
3. **夹爪跟随**：从臂夹爪按「主从限位映射」把主臂夹爪位置换算成从臂夹爪目标，
   高层版用 `track_joint` 的夹爪位，底层版用 `low_set_end_effector_ctr`。
4. **安全前提**：启动前先用高层 `move_joint` 把主从臂同步到零点，再进入跟随/低层模式，
   避免初始偏差导致从臂跳变。

`low_teleop_old_sdk.py` 是针对旧版 SDK 的兼容版本：旧接口的 `low_current_command` /
`low_mit_command` 没有 `g_force / m_force / c_force` 等前馈补偿参数，因此客户端通过
`low_get_dynamics` 自行计算重力补偿力矩，再作为 `tau` 下发。
