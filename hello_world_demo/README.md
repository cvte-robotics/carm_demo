# hello_world_demo —— 机械臂基础入门示例

> 本目录是 `arm_control_sdk` 的入门 Demo，覆盖**六轴单臂**（`CArmSingleCol`）与
> **七轴人形双臂**（`CArmDualBot`）两类机械臂的基础接口调用。共 4 组示例，
> 每组示例的 C++ 与 Python 文件**一一对应**，从「连接 → 使能 → 状态查询 → 运动 →
> 末端执行器」走通一条完整主流程，是二次开发时优先参考的入口。

## Demo 一览

| Demo | C++ | Python | 说明 |
| --- | --- | --- | --- |
| 单臂完整接口示例 | `cpp/carm_demo.cpp` | `python/carm_demo.py` | 六轴单臂，覆盖连接、控制、状态查询、运动、夹爪、轨迹、运动学、示教、回调等接口 |
| 双臂完整接口示例 | `cpp/carm_dual_demo.cpp` | `python/carm_dual_demo.py` | 七轴人形双臂，接口同上（左右臂拆分） |
| 单臂 Low Mode 底层控制 | `cpp/low_mode_demo.cpp` | `python/low_mode_demo.py` | 底层 PV / MIT / 拖动 / PF 四种控制模式 |
| 双臂 Low Mode 底层控制 | `cpp/dual_low_mode_demo.cpp` | `python/dual_low_mode_demo.py` | 左右臂同时进入 Low Mode 的底层控制 |

## 目录结构

```plaintext
hello_world_demo/
├── cpp/                        # C++ 示例
│   ├── CMakeLists.txt          # C++ 编译脚本（依赖 arm_control_sdk）
│   ├── carm_demo.cpp           # 单臂完整接口示例（交互式命令行）
│   ├── carm_dual_demo.cpp      # 双臂完整接口示例（交互式命令行）
│   ├── low_mode_demo.cpp       # 单臂 Low Mode 底层控制
│   └── dual_low_mode_demo.cpp  # 双臂 Low Mode 底层控制
└── python/                     # Python 示例
    ├── carm_demo.py            # 单臂完整接口示例（脚本式主流程）
    ├── carm_dual_demo.py       # 双臂完整接口示例（脚本式主流程）
    ├── low_mode_demo.py        # 单臂 Low Mode 底层控制
    └── dual_low_mode_demo.py   # 双臂 Low Mode 底层控制
```

## 环境准备

- **C++**：需先声明 SDK 环境变量（指向 `arm_control_sdk`）：

  ```bash
  # 在仓库根目录 arm_control_api/ 下
  source arm_control_sdk/setup.bash
  ```

- **Python**：需安装 `carm` 包：

  ```bash
  pip install carm
  # 或离线安装：cd arm_control_sdk/carm_python && pip install .
  ```

## 一、carm_demo / carm_dual_demo —— 完整接口示例

这两个 Demo 覆盖 SDK 的完整接口，C++ 版是**交互式命令行**（输入指令逐条执行），
Python 版是**脚本式主流程**（一次跑通固定流程）。

### C++ 编译

```bash
cd hello_world_demo/cpp
mkdir -p build && cd build
cmake .. && make
```

### C++ 运行

```bash
./carm_demo        # 单臂
./carm_dual_demo   # 双臂
```

进入后输入指令回车执行，输入 `q` 退出。常用指令：

| 指令 | 功能 | 指令 | 功能 |
| --- | --- | --- | --- |
| `c` | 连接机械臂 | `mj` / `mp` | 运动到关节 / 笛卡尔点位 |
| `r` | 复位（set_ready） | `mlj` / `mlp` | 关节 / 笛卡尔直线运动 |
| `cm` | 切换控制模式（如 MIT） | `pvtj` / `pvtp` | PVT 轨迹运动 |
| `se` | 伺服使能 | `ct` | 循环运动测试 |
| `le` | 设置速度等级 | `sgg` | 打开 / 关闭夹爪 |
| `mh` | 运动到零位 | `ik` / `fk` | 逆 / 正运动学测试 |
| `p` | 打印关节位置与位姿 | `ts` | 停止当前任务 |

### Python 运行

```bash
cd hello_world_demo/python
python3 carm_demo.py         # 单臂（默认 IP 10.42.0.101）
python3 carm_dual_demo.py    # 双臂（默认 IP 10.42.0.101）
```

脚本会自动完成：连接 → 注册回调 → 使能 → 回零 → 查询版本/配置/状态 →
末端位姿微调 → 夹爪控制 → 恢复安全位置 → 断连。

## 二、low_mode_demo / dual_low_mode_demo —— Low Mode 底层控制

Low Mode 是绕过上层规划的**底层透传控制**，本 Demo 展示 PV（位置-速度）、
MIT（力位混合）、拖动（电流）、PF（位置-力）四种控制模式，以及运动学 `kine`
和末端执行器 `eeff` 两个附加示例。每个控制函数都完整走一遍：

> 进入 Low Mode → 复位/使能 → 回到起点 → 执行控制 → 退出 Low Mode → 急停。

> **安全提示**：机械臂无抱闸，示例全程**不下使能**，避免失能后下坠；运行前必须
> 确认工作空间内无人、急停可用，并显式传入 `--run` 确认已完成现场检查。

### 运行

```bash
# C++（先编译，见上文）
./low_mode_demo 10.42.0.101 pv --run
./dual_low_mode_demo 10.42.0.101 pv --run

# Python
python3 low_mode_demo.py pv --ip 10.42.0.101 --run
python3 dual_low_mode_demo.py pv --ip 10.42.0.101 --run
```

`mode` 取值：`pv` / `mit` / `drag` / `pf` / `kine` / `eeff`。

## 程序思路

- **完整接口示例**：C++ 版把每个 SDK 接口包装成独立函数，再用一张
  `命令字符串 → 函数指针` 的映射表（见 `carm_demo.cpp` 末尾 `cmd_handle`）驱动，
  便于交互式逐条测试；Python 版按相同接口顺序写成脚本主流程，直接复制粘贴即可改造成
  自己的业务流程。
- **Low Mode 示例**：底层控制高频下发指令，示例内置了「相邻指令位置/速度差上限」等
  安全检查（`kPosGapLimit` / `kVelGapLimit` / `kTauLimit`），演示了 MIT 增益
  （`kp` / `kd`）的逐关节配置方式，可作为底层力控、柔顺控制的起点。
