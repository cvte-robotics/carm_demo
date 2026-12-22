# pass_through —— EtherCAT 透传示例

> 本目录是通过 SDK 的 **EtherCAT 透传接口**直接收发底层 CAN / RAW 帧的示例，
> 用于不经上层规划、直接控制末端灵巧手或测试透传链路。均为 Python 脚本。

## Demo 一览

| Demo | 文件 | 说明 |
| --- | --- | --- |
| ECAT-CAN 灵巧手控制 | `ecat2can_passthrough_hand.py` | 通过 EtherCAT-CAN 转接板控制六自由度灵巧手，依次执行张开 / 握住 / 竖大拇指 |
| ECAT CAN/CAN FD 透传测试 | `ecat2can_passthrough.py` | 单帧透传的发送 / 接收 / 往返（roundtrip）测试 |
| ECAT RAW 灵巧手透传 | `ecat_passthrough_hand.py` | 基于 `set_left/right_ecat_raw_passthrough_data` 的 Tuoyuan LinkerHand O6 透传 |

## 目录结构

```plaintext
pass_through/
├── ecat2can_passthrough_hand.py   # ECAT-CAN 灵巧手控制（单臂 / 人形双臂）
├── ecat2can_passthrough.py        # ECAT CAN/CAN FD 透传收发测试
└── ecat_passthrough_hand.py       # ECAT RAW 灵巧手透传（Tuoyuan LinkerHand O6）
```

## 环境准备

```bash
pip install carm
```

## 运行

### 1. ECAT-CAN 灵巧手控制（`ecat2can_passthrough_hand.py`）

默认控制六轴单臂；传入 `dual` 时使用人形双臂控制器，分别向左右手发送控制帧。

```bash
python3 ecat2can_passthrough_hand.py single   # 六轴单臂（默认）
python3 ecat2can_passthrough_hand.py dual     # 人形双臂（左右手）
```

> 本示例使用强脑灵巧手进行 hand 控制演示，依次执行全部张开、握住、竖大拇指三个动作。

### 2. ECAT CAN/CAN FD 透传测试（`ecat2can_passthrough.py`）

```bash
# 发送一帧 CAN 数据
python3 ecat2can_passthrough.py send --can-id 0x123 --data "11 22 33"

# 接收一帧
python3 ecat2can_passthrough.py receive --can-id 0 --timeout 5

# 往返测试（CAN FD）
python3 ecat2can_passthrough.py roundtrip --can-fd --can-id 0x187E0100 \
    --flags 0x09 --data "01 02 03 04" --arm-index 0
```

### 3. ECAT RAW 灵巧手透传（`ecat_passthrough_hand.py`）

`action` 取值：`pose`（整体动作演示，默认）、`receive` / `send` / `roundtrip`
（原始透传测试）、`hold-init`。`--arm-index` 0 为左手、1 为右手。

```bash
# 依次执行全部张开、握住、竖大拇指
python3 ecat_passthrough_hand.py pose --host 10.42.0.101 --arm-index 0

# 原始透传测试
python3 ecat_passthrough_hand.py roundtrip \
    --host 10.42.0.101 --port 8090 --arm-index 0 \
    --positions 0x80 0x80 0x80 0x80 0x80 0x80 \
    --speed 0xB4 --torque 0x32 --timeout-ms 500
```

## 程序思路

- **`ecat2can_passthrough.py`** 是最基础的透传收发封装：把 CAN ID / 扩展帧 / BRS 标志 /
  数据字节组装成 SDK 的 `EcatCanFrame`，调用 `set_ecat_passthrough_data` 下发，再解析
  返回帧，`roundtrip` 用于验证「发出帧能否原样收回」。
- **`ecat2can_passthrough_hand.py`** 在透传之上封装了灵巧手动作：单臂与右手共用
  `0x7F` CAN ID、左手用 `0x7E`，把「张开 / 握住 / 竖大拇指」三个整体动作映射成各关节
  目标位置逐帧下发。
- **`ecat_passthrough_hand.py`** 走的是 ECAT RAW 透传，直接按 LinkerHand O6 的 PDO 布局
  组装 24 字节 RxPDO（`motor_pos[6] / motor_speed[6] / motor_torque[6] / sensor_query[6]`），
  并解析 188 字节 TxPDO 里的位置、速度、力矩、电流、温度、故障与力传感器数据。
