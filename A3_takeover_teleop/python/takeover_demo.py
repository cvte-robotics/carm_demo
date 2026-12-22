#!/usr/bin/env python3
"""接管遥操作 demo 运行入口（双臂 / 四臂通用）—— Python 版。

对应 C++ 的 ``takeover_demo.h/.cpp``：
  - 初始化后进入遥操；
  - 键盘切换遥操 / 推理，控制回放；
  - ``p`` 启动一个回放线程，``s`` 结束并回收（同一时刻最多一个）；
  - 空格急停只切回遥操，不停止回放。
"""
import json
import os
import select
import signal
import sys
import termios
import threading
import time

from carm_takeover_teleop import CArmTakeoverTeleop

g_running = True

_K_PLAY = 'p'
_K_STOP = 's'
_K_ESTOP = ' '


def _signal_handler(sig, frame):
    global g_running
    print(f"\n捕获到信号 {sig}, 准备退出...")
    g_running = False


def _parse_json_line(line):
    try:
        return json.loads(line)
    except (ValueError, TypeError):
        return None


def _extract_arm_target(arm):
    """从单帧单臂解析 (joint, gripper)，失败返回 (None, [])。"""
    if not isinstance(arm, dict) or "reality" not in arm:
        return None, []
    r = arm.get("reality")
    if not isinstance(r, dict) or not isinstance(r.get("pose"), list):
        return None, []
    joint = [float(v) for v in r["pose"]]
    if len(joint) < 6:
        return None, []

    gripper = []
    g = arm.get("gripper")
    if isinstance(g, dict) and "gripper_pos" in g:
        gripper.append(float(g["gripper_pos"]))
    return joint, gripper


def _frame_state(rec):
    """解析 rec.jsonl 一行的 state 对象（兼容无顶层 state 字段）。"""
    if isinstance(rec, dict):
        return rec.get("state", rec)
    return rec


def _frame_arms(state):
    if isinstance(state, dict):
        arms = state.get("arm", [])
        return arms if isinstance(arms, list) else []
    return []


def _frame_t(rec):
    return rec.get("t", 0.0) if isinstance(rec, dict) else 0.0


class ReplayInjector:
    """读取 rec.jsonl，把录制到的关节角 + 夹爪位置作为模拟推理信号注入。"""

    def __init__(self, teleop, path, arm_count):
        self._teleop = teleop
        self._path = path
        self._arm_count = arm_count
        self._total_frames = 0
        self.stop_event = threading.Event()

    def initialize(self):
        """统计帧数并把各臂移动到播放路径初始位置。"""
        try:
            with open(self._path, 'r', encoding='utf-8') as f:
                lines = [ln for ln in f if ln.strip()]
        except OSError:
            print(f"[回放] 无法打开文件: {self._path}")
            return False
        self._total_frames = len(lines)

        for line in lines:
            rec = _parse_json_line(line)
            if rec is None:
                continue
            arms = _frame_arms(_frame_state(rec))
            if not arms:
                continue

            n = min(len(arms), self._arm_count)
            ok = True
            for i in range(n):
                joint, _ = _extract_arm_target(arms[i])
                if joint is None:
                    ok = False
                    break
                if not self._teleop.move_j(i, joint):
                    print(f"[回放] 臂对{i} 移动到初始位置失败")
                    ok = False
                    break
            return ok

        print("[回放] 播放文件没有有效帧")
        return False

    def play_once(self):
        """播放一遍（阻塞）：逐帧注入，直到播完或收到结束请求。"""
        try:
            f = open(self._path, 'r', encoding='utf-8')
        except OSError:
            print(f"[回放] 无法打开文件: {self._path}")
            return

        with f:
            prev_t = -1.0
            processed = 0
            last_print = time.monotonic()
            for line in f:
                if not g_running or self.stop_event.is_set():
                    break
                if not line.strip():
                    continue
                processed += 1

                rec = _parse_json_line(line)
                if rec is None:
                    continue

                t = _frame_t(rec)
                if prev_t >= 0.0 and t > prev_t:
                    dt = min(t - prev_t, 1.0)
                    deadline = time.monotonic() + dt
                    while g_running and not self.stop_event.is_set() and \
                            time.monotonic() < deadline:
                        time.sleep(0.02)
                prev_t = t

                arms = _frame_arms(_frame_state(rec))
                n = min(len(arms), self._arm_count)
                for i in range(n):
                    joint, gripper = _extract_arm_target(arms[i])
                    if joint is not None:
                        self._teleop.push_inference_target(i, joint, gripper)

                now = time.monotonic()
                if now - last_print >= 1.0:
                    remain = 0.0
                    if self._total_frames > 0:
                        remain = 100.0 * (1.0 - processed / self._total_frames)
                    remain = max(0.0, remain)
                    print(f"[回放] 剩余 {int(remain)}%")
                    last_print = now

        print("[回放] 已结束播放" if self.stop_event.is_set() else "[回放] 播放结束")


class PlaybackManager:
    """p 启动一个回放线程，s 结束并回收；同一时刻最多一个。"""

    def __init__(self, injector):
        self._injector = injector
        self._thread = None
        self._running = False

    def start(self):
        if self._running:
            return False
        if self._thread is not None and self._thread.is_alive():
            self._thread.join()
        self._injector.stop_event.clear()
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        return True

    def _run(self):
        self._injector.play_once()
        self._running = False

    def stop(self):
        self._injector.stop_event.set()
        if self._thread is not None and self._thread.is_alive() and \
                self._thread is not threading.current_thread():
            self._thread.join(timeout=5.0)
        self._running = False


class _Keyboard:
    """键盘输入线程：原始模式读取单字符，分发到遥操 / 推理 / 回放控制。"""

    def __init__(self, teleop, playback):
        self._teleop = teleop
        self._playback = playback
        self._fd = sys.stdin.fileno()
        self._orig = None
        self._thread = None

    def start(self):
        self._enter_raw_mode()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self):
        self._leave_raw_mode()
        if self._thread is not None and self._thread.is_alive() and \
                self._thread is not threading.current_thread():
            self._thread.join(timeout=1.0)

    def _enter_raw_mode(self):
        try:
            self._orig = termios.tcgetattr(self._fd)
            raw = termios.tcgetattr(self._fd)
            raw[3] &= ~(termios.ICANON | termios.ECHO)
            raw[6][termios.VMIN] = 0
            raw[6][termios.VTIME] = 1
            termios.tcsetattr(self._fd, termios.TCSAFLUSH, raw)
        except (termios.error, OSError, ValueError):
            self._orig = None

    def _leave_raw_mode(self):
        if self._orig is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSAFLUSH, self._orig)
            except (termios.error, OSError, ValueError):
                pass
            self._orig = None

    def _read_char(self):
        try:
            r, _, _ = select.select([self._fd], [], [], 0.1)
            if not r:
                return ''
            data = os.read(self._fd, 1)
            return data.decode(errors='ignore') if data else ''
        except OSError:
            return ''

    def _wait_answer(self):
        deadline = time.monotonic() + 10.0
        while g_running and time.monotonic() < deadline:
            ch = self._read_char()
            if ch:
                return ch
        return 'n'

    def _run(self):
        global g_running
        while g_running:
            ch = self._read_char()
            if not ch:
                continue
            if ch == 'q':
                g_running = False
                break
            elif ch == '1':
                self._teleop.switch_to_teleop()
            elif ch == '2':
                if self._teleop.inference_signal_running():
                    print("[警告] 推理信号仍在运行，切换可能导致机械臂跑飞。")
                    print("确认开始？(y/n): ", end='', flush=True)
                    if self._wait_answer() in ('y', 'Y'):
                        self._teleop.switch_to_inference()
                    else:
                        print("[推理] 已取消切换")
                else:
                    self._teleop.switch_to_inference()
            elif ch == _K_PLAY:
                if self._playback is None:
                    print("[播放] 未启用回放（请用 --replay PATH）")
                elif self._teleop.state() == CArmTakeoverTeleop.State.INFERENCE:
                    print("[播放] 开始播放" if self._playback.start()
                          else "[播放] 已在播放中")
                else:
                    print("[播放] 请先按 2 进入推理模式")
            elif ch == _K_STOP:
                if self._playback is not None:
                    print("[播放] 结束播放")
                    self._playback.stop()
            elif ch == _K_ESTOP:
                print("[急停] 切回遥操")
                self._teleop.switch_to_teleop()


def run_takeover_demo(cfg, arm_count, replay_path):
    """运行一个接管遥操作 demo：初始化、进入遥操、键盘切换与回放控制。"""
    global g_running
    g_running = True
    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    teleop = CArmTakeoverTeleop(cfg)
    keyboard = None
    playback = None
    try:
        if not teleop.initialize():
            return 1

        injector = None
        if replay_path:
            injector = ReplayInjector(teleop, replay_path, arm_count)
            if not injector.initialize():
                print("[回放] 初始化失败（无法移动到初始位置），退出")
                return 1

        if injector is not None:
            playback = PlaybackManager(injector)

        if not teleop.switch_to_teleop():
            return 1

        keyboard = _Keyboard(teleop, playback)
        keyboard.start()

        print(f"1=遥操 2=推理 {_K_PLAY}=播放 {_K_STOP}=结束播放 "
              f"{_K_ESTOP}=急停 q=退出")
        if replay_path:
            print(f"回放文件: {replay_path}")

        while g_running and not teleop.has_error():
            time.sleep(0.1)
    finally:
        g_running = False
        if keyboard is not None:
            keyboard.stop()
        if playback is not None:
            playback.stop()
        teleop.shutdown()

    return 0
