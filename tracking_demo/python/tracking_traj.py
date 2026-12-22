#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""五次多项式（Quintic）轨迹工具，供 tracking_demo 各示例复用。

采用「端点位置连续、端点速度与加速度均为零」的五次多项式：
    s(u)   = 10*u^3 - 15*u^4 + 6*u^5        (u = t/T, u∈[0,1])
    s'(u)  = (30*u^2 - 60*u^3 + 30*u^4) / T
    s''(u) = (60*u - 180*u^2 + 120*u^3) / T^2

该曲线保证起止时刻速度/加速度平滑为零，适合用来模拟需要高频下发的跟踪轨迹。
与 C++ 版 quintic_traj.h 对齐。
"""

import math


def _clamp(u: float) -> float:
    return max(0.0, min(1.0, u))


def blend_pos(u: float) -> float:
    """单自由度五次多项式位置系数 s(u)。"""
    u = _clamp(u)
    return 10.0 * u ** 3 - 15.0 * u ** 4 + 6.0 * u ** 5


def blend_vel(u: float, duration: float) -> float:
    """单自由度五次多项式速度系数 s'(u)（含 1/T 归一化）。"""
    u = _clamp(u)
    return (30.0 * u ** 2 - 60.0 * u ** 3 + 30.0 * u ** 4) / duration


def blend_acc(u: float, duration: float) -> float:
    """单自由度五次多项式加速度系数 s''(u)（含 1/T^2 归一化）。"""
    u = _clamp(u)
    return (60.0 * u - 180.0 * u ** 2 + 120.0 * u ** 3) / (duration * duration)


def interpolate(start: list, goal: list, elapsed: float, duration: float) -> dict:
    """逐维度做 start -> goal 的五次插值，返回 {pos, vel, acc}。"""
    u = _clamp(elapsed / duration)
    n = len(start)
    return {
        "pos": [start[i] + (goal[i] - start[i]) * blend_pos(u) for i in range(n)],
        "vel": [(goal[i] - start[i]) * blend_vel(u, duration) for i in range(n)],
        "acc": [(goal[i] - start[i]) * blend_acc(u, duration) for i in range(n)],
    }


def trajectory(start: list, goal: list, duration: float, period: float) -> list:
    """以 period 秒为采样周期，生成 start -> goal 的完整五次轨迹（含起点与终点）。"""
    sample_count = int(math.ceil(duration / period))
    points = []
    for i in range(sample_count + 1):
        elapsed = min(i * period, duration)
        points.append(interpolate(start, goal, elapsed, duration))
    return points


def build_path(start: list, goal: list, duration: float, period: float, rounds: int) -> list:
    """生成 rounds 个来回（start -> goal -> start）的完整跟踪路径。"""
    path = []
    for _ in range(rounds):
        path += trajectory(start, goal, duration, period)
        path += trajectory(goal, start, duration, period)
    return path


def gripper_target(index: int, seg_len: int, close: float, open_: float) -> float:
    """计算夹爪目标位置：每个来回在 close（限位，闭合）与 open（0，张开）之间线性往返。

    :param index: 路径点下标（对应 build_path 返回的扁平路径）
    :param seg_len: 单段（start -> goal）的点数
    """
    seg = index // seg_len
    within = index % seg_len
    ratio = 0.0 if seg_len <= 1 else within / (seg_len - 1)
    if seg % 2 == 0:
        return close + (open_ - close) * ratio   # 去程：limit -> 0
    return open_ + (close - open_) * ratio       # 回程：0 -> limit

