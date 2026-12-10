#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
N 维向量轨迹规划 —— 纯 Python 参考实现

用途：为 Klipper N 维内核改造提供可运行的数学基线。
      1) 忠实复现当前 3 维公式（NDIM=3 时逐位一致），作为回归对照；
      2) 泛化到 N 维（默认 5 = XYZAB），验证五轴联动向量规划成立。

本文件是"参考实现"，不接入 Klipper 运行代码。C 层 trapq/coord 改造完成后，
用相同算例比对 C 输出与本实现，即可确认 C 改对了。

三个核心点（对应 RFC 第 0 节）：
  A1  move_d   = ||axes_d||              N 维范数
  A2  junction = -dot(axes_r, prev_r)    N 维点积
  A3  trapezoid 一条曲线插值所有分量      N 对 start/axes
"""

import math

DEFAULT_NDIM = 5  # XYZAB


# ---------------------------------------------------------------------------
# A1. 位移长度 move_d
# ---------------------------------------------------------------------------
def move_d_3d(axes_d):
    """当前 Klipper toolhead.py:25 的写法，逐字复现，用于回归对照。"""
    return math.sqrt(sum([d * d for d in axes_d[:3]]))


def move_d_nd(axes_d, ndim=DEFAULT_NDIM):
    """N 维范数。ndim=3 时与 move_d_3d 逐位一致。"""
    return math.sqrt(sum([d * d for d in axes_d[:ndim]]))


# ---------------------------------------------------------------------------
# A2. 拐角 junction 点积
# ---------------------------------------------------------------------------
def junction_cos_theta_3d(axes_r, prev_axes_r):
    """当前 Klipper toolhead.py:79-81 的写法，逐字复现。"""
    return -(axes_r[0] * prev_axes_r[0]
             + axes_r[1] * prev_axes_r[1]
             + axes_r[2] * prev_axes_r[2])


def junction_cos_theta_nd(axes_r, prev_axes_r, ndim=DEFAULT_NDIM):
    """N 维点积。从首项累加，保证 ndim=3 时与 3d 版浮点求值顺序一致。"""
    s = axes_r[0] * prev_axes_r[0]
    for i in range(1, ndim):
        s += axes_r[i] * prev_axes_r[i]
    return -s


# ---------------------------------------------------------------------------
# axes_r 归一化
# ---------------------------------------------------------------------------
def axes_r_nd(axes_d, ndim=DEFAULT_NDIM):
    """axes_r = axes_d / ||axes_d||，全部 N 个分量共享同一个 move_d。"""
    md = move_d_nd(axes_d, ndim)
    if md == 0.0:
        return [0.0] * ndim
    inv = 1.0 / md
    return [d * inv for d in axes_d[:ndim]]


# ---------------------------------------------------------------------------
# A3. 梯形曲线：一条曲线同时插值所有分量
# ---------------------------------------------------------------------------
class Segment:
    """梯形的一段（accel/cruise/decel）。忠实对应 trapq.c 的一个 struct move。"""

    __slots__ = ("print_time", "start_pos", "axes_r", "start_v",
                 "half_accel", "move_t", "ndim")

    def __init__(self, print_time, start_pos, axes_r, start_v,
                 half_accel, move_t, ndim=DEFAULT_NDIM):
        self.print_time = print_time
        self.start_pos = list(start_pos[:ndim])
        self.axes_r = list(axes_r[:ndim])
        self.start_v = start_v
        self.half_accel = half_accel
        self.move_t = move_t
        self.ndim = ndim

    def distance(self, t):
        # trapq.c:27  move_get_distance: (start_v + half_accel*t)*t
        return (self.start_v + self.half_accel * t) * t

    def coord(self, t):
        # trapq.c:32-38  move_get_coord，按 NDIM 循环
        d = self.distance(t)
        return [self.start_pos[i] + self.axes_r[i] * d for i in range(self.ndim)]


def trapezoid_append_nd(print_time, start_pos, axes_r, accel_t, cruise_t, decel_t,
                        start_v, cruise_v, accel, ndim=DEFAULT_NDIM):
    """忠实复现 trapq.c:121-165 的三段切分，泛化到 N 维。

    返回段列表；每段共享同一个 axes_r（方向向量），因此所有分量被同一条
    标量距离曲线驱动 —— 这就是 N 维 TCP 联动的插值本质。
    """
    segs = []
    sp = list(start_pos[:ndim])
    if accel_t:
        segs.append(Segment(print_time, sp, axes_r, start_v,
                            0.5 * accel, accel_t, ndim))
        sp = segs[-1].coord(accel_t)
        print_time += accel_t
    if cruise_t:
        segs.append(Segment(print_time, sp, axes_r, cruise_v,
                            0.0, cruise_t, ndim))
        sp = segs[-1].coord(cruise_t)
        print_time += cruise_t
    if decel_t:
        segs.append(Segment(print_time, sp, axes_r, cruise_v,
                            -0.5 * accel, decel_t, ndim))
    return segs


def sample_trapezoid(segs, print_times, ndim=DEFAULT_NDIM):
    """按绝对 print_time 采样 N 维位置（供与 C 的 trapq 比对）。

    print_times 落在某段 [seg.print_time, seg.print_time+seg.move_t] 内时，
    用段内时间 t = pt - seg.print_time 求 coord。段外时间返回 None。
    """
    out = []
    for pt in print_times:
        pos = None
        for seg in segs:
            t = pt - seg.print_time
            if 0.0 <= t <= seg.move_t:
                pos = seg.coord(t)
                break
        out.append(pos)
    return out


def trapezoid_total_distance(segs):
    """三段距离之和，应等于 move_d（联动自校验用）。"""
    return sum(seg.distance(seg.move_t) for seg in segs)


# ---------------------------------------------------------------------------
# N 维 junction 速度求解（toolhead.calc_junction 的向量泛化）
# ---------------------------------------------------------------------------
def calc_junction_v2(axes_r, prev_axes_r, move_d, prev_move_d,
                     accel, prev_accel, junction_deviation,
                     prev_junction_deviation, max_start_v2_cap, ndim=DEFAULT_NDIM):
    """把 toolhead.py:66-99 的拐角逻辑泛化到 N 维，返回本段 max_start_v2。

    只替换其中的点积与 move_d 来源，其余 centripetal / deviation 公式不变。
    """
    cos_theta = junction_cos_theta_nd(axes_r, prev_axes_r, ndim)
    sin_d2 = math.sqrt(max(0.5 * (1.0 - cos_theta), 0.0))
    cos_d2 = math.sqrt(max(0.5 * (1.0 + cos_theta), 0.0))
    max_start_v2 = max_start_v2_cap
    one_minus_sin = 1.0 - sin_d2
    if one_minus_sin > 0.0 and cos_d2 > 0.0:
        R_jd = sin_d2 / one_minus_sin
        move_jd_v2 = R_jd * junction_deviation * accel
        pmove_jd_v2 = R_jd * prev_junction_deviation * prev_accel
        quarter_tan_d2 = 0.25 * sin_d2 / cos_d2
        move_centripetal_v2 = 2.0 * move_d * accel * quarter_tan_d2
        pmove_centripetal_v2 = 2.0 * prev_move_d * prev_accel * quarter_tan_d2
        max_start_v2 = min(max_start_v2, move_jd_v2, pmove_jd_v2,
                           move_centripetal_v2, pmove_centripetal_v2)
    return max_start_v2
