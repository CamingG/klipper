#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
N 维向量规划参考实现单测

运行：python3 tools/test_nd_vector_math.py

验证：
  1. 回归：NDIM=3 时 move_d / junction 与当前 Klipper 公式逐位一致
  2. A1：N 维范数正确（含勾股、五维）
  3. A2：N 维点积正确（正交/同向/反向）
  4. A3：梯形曲线——一条曲线驱动所有分量，各分量位移比恒定 = axes_r 比
  5. 联动：endpoint 闭合（终点 = 起点 + axes_d），总距离 = move_d
  6. junction：五轴拐角速度公式给出合理有界值
"""

import math
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import nd_vector_math as nd

PASS = 0
FAIL = 0


def check(name, cond, detail=""):
    global PASS, FAIL
    if cond:
        PASS += 1
        print("  PASS  %s" % name)
    else:
        FAIL += 1
        print("  FAIL  %s  %s" % (name, detail))


def close(a, b, tol=1e-12):
    return abs(a - b) <= tol


# ---------------------------------------------------------------------------
print("\n[1] 回归：NDIM=3 逐位一致")
cases = [
    [3.0, 4.0, 0.0],
    [1.5, -2.5, 3.5],
    [0.1, 0.2, 0.3],
    [1e-6, 2e-6, 3e-6],
    [100.0, -200.0, 300.0],
]
for c in cases:
    check("move_d_3d == move_d_nd(ndim=3) for %s" % c,
          nd.move_d_3d(c) == nd.move_d_nd(c, 3),
          "%r vs %r" % (nd.move_d_3d(c), nd.move_d_nd(c, 3)))

jcases = [
    ([1.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
    ([0.7071067811865476, 0.7071067811865476, 0.0], [0.0, 1.0, 0.0]),
    ([0.3, -0.4, 0.5], [0.1, 0.2, -0.3]),
]
for a, b in jcases:
    check("junction_3d == junction_nd(ndim=3)",
          nd.junction_cos_theta_3d(a, b) == nd.junction_cos_theta_nd(a, b, 3),
          "%r vs %r" % (nd.junction_cos_theta_3d(a, b),
                        nd.junction_cos_theta_nd(a, b, 3)))

# ---------------------------------------------------------------------------
print("\n[2] A1：N 维范数")
check("3-4-0 -> 5", close(nd.move_d_nd([3.0, 4.0, 0.0], 3), 5.0))
check("1-2-2 -> 3", close(nd.move_d_nd([1.0, 2.0, 2.0], 3), 3.0))
# 五维：1,2,2,3,6 -> sqrt(1+4+4+9+36)=sqrt(54)
check("5D 1-2-2-3-6 -> sqrt(54)",
      close(nd.move_d_nd([1.0, 2.0, 2.0, 3.0, 6.0], 5), math.sqrt(54.0)))
# 五轴联动：XYZ 各 10mm，A/B 各 5 度（等效行程按度直接进范数）
md5 = nd.move_d_nd([10.0, 10.0, 10.0, 5.0, 5.0], 5)
check("5-axis move_d = sqrt(100*3+25*2)", close(md5, math.sqrt(350.0)))

# ---------------------------------------------------------------------------
print("\n[3] A2：N 维点积")
check("5D orthogonal -> 0",
      close(nd.junction_cos_theta_nd([1.0, 0, 0, 0, 0], [0, 1.0, 0, 0, 0], 5), 0.0))
# 注意：axes_r 必须是单位向量（Klipper 保证），[0.2]*5 模长不是 1，点积不会是 ±1
r5 = [1.0 / math.sqrt(5.0)] * 5
check("5D same direction -> -1",
      close(nd.junction_cos_theta_nd(r5, r5, 5), -1.0))
check("5D opposite -> +1",
      close(nd.junction_cos_theta_nd(r5, [-x for x in r5], 5), 1.0))

# ---------------------------------------------------------------------------
print("\n[4] A3：梯形曲线一条曲线插值所有分量")
# 五轴联动：axes_d = [10,10,10,5,5]（XYZAB），move_d = sqrt(350)
axes_d = [10.0, 10.0, 10.0, 5.0, 5.0]
ndim = 5
md = nd.move_d_nd(axes_d, ndim)
r = nd.axes_r_nd(axes_d, ndim)
check("axes_r norm == 1", close(nd.move_d_nd(r, ndim), 1.0))

# 构造三段梯形：start_v=10, accel=100, cruise_v=30
start_v, cruise_v, accel = 10.0, 30.0, 100.0
accel_t = (cruise_v - start_v) / accel       # 0.2
decel_t = accel_t
accel_d = (start_v + cruise_v) / 2.0 * accel_t  # 4.0
# 关键前提：三段总距离必须 == move_d（Klipper set_junction 保证），否则终点不闭合
cruise_d = md - accel_d - accel_d
total_d = accel_d + cruise_d + accel_d
cruise_t = cruise_d / cruise_v
segs = nd.trapezoid_append_nd(
    0.0, [0.0] * ndim, r, accel_t, cruise_t, decel_t,
    start_v, cruise_v, accel, ndim)

check("三段生成", len(segs) == 3, "got %d" % len(segs))
check("总距离 == accel_d+cruise_d+decel_d",
      close(nd.trapezoid_total_distance(segs), total_d),
      "%r vs %r" % (nd.trapezoid_total_distance(segs), total_d))

# 关键联动性质：任意时刻，各分量位移比 = axes_r 比（即同一条距离曲线驱动）
for pt in [0.05, 0.1, 0.2, 0.5, 0.9, 1.0]:
    pos = nd.sample_trapezoid(segs, [pt])[0]
    if pos is None:
        continue
    d = nd.Segment(0, [0] * ndim, r, 0, 0, 1, ndim)  # dummy for distance calc
    # 用第 i 分量位移 / r[i] 应等于第 j 分量位移 / r[j]
    ratios = [pos[i] / r[i] for i in range(ndim) if r[i] != 0]
    check("t=%.2f 各分量位移/方向比相同 (联动)" % pt,
          max(ratios) - min(ratios) < 1e-9,
          "ratios=%r" % ratios)

# ---------------------------------------------------------------------------
print("\n[5] 联动 endpoint 闭合")
end_pos = segs[-1].coord(segs[-1].move_t)
check("终点 == 起点 + axes_d",
      all(close(end_pos[i], axes_d[i], 1e-9) for i in range(ndim)),
      "end=%r expect=%r" % (end_pos, axes_d))

# ---------------------------------------------------------------------------
print("\n[6] N 维 junction 速度有界")
v2 = nd.calc_junction_v2(
    r, r, md, md, accel, accel, 0.5, 0.5, 1e9, ndim)
check("同向拐角 -> 大 v2 (接近 cruise)", v2 > 1e6, "v2=%r" % v2)
v2_turn = nd.calc_junction_v2(
    r, [-x for x in r], md, md, accel, accel, 0.5, 0.5, 1e9, ndim)
# axes_r 归一化的浮点残差会让 cos_theta 略小于 1，v2 是很小的正数而非精确 0
check("反向拐角 -> v2 ~ 0 (<1e-4)", v2_turn < 1e-4, "v2=%r" % v2_turn)

# ---------------------------------------------------------------------------
print("\n[7] 挤出轴不参与规划维度")
# 规划轴前 5，挤出轴第 6 个。move_d 只看前 5 维。
axes_with_e = [10.0, 10.0, 10.0, 5.0, 5.0, 999.0]
check("挤出轴 E 不计入 move_d",
      close(nd.move_d_nd(axes_with_e, 5), md),
      "with E=%r without=%r" % (nd.move_d_nd(axes_with_e, 5), md))

# ---------------------------------------------------------------------------
print("\n%s" % ("=" * 50))
print("PASS=%d  FAIL=%d" % (PASS, FAIL))
print("=" * 50)
sys.exit(1 if FAIL else 0)
