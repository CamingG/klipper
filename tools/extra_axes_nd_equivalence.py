#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
验证：Klipper 现有 extra_axes 机制 + Python 层 N 维 move_d
      == 等价的 N 维联动规划，无需改 C 层 trapq/coord

背景：
  commanded_pos = [x, y, z, e, A, B, C, U, V, W]
  索引 0,1,2 = XYZ；索引 3 = E(挤出机,不进联动)；索引 4..9 = 6 个逻辑轴
  逻辑轴共 9 个 = XYZ + ABCUVW（E 单列）

现状（3 维 move_d）：
  move_d = sqrt(dx²+dy²+dz²)，axes_r = axes_d / move_d
  主轴 trapq 收 axes_r[0:3] + 原始 start_v/cruise_v/accel
  额外轴 process_move 收 axis_r=axes_r[i] + 按 axis_r 缩放的 v/accel
  两者共享 accel_t/cruise_t/decel_t → 时间同步
  问题：move_d 不含额外轴位移 → 合成速度超标（N 维范数意义下）

改动（N 维 move_d，仅 Python 层一行）：
  move_d = sqrt(sum(axes_d[i]² for i in 0,1,2,4..9))  # 排除 E
  axes_r 用这个 N 维范数归一化 → axes_r 成为 N 维单位向量
  其余数据通路完全不变

本脚本验证三件事：
  1) 位置轨迹：3 维和 N 维方案，段末位置都正确（都等于起点+axes_d）
  2) 速度标定：N 维方案合成速度 == cruise_v；3 维方案超标
  3) 向后兼容：纯 XYZ 移动时，两种方案逐位一致
"""

import math
import sys

# 联动轴在 commanded_pos 中的索引（排除挤出机 E=3）
MOVE_AXIS_IDX = [0, 1, 2, 4, 5, 6, 7, 8, 9]   # X Y Z A B C U V W
N_LOGICAL = len(MOVE_AXIS_IDX)                  # 9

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


def close(a, b, tol=1e-9):
    return abs(a - b) <= tol


def move_d_3d(axes_d):
    """现状：只用 XYZ。"""
    return math.sqrt(sum(axes_d[i] ** 2 for i in (0, 1, 2)))


def move_d_nd(axes_d):
    """改后：9 个逻辑轴范数，排除 E。"""
    return math.sqrt(sum(axes_d[i] ** 2 for i in MOVE_AXIS_IDX))


def trapezoid(move_d, cruise_v, accel):
    """从静止加速到 cruise_v 再减速到静止的对称梯形，返回三段时长。"""
    accel_t = cruise_v / accel
    accel_d = cruise_v ** 2 / (2.0 * accel)
    cruise_d = move_d - 2.0 * accel_d
    if cruise_d < 0.0:  # 退化为三角形
        cruise_d = 0.0
        accel_t = decel_t = math.sqrt(move_d / accel)
        accel_d = decel_d = move_d / 2.0
    else:
        decel_t = accel_t
        decel_d = accel_d
    return accel_t, cruise_t(cruise_d, cruise_v), decel_t


def cruise_t(cruise_d, cruise_v):
    return cruise_d / cruise_v if cruise_v else 0.0


def trapq_axis_end(start, axis_r, accel_t, cruise_t, decel_t,
                   start_v, cruise_v, accel):
    """模拟一条 trapq 段末位移：三段距离之和。

    对应 trapq.c:27 move_get_distance = (start_v + half_accel*t)*t，
    三段各自构造，与 process_move / 主轴 append 的传参方式一致。
    """
    d1 = (start_v + 0.5 * accel * accel_t) * accel_t        # accel 段
    d2 = (cruise_v + 0.0 * cruise_t) * cruise_t             # cruise 段
    d3 = (cruise_v - 0.5 * accel * decel_t) * decel_t       # decel 段
    return start + axis_r * (d1 + d2 + d3)


def simulate(axes_d, start_pos, use_nd, cruise_v, accel):
    """按 3 维或 N 维方案跑一个 move，返回每个逻辑轴的段末位置。"""
    md = move_d_nd(axes_d) if use_nd else move_d_3d(axes_d)
    if md == 0.0:
        md = max(abs(axes_d[i]) for i in MOVE_AXIS_IDX)
    inv = 1.0 / md
    axes_r = [d * inv for d in axes_d]
    a_t, c_t, d_t = trapezoid(md, cruise_v, accel)

    ends = {}
    for i in MOVE_AXIS_IDX:
        if axes_d[i] == 0.0:
            ends[i] = start_pos[i]
            continue
        if i < 3:
            # 主轴 XYZ：trapq_append 收 axes_r[i]，速度未缩放
            ends[i] = trapq_axis_end(start_pos[i], axes_r[i], a_t, c_t, d_t,
                                     0.0, cruise_v, accel)
        else:
            # 额外轴：process_move 收 axis_r=axes_r[i]，速度按 axis_r 缩放
            ar = axes_r[i]
            ends[i] = trapq_axis_end(start_pos[i], 1.0, a_t, c_t, d_t,
                                     0.0, cruise_v * ar, accel * ar)
    return ends, md, axes_r


print("=" * 60)
print("[1] 位置轨迹：G1 X10 A5（X + 10mm，A + 5 单位）")
axes_d = [0.0] * 10
axes_d[0] = 10.0    # X
axes_d[4] = 5.0     # A (第 1 个逻辑轴)
start = [0.0] * 10
cruise_v, accel = 50.0, 500.0

for use_nd, label in [(False, "3维 move_d"), (True, "N维 move_d")]:
    ends, md, ar = simulate(axes_d, start, use_nd, cruise_v, accel)
    print("  %s: move_d=%.4f  X_end=%.6f  A_end=%.6f"
          % (label, md, ends[0], ends[4]))
    check("%s 段末位置正确" % label,
          close(ends[0], 10.0) and close(ends[4], 5.0),
          "X=%.6f A=%.6f" % (ends[0], ends[4]))

print("\n[2] 速度标定：合成速度应 == cruise_v")
for use_nd, label in [(False, "3维 move_d"), (True, "N维 move_d")]:
    ends, md, ar = simulate(axes_d, start, use_nd, cruise_v, accel)
    # 合成速度 = cruise_v * ||axes_r||（N 维单位向量范数）
    ar_norm = math.sqrt(sum(ar[i] ** 2 for i in MOVE_AXIS_IDX))
    composite_v = cruise_v * ar_norm
    print("  %s: ||axes_r||=%.6f  合成速度=%.4f (目标 %.4f)"
          % (label, ar_norm, composite_v, cruise_v))
    if use_nd:
        check("N维方案合成速度准确", close(composite_v, cruise_v, 1e-9),
              "%.6f vs %.6f" % (composite_v, cruise_v))
    else:
        check("3维方案合成速度超标（暴露问题）", composite_v > cruise_v + 1e-6,
              "%.6f > %.6f" % (composite_v, cruise_v))

print("\n[3] 向后兼容：纯 XYZ 移动 G1 X10 Y20 Z5")
axes_d2 = [0.0] * 10
axes_d2[0], axes_d2[1], axes_d2[2] = 10.0, 20.0, 5.0
ends3, md3, ar3 = simulate(axes_d2, start, False, cruise_v, accel)
endsn, mdn, arn = simulate(axes_d2, start, True, cruise_v, accel)
check("纯XYZ move_d 逐位一致", md3 == mdn, "%r vs %r" % (md3, mdn))
check("纯XYZ axes_r 逐位一致",
      all(ar3[i] == arn[i] for i in MOVE_AXIS_IDX))
check("纯XYZ 段末位置逐位一致",
      all(ends3[i] == endsn[i] for i in MOVE_AXIS_IDX))

print("\n[4] 多轴联动：G1 X10 A5 B3 U7（四轴，演示任意组合）")
axes_d3 = [0.0] * 10
axes_d3[0], axes_d3[4], axes_d3[5], axes_d3[8] = 10.0, 5.0, 3.0, 7.0
ends4, md4, ar4 = simulate(axes_d3, start, True, cruise_v, accel)
for i, val in [(0, 10.0), (4, 5.0), (5, 3.0), (8, 7.0)]:
    check("轴 %d 段末 = %.1f" % (i, val), close(ends4[i], val),
          "got %.6f" % ends4[i])
ar_norm4 = math.sqrt(sum(ar4[i] ** 2 for i in MOVE_AXIS_IDX))
check("四轴联动合成速度准确", close(cruise_v * ar_norm4, cruise_v, 1e-9),
      "%.6f" % (cruise_v * ar_norm4))

print("\n" + "=" * 60)
print("PASS=%d  FAIL=%d" % (PASS, FAIL))
print("=" * 60)
sys.exit(1 if FAIL else 0)
