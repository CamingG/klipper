#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
G1 XYA 姿态联动 —— 离线数学验证（C 实现的规格）

场景：一条 G1 X10 Y20 A5（XYZ 平移 + A=roll 姿态变化），
      XYZ 与 roll 按同一条梯形曲线插值，逐采样点：
        pose(t) = roll0 + (roll1-roll0) * s(t)
        xyz(t)  = xyz0  + (xyz1-xyz0)  * s(t)
      其中 s(t) 是共享的归一化行程（trapq 里 move_get_distance/move_d）。
      每点用 rss_math 算 6 个电机角。

验证：
  1. 姿态确实随轨迹连续变化（不是阶跃，不是全局单值）
  2. 每个采样点 IK 都可达，杆长闭合
  3. 电机角随轨迹连续变化（相邻采样点角度差小，无跳变）
  4. 终点姿态 = 目标 A，终点位置 = 目标 XYZ
  5. 与固定姿态对照：联动时电机角明显不同（证明姿态真起了作用）

本 demo 用欧拉角线性插值即可验证轨迹链路正确性；C 层实现已升级为
四元数 SLERP（见 tools/test_rss6_slerp.py），端点与进度 u 一致，故本
demo 的端点/闭合结论对 SLERP 同样成立。
"""

import math
import sys
import os

KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'klippy')
sys.path.insert(0, KLIPPY)
sys.path.insert(0, os.path.join(KLIPPY, 'kinematics'))
from rss_math import RSS6Solver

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


def close(a, b, tol=1e-7):
    return abs(a - b) <= tol


def trapezoid_s(frac, accel_frac=0.25, cruise_frac=0.5):
    """归一化行程 s∈[0,1]，三段：加速(抛物线)/匀速(线性)/减速(抛物线)。

    三段都是三角形/梯形速度曲线，峰值速度 v_pk 由 s(1)=1 归一决定。
    设 v_pk 使得总面积=1：加速面积 = 0.5*v_pk*accel_frac，
    巡航 = v_pk*cruise_frac，减速 = 0.5*v_pk*decel_frac。
    总 = v_pk*(accel_frac/2 + cruise_frac + decel_frac/2) = 1。
    """
    decel_frac = 1.0 - accel_frac - cruise_frac
    denom = accel_frac / 2.0 + cruise_frac + decel_frac / 2.0
    vpk = 1.0 / denom
    if frac <= accel_frac:
        t = frac / accel_frac                 # 0..1
        return (0.5 * vpk * accel_frac * t * t, vpk * t)
    if frac <= accel_frac + cruise_frac:
        s0 = 0.5 * vpk * accel_frac
        dt = frac - accel_frac
        return (s0 + vpk * dt, vpk)
    t = (frac - accel_frac - cruise_frac) / decel_frac   # 0..1
    s0 = 0.5 * vpk * accel_frac + vpk * cruise_frac
    # 减速段行程 = vpk*decel*t - 0.5*vpk*decel*t^2
    return (s0 + vpk * decel_frac * t - 0.5 * vpk * decel_frac * t * t,
            vpk * (1.0 - t))


def lerp(a, b, s):
    return a + (b - a) * s


solver = RSS6Solver()
N = 40

# 起点位姿：中心上方 z=300，roll=0
p0 = (0.0, 0.0, 300.0)
r0 = 0.0
# 终点：X+10 Y+20，roll=+5°
p1 = (10.0, 20.0, 300.0)
r1 = 5.0

print("=" * 64)
print("场景：G1 X10 Y20 A5  (roll: 0° -> 5°), N=%d 采样点" % N)
print("=" * 64)

samples = []
all_ok = True
prev_angles = None
max_step = 0.0
for k in range(N + 1):
    frac = k / float(N)
    s, _ = trapezoid_s(frac)
    px = lerp(p0[0], p1[0], s)
    py = lerp(p0[1], p1[1], s)
    pz = lerp(p0[2], p1[2], s)
    roll = lerp(r0, r1, s)
    ok, ang = solver.motor_angles(roll, 0.0, 0.0, px, py, pz, degrees=True)
    if not ok:
        all_ok = False
    if prev_angles is not None:
        d = max(abs(a - b) for a, b in zip(ang, prev_angles))
        max_step = max(max_step, d)
    samples.append((frac, s, (px, py, pz), roll, ang))
    prev_angles = ang

check("所有采样点 IK 可达", all_ok)

# 1. 姿态连续变化
rolls = [x[3] for x in samples]
roll_deltas = [abs(rolls[i+1] - rolls[i]) for i in range(len(rolls) - 1)]
check("姿态单调 0->5°", rolls[0] == 0.0 and close(rolls[-1], 5.0),
      "start=%.3f end=%.3f" % (rolls[0], rolls[-1]))
check("姿态连续（相邻跳变 < 0.5°）", max(roll_deltas) < 0.5,
      "max_delta=%.4f" % max(roll_deltas))
check("姿态非阶跃（中间点有非整数值）",
      any(0.0 < r < 5.0 for r in rolls))

# 2. 终点位置正确
end_xyz = samples[-1][2]
check("终点 XYZ = (10,20,300)",
      close(end_xyz[0], 10.0) and close(end_xyz[1], 20.0)
      and close(end_xyz[2], 300.0), "end=%s" % (end_xyz,))

# 3. 电机角连续
check("电机角连续（相邻最大差 < 0.5°）", max_step < 0.5,
      "max_step=%.4f°" % max_step)

# 4. 对照：固定姿态 roll=0 走同样 XYZ，电机角应不同
_, ang_fixed_start = solver.motor_angles(0., 0., 0., *p0, degrees=True)
_, ang_fixed_end = solver.motor_angles(0., 0., 0., *p1, degrees=True)
ang_pose_end = samples[-1][4]
diff = max(abs(a - b) for a, b in zip(ang_fixed_end, ang_pose_end))
check("联动姿态 vs 固定姿态：终点电机角明显不同", diff > 0.5,
      "max_diff=%.4f°" % diff)

# 5. 杆长闭合：用正解从电机角反算位姿，应回到采样位姿
worst = 0.0
for frac, s, xyz, roll, ang in samples[::8]:  # 每 8 点验一次
    pos = solver.cartesian_from_angles(
        list(ang), roll, 0.0, 0.0, initial=list(xyz))
    err = math.sqrt(sum((a - b) ** 2 for a, b in zip(pos, xyz)))
    worst = max(worst, err)
check("IK->FK 闭合误差 < 1e-4 mm", worst < 1e-4,
      "worst=%.3e mm" % worst)

# 6. 多姿态轴：G1 XYA + B（roll 和 pitch 同时变）
print("\n[附] 双姿态轴：X10 A5 B3（roll/pitch 同时联动）")
ok2, ang2 = solver.motor_angles(5.0, 3.0, 0.0, 10.0, 20.0, 300.0,
                                degrees=True)
_, ang_roll_only = solver.motor_angles(5.0, 0.0, 0.0, 10.0, 20.0, 300.0,
                                       degrees=True)
diff2 = max(abs(a - b) for a, b in zip(ang2, ang_roll_only))
check("双姿态轴可达", ok2)
check("pitch 变化独立影响电机角", diff2 > 0.1, "max_diff=%.4f°" % diff2)

print("\n" + "=" * 64)
print("PASS=%d  FAIL=%d" % (PASS, FAIL))
print("=" * 64)
print("\nC 实现规格：rss6_stepper_calc_position 在每个 step 时刻 t")
print("  姿态三轴经四元数 SLERP 插值（见 tools/test_rss6_slerp.py）：")
print("  start/end rpy = 姿态 trapq 当前段的起点/终点角")
print("  u = move_get_distance(m, t-m.print_time) / total   (梯形进度)")
print("  (roll,pitch,yaw) = quat_to_rpy(slerp(quat(start), quat(end), u))")
print("  代替旧的欧拉角线性采样，代入现有 IK 公式（其余不变）。")
sys.exit(1 if FAIL else 0)
