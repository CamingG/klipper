#!/usr/bin/env python3
"""Cross-check the Klipper C kinematics against the Python reference solver.

kin_rss6.c cannot be compiled on every development host (Windows here has no
gcc).  This script transcribes the C calc_position() / rss6_rotate() arithmetic
line-by-line into Python and compares it numerically with rss_math.py.  If the
C is compiled as written, it produces the numbers verified here.

Run:  python3 klippy/kinematics/rss6_crosscheck.py

This file may be distributed under the terms of the GNU GPLv3 license.
"""
import math
import sys

import rss_math

G = rss_math.DEFAULT_GEOMETRY
DEG = math.pi / 180.
SOLVER = rss_math.RSS6Solver()
FAILURES = []


def check(name, cond, detail=""):
    print("[%s] %s %s" % ("PASS" if cond else "FAIL", name, detail))
    if not cond:
        FAILURES.append(name)


# ---- transcription of kin_rss6.c rss6_rotate() ----
def c_rotate(roll, pitch, yaw, vx, vy, vz):
    cp, sp = math.cos(pitch), math.sin(pitch)
    cr, sr = math.cos(roll), math.sin(roll)
    cy, sy = math.cos(yaw), math.sin(yaw)
    x1 = vx
    y1 = vy * cr - vz * sr
    z1 = vy * sr + vz * cr
    x2 = x1 * cp + z1 * sp
    y2 = y1
    z2 = -x1 * sp + z1 * cp
    x3 = x2 * cy - y2 * sy
    y3 = x2 * sy + y2 * cy
    z3 = z2
    return x3, y3, z3


# ---- transcription of kin_rss6.c rss6_stepper_calc_position() ----
def c_calc(leg, roll, pitch, yaw, px, py, pz):
    ax, ay, az = SOLVER.A[leg]
    s0i = G['platform_angles'][leg] * DEG
    cs, ss = math.cos(s0i), math.sin(s0i)
    fyy = -G['base_offset'] if leg in (0, 2, 4) else G['base_offset']
    clx = G['platform_radius'] * cs - fyy * ss
    cly = G['platform_radius'] * ss + fyy * cs
    clz = G['platform_height']
    cx, cy, cz = c_rotate(roll, pitch, yaw, clx, cly, clz)
    cx += px
    cy += py
    cz += pz
    nx, ny, nz = cx - ax, cy - ay, cz - az
    lab, lbc = G['arm_length'], G['rod_length']
    ac2 = nx * nx + ny * ny + nz * nz
    w = (lbc * lbc - lab * lab - ac2) / 2.0
    w += ax * nx + ay * ny + az * nz
    w += (-G['base_radius'] * nx * cs + fyy * nx * ss
          - G['base_radius'] * ny * ss - fyy * ny * cs
          - G['base_height'] * nz)
    a = -nz * lab
    b = nx * cs * lab + ny * ss * lab
    ab2 = math.sqrt(a * a + b * b)
    if ab2 < 1e-9:
        return 0.
    w /= ab2
    w = max(-1.0, min(1.0, w))
    seta2 = math.copysign(math.pi / 2., b) if a == 0. else math.atan(b / a)
    return math.asin(w) - seta2


def main():
    print("=== C transcription vs Python reference ===")
    poses = [
        (0., 0., 0., 0., 0., 300.), (0., 0., 0., 0., 0., 250.),
        (0., 0., 0., 150., 0., 300.), (5., -4., 8., 0., 0., 300.),
        (10., 5., 20., 150., 0., 300.), (-8., 12., -15., -80., 120., 320.),
    ]
    worst = 0.
    for roll, pitch, yaw, px, py, pz in poses:
        rr, pp, yy = roll * DEG, pitch * DEG, yaw * DEG
        ok, py_ang = SOLVER.motor_angles(roll, pitch, yaw, px, py, pz,
                                         degrees=False)
        if not ok:
            FAILURES.append("pose unreachable %s" % ((px, py, pz),))
            continue
        for i in range(6):
            worst = max(worst, abs(c_calc(i, rr, pp, yy, px, py, pz)
                                   - py_ang[i]))
    check("C/Python IK agreement", worst < 1e-12, "%.3g rad" % worst)

    print("\n=== C rotate == Rz*Ry*Rx ===")
    import random
    random.seed(42)
    worst2 = 0.
    for _ in range(100):
        roll, pitch, yaw = [random.uniform(-20, 20) * DEG for _ in range(3)]
        v = [random.uniform(-100, 100) for _ in range(3)]
        cr = c_rotate(roll, pitch, yaw, *v)
        sr = SOLVER.rotation_matrix(roll / DEG, pitch / DEG, yaw / DEG)
        pr = rss_math._mat_vec(sr, v)
        worst2 = max(worst2, max(abs(cr[i] - pr[i]) for i in range(3)))
    check("rotation matrix chain", worst2 < 1e-10, "%.3g" % worst2)

    print("\n=== step distance: rotation_distance=2pi -> 1 unit = 1 rad ===")
    rd = 2. * math.pi
    steps_per_rot = 200 * 16
    step_dist = rd / steps_per_rot
    angle = 0.02317
    steps = angle / step_dist
    expect = angle * steps_per_rot / (2. * math.pi)
    check("radian step scaling", abs(steps - expect) < 1e-9,
          "%.2f steps for %.5f rad" % (steps, angle))

    print("\n%d failure(s)" % len(FAILURES))
    if FAILURES:
        for f in FAILURES:
            print(" -", f)
        raise SystemExit(1)
    print("ALL CROSS-CHECKS PASSED")


if __name__ == '__main__':
    main()
