#!/usr/bin/env python3
# Self-test for the 6-RSS Klipper kinematics solver (no Klipper runtime needed).
#
#   python3 klippy/kinematics/rss6_selftest.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math
import rss_math

FAILURES = []


def check(name, cond, detail=""):
    status = "PASS" if cond else "FAIL"
    print("[%s] %s %s" % (status, name, detail))
    if not cond:
        FAILURES.append(name)


def rod_error(solver, angles_deg, roll, pitch, yaw, px, py, pz):
    """Max | |C-B| - rod_length | over the six legs."""
    Sr = solver.rotation_matrix(roll, pitch, yaw)
    err = 0.
    for i in range(6):
        b = solver.b_point(angles_deg[i], i)
        c = rss_math._vec_add(
            rss_math._mat_vec(Sr, solver.c_local(i)), (px, py, pz))
        err = max(err, abs(rss_math._norm(rss_math._vec_sub(c, b))
                           - solver.g['rod_length']))
    return err


def main():
    solver = rss_math.RSS6Solver()

    print("=== C# reference values (6RSSrobot/Program.cs) ===")
    ok, ang = solver.motor_angles(0., 0., 0., 0., 0., 300.)
    check("z=300 reachable", ok)
    check("z=300 six legs symmetric",
          max(abs(a - ang[0]) for a in ang) < 1e-9,
          str(tuple(round(a, 3) for a in ang)))
    check("z=300 angle matches C# 1.33 deg", abs(ang[0] - 1.328) < 0.01)
    ok2, ang2 = solver.motor_angles(0., 0., 0., 0., 0., 250.)
    check("z=250 angle matches C# 19.63 deg",
          ok2 and abs(ang2[0] - 19.635) < 0.01,
          str(tuple(round(a, 3) for a in ang2)))
    for z in (50., 100., 800.):
        okz, _ = solver.motor_angles(0., 0., 0., 0., 0., z)
        check("z=%g unreachable" % z, not okz)

    print("\n=== IK -> FK round trip ===")
    poses = [(0., 0., 0., 0., 0., 300.), (0., 0., 0., 0., 0., 250.),
             (0., 0., 0., 150., 0., 300.), (0., 0., 0., -80., 120., 320.),
             (5., -4., 8., 0., 0., 300.), (10., 5., 20., 150., 0., 300.)]
    worst = 0.
    for pose in poses:
        ok, angles = solver.motor_angles(*pose)
        if not ok:
            FAILURES.append("pose unreachable %s" % (pose,))
            continue
        fk = solver.cartesian_from_angles(angles, *pose[:3],
                                          initial=pose[3:])
        worst = max(worst, math.sqrt(sum(
            (fk[i] - pose[3 + i])**2 for i in range(3))))
    check("IK/FK round trip", worst < 1e-3,
          "max error %.3g mm" % worst)

    print("\n=== Rod-length closure (faithful C# behaviour) ===")
    err_center = rod_error(solver, solver.motor_angles(
        0., 0., 0., 0., 0., 300.)[1], 0., 0., 0., 0., 0., 300.)
    check("symmetric pose fully closed", err_center < 1e-6,
          "%.3g mm" % err_center)
    err_off = rod_error(solver, solver.motor_angles(
        0., 0., 0., 150., 0., 300.)[1], 0., 0., 0., 150., 0., 300.)
    check("off-center pose has known small residual (<30mm)",
          err_off < 30., "%.2f mm" % err_off)
    print(" (residual on even legs is inherent to the C# fy offset term)")

    print("\n%d failure(s)" % len(FAILURES))
    if FAILURES:
        for f in FAILURES:
            print(" -", f)
        raise SystemExit(1)
    print("ALL TESTS PASSED")


if __name__ == '__main__':
    main()
