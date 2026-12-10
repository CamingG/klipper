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
    """Max | |C-B| - rod_length | over the six legs (geometric closure)."""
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
    print("=== Known values from the 2024 C# 6RSSrobot/Program.cs ===")
    orig = rss_math.RSS6Solver(ik_mode='original')
    ok, ang = orig.motor_angles(0., 0., 0., 0., 0., 300.)
    check("original z=300 reachable", ok)
    check("original z=300 symmetric angles",
          max(abs(a - 181.328) for a in ang) < 0.01,
          str(tuple(round(a, 3) for a in ang)))
    ok2, ang2 = orig.motor_angles(0., 0., 0., 0., 0., 250.)
    check("original z=250 angles",
          ok2 and max(abs(a - 199.63) for a in ang2) < 0.05,
          str(tuple(round(a, 3) for a in ang2)))
    for z in (50., 100., 800.):
        okz, _ = orig.motor_angles(0., 0., 0., 0., 0., z)
        check("original z=%g unreachable" % z, not okz)

    print("\n=== IK -> FK round trip (both modes) ===")
    poses = [(0., 0., 0., 0., 0., 300.), (0., 0., 0., 0., 0., 250.),
             (0., 0., 0., 150., 0., 300.), (0., 0., 0., -80., 120., 320.),
             (5., -4., 8., 0., 0., 300.), (10., 5., 20., 150., 0., 300.)]
    for mode in ('original', 'geometric'):
        solver = rss_math.RSS6Solver(ik_mode=mode)
        worst = 0.
        for pose in poses:
            ok, angles = solver.motor_angles(*pose)
            if not ok:
                FAILURES.append("%s pose unreachable %s" % (mode, pose))
                continue
            fk = solver.cartesian_from_angles(
                angles, *pose[:3], initial=pose[3:])
            worst = max(worst, math.sqrt(sum(
                (fk[i] - pose[3 + i])**2 for i in range(3))))
        check("%s IK/FK round trip" % mode, worst < 1e-5,
              "max error %.3g mm" % worst)

    print("\n=== Geometric mode rod-length closure ===")
    geo = rss_math.RSS6Solver(ik_mode='geometric')
    worst = 0.
    for pose in poses:
        ok, angles = geo.motor_angles(*pose)
        if ok:
            worst = max(worst, rod_error(geo, angles, *pose))
    check("geometric |C-B| == rod_length", worst < 1e-6,
          "max error %.3g mm" % worst)

    print("\n=== Original mode is intentionally NOT geometrically closed ===")
    ok, angles = orig.motor_angles(0., 0., 0., 0., 0., 300.)
    err = rod_error(orig, angles, 0., 0., 0., 0., 0., 300.)
    check("original closure error > 1mm (expected)", err > 1.,
          "%.2f mm" % err)

    print("\n%d failure(s)" % len(FAILURES))
    if FAILURES:
        for f in FAILURES:
            print(" -", f)
        raise SystemExit(1)
    print("ALL TESTS PASSED")


if __name__ == '__main__':
    main()
