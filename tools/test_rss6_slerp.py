#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Verify the quaternion SLERP math that will be implemented in kin_rss6.c.

The C layer rotates platform vectors with Sr = Rz(yaw)*Ry(pitch)*Rx(roll)
(see rss6_rotate() / rss_math.rotation_matrix()).  This script proves that:

  1. rpy_to_quat() produces a quaternion whose rotation matrix is EXACTLY
     the same Rz(yaw)*Ry(pitch)*Rx(roll) used by rss_math.py.
  2. quat_to_rpy() is the exact inverse (round-trip).
  3. slerp() follows the geodesic (great-circle) path, keeps |q|=1, has
     constant rotation rate, and is NOT the same as euler linear interp.
  4. slerp() endpoints close exactly, and the shortest-path (q0.q1<0)
     branch is handled.
  5. Feeding SLERP-sampled poses through the real rss_math IK stays reachable
     with continuous motor angles.

Run:  python tools/test_rss6_slerp.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '..')
sys.path.insert(0, os.path.join(ROOT, 'klippy', 'kinematics'))

from rss_math import RSS6Solver, DEFAULT_GEOMETRY, _rot_x, _rot_y, _rot_z, _mat_mul, _mat_vec  # noqa: E402

DEG = math.pi / 180.
PASS = 0
FAIL = 0


def check(name, ok, detail=""):
    global PASS, FAIL
    if ok:
        PASS += 1
        print("  PASS  %s%s" % (name, ("  " + detail) if detail else ""))
    else:
        FAIL += 1
        print("  FAIL  %s%s" % (name, ("  " + detail) if detail else ""))


# ---- Quaternion (w, x, y, z), Hamilton, ZYX = Rz(yaw)Ry(pitch)Rx(roll) ----
def rpy_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2.), math.sin(roll / 2.)
    cp, sp = math.cos(pitch / 2.), math.sin(pitch / 2.)
    cy, sy = math.cos(yaw / 2.), math.sin(yaw / 2.)
    return (
        cr * cp * cy + sr * sp * sy,   # w
        sr * cp * cy - cr * sp * sy,   # x
        cr * sp * cy + sr * cp * sy,   # y
        cr * cp * sy - sr * sp * cy,   # z
    )


def quat_to_mat(q):
    w, x, y, z = q
    return (
        (1. - 2. * (y * y + z * z), 2. * (x * y - w * z), 2. * (x * z + w * y)),
        (2. * (x * y + w * z), 1. - 2. * (x * x + z * z), 2. * (y * z - w * x)),
        (2. * (x * z - w * y), 2. * (y * z + w * x), 1. - 2. * (x * x + y * y)),
    )


def quat_to_rpy(q):
    w, x, y, z = q
    # ZYX extraction (matches Rz(yaw)Ry(pitch)Rx(roll))
    roll = math.atan2(2. * (w * x + y * z), 1. - 2. * (x * x + y * y))
    sinp = 2. * (w * y - z * x)
    sinp = max(-1., min(1., sinp))
    pitch = math.asin(sinp)
    yaw = math.atan2(2. * (w * z + x * y), 1. - 2. * (y * y + z * z))
    return roll, pitch, yaw


def slerp(q0, q1, t):
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.:
        q1 = tuple(-v for v in q1)
        dot = -dot
    if dot > 0.9995:
        q = tuple((1. - t) * a + t * b for a, b in zip(q0, q1))
    else:
        theta = math.acos(dot)
        st = math.sin(theta)
        wa = math.sin((1. - t) * theta) / st
        wb = math.sin(t * theta) / st
        q = tuple(wa * a + wb * b for a, b in zip(q0, q1))
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q)


def rpy_matrix(roll, pitch, yaw):
    # _rot_x/_rot_y/_rot_z take DEGREES directly (they multiply by DEG inside).
    return _mat_mul(_mat_mul(_rot_z(yaw), _rot_y(pitch)), _rot_x(roll))


def mat_close(a, b, tol=1e-12):
    return all(abs(a[i][j] - b[i][j]) < tol for i in range(3) for j in range(3))


# ============================ tests ============================
print("=" * 68)
print("[1] rpy_to_quat rotation matrix == Rz(yaw)Ry(pitch)Rx(roll) (rss_math)")
cases = [
    (0., 0., 0.),
    (10., 20., 30.),
    (-35., 15., -60.),
    (90., 0., 0.),
    (0., 89., 0.),
    (0., 0., 175.),
    (12.3, -45.6, 78.9),
]
for r, p, y in cases:
    qm = quat_to_mat(rpy_to_quat(r * DEG, p * DEG, y * DEG))
    rm = rpy_matrix(r, p, y)
    check("matrix match r=%g p=%g y=%g" % (r, p, y), mat_close(qm, rm))

print("[2] quaternion rotates vectors identically to rss_math Sr")
solver = RSS6Solver(DEFAULT_GEOMETRY)
for r, p, y in cases:
    Sr = solver.rotation_matrix(r, p, y)
    v = (13.7, -8.2, 44.1)
    v_q = _mat_vec(quat_to_mat(rpy_to_quat(r * DEG, p * DEG, y * DEG)), v)
    v_m = _mat_vec(Sr, v)
    check("vector match r=%g p=%g y=%g" % (r, p, y),
          all(abs(v_q[i] - v_m[i]) < 1e-10 for i in range(3)))

print("[3] quat_to_rpy round-trip (rpy -> quat -> rpy)")
for r, p, y in cases:
    if abs(p) >= 90.:
        continue  # gimbal lock: pitch=+89 close but keep < 90
    q = rpy_to_quat(r * DEG, p * DEG, y * DEG)
    rr, pp, yy = quat_to_rpy(q)
    ok = (abs(math.degrees(rr) - r) < 1e-9
          and abs(math.degrees(pp) - p) < 1e-9
          and abs(math.degrees(yy) - y) < 1e-9)
    check("round-trip r=%g p=%g y=%g" % (r, p, y), ok)

print("[4] SLERP unit norm + endpoint closure + shortest path")
q0 = rpy_to_quat(0., 0., 0.)
q1 = rpy_to_quat(30. * DEG, 40. * DEG, -20. * DEG)
check("slerp(0)=q0", all(abs(a - b) < 1e-12 for a, b in zip(slerp(q0, q1, 0.), q0)))
check("slerp(1)=q1", all(abs(a - b) < 1e-12 for a, b in zip(slerp(q0, q1, 1.), q1)))
norms = [math.sqrt(sum(v * v for v in slerp(q0, q1, i / 20.))) for i in range(21)]
check("all |q|=1", max(abs(n - 1.) for n in norms) < 1e-12,
      "max dev=%.2e" % max(abs(n - 1.) for n in norms))
# shortest path: negated q1 must give same trajectory
q1n = tuple(-v for v in q1)
same = all(abs(slerp(q0, q1, i / 10.)[j] - slerp(q0, q1n, i / 10.)[j]) < 1e-12
           for i in range(11) for j in range(4))
check("shortest-path sign flip invariant", same)

print("[5] SLERP constant rotation rate vs euler linear (they DIFFER)")
# geodesic angle between q0,q1
dot = sum(a * b for a, b in zip(q0, q1))
total_angle = 2. * math.acos(min(1., abs(dot)))
prev = None
rates = []
for i in range(21):
    t = i / 20.
    q = slerp(q0, q1, t)
    ang = 2. * math.acos(min(1., abs(sum(a * b for a, b in zip(q0, q)))))
    rates.append(ang)
step_err = max(abs((rates[i] - rates[i - 1]) - total_angle / 20.)
               for i in range(1, len(rates)))
check("slerp geodesic angle uniform", step_err < 1e-9,
      "max step err=%.2e rad" % step_err)
# euler linear midpoint differs from slerp midpoint (use a LARGE rotation,
# small rotations are nearly identical on the sphere)
q0b = rpy_to_quat(0., 0., 0.)
q1b = rpy_to_quat(150. * DEG, -120. * DEG, 100. * DEG)
mid_q = slerp(q0b, q1b, 0.5)
mid_e = tuple((a + b) / 2. for a, b in zip(q0b, q1b))
mid_q_n = tuple(v / math.sqrt(sum(w * w for w in mid_q)) for v in mid_q)
mid_e_n = tuple(v / math.sqrt(sum(w * w for w in mid_e)) for v in mid_e)
diff = math.sqrt(sum((a - b) ** 2 for a, b in zip(mid_q_n, mid_e_n)))
check("slerp midpoint != normalized lerp midpoint", diff > 1e-3,
      "diff=%.4f" % diff)

print("[6] SLERP-sampled poses stay IK-reachable with continuous motors")
r0, p0, y0 = 0., 0., 0.
r1, p1, y1 = 20., 15., -10.
qa = rpy_to_quat(r0 * DEG, p0 * DEG, y0 * DEG)
qb = rpy_to_quat(r1 * DEG, p1 * DEG, y1 * DEG)
prev_angles = None
max_step = 0.
all_ok = True
px, py, pz = 0., 0., 300.
for i in range(41):
    t = i / 40.
    q = slerp(qa, qb, t)
    rr, pp, yy = quat_to_rpy(q)
    ok, ang = solver.motor_angles(math.degrees(rr), math.degrees(pp),
                                  math.degrees(yy), px, py, pz, degrees=True)
    all_ok = all_ok and ok
    if prev_angles is not None:
        max_step = max(max_step, max(abs(a - b) for a, b in zip(ang, prev_angles)))
    prev_angles = ang
check("all sampled poses reachable", all_ok)
check("motor angles continuous", max_step < 2.0,
      "max step=%.3f deg" % max_step)
# endpoints match pure rpy endpoints
ok_end, ang_end = solver.motor_angles(r1, p1, y1, px, py, pz, degrees=True)
last = solver.motor_angles(math.degrees(quat_to_rpy(qb)[0]),
                           math.degrees(quat_to_rpy(qb)[1]),
                           math.degrees(quat_to_rpy(qb)[2]),
                           px, py, pz, degrees=True)[1]
check("slerp endpoint motor angles == direct rpy",
      max(abs(a - b) for a, b in zip(ang_end, last)) < 1e-9)

# ====================================================================
# [7] trapq segment sampling state machine (mirrors rss6_pose_segment in C).
#     move_get_distance(m,t) = (start_v + half_accel*t)*t; here we use a
#     constant-velocity segment (half_accel=0) which is enough to test logic.
class SegMove:
    def __init__(self, print_time, move_t, start, end):
        self.print_time = print_time
        self.move_t = move_t
        self.start_pos = type('C', (), {'x': start})()
        self.total = end - start
        self.axes_r = type('C', (), {'x': 1.0})()
        self.start_v = self.total / move_t if move_t else 0.
        self.half_accel = 0.


def move_get_distance(m, t):
    return (m.start_v + m.half_accel * t) * t


def pose_segment(moves, history, t):
    # returns (state, start, end, u); state 2=covering, 1=hold, 0=none
    covering = last_done = None
    last_end = 0.
    for m in moves:
        mt = t - m.print_time
        total = move_get_distance(m, m.move_t)
        mend = m.start_pos.x + m.axes_r.x * total
        if 0. <= mt < m.move_t:
            covering = m
        elif mt >= m.move_t:
            last_done, last_end = m, mend
    if covering is None:
        for m in history:
            mt = t - m.print_time
            total = move_get_distance(m, m.move_t)
            mend = m.start_pos.x + m.axes_r.x * total
            if 0. <= mt < m.move_t:
                covering = m
            elif mt >= m.move_t:
                last_done, last_end = m, mend
    if covering is not None:
        mt = t - covering.print_time
        total = move_get_distance(covering, covering.move_t)
        u = move_get_distance(covering, mt) / total if total > 0. else 1.
        return 2, covering.start_pos.x, covering.start_pos.x + covering.axes_r.x * total, min(1., max(0., u))
    if last_done is not None:
        return 1, last_end, last_end, 1.
    return 0, 0., 0., 0.


print("[7] trapq segment state machine: covering / modal-hold / history")
# A roll move 0->10deg over t=[1.0, 2.0], then idle.
roll_move = SegMove(1.0, 1.0, 0., 10. * DEG)
st, s, e, u = pose_segment([roll_move], [], 1.5)
check("mid-segment state=2, u=0.5", st == 2 and abs(u - 0.5) < 1e-12,
      "u=%.4f" % u)
check("segment start/end correct", abs(s) < 1e-12 and abs(e - 10. * DEG) < 1e-12)
st, s, e, u = pose_segment([], [roll_move], 3.0)
check("after finish -> state=1 modal hold", st == 1 and abs(s - 10. * DEG) < 1e-12,
      "hold=%.3f deg" % math.degrees(s))
st, s, e, u = pose_segment([], [], 0.5)
check("before any move -> state=0 (fallback)", st == 0)

print("[8] pure XYZ move keeps attitude: idle axes hold, not global fallback")
# Scenario: G1 ABC turns roll 0->20deg (t 1..2), then G1 X10 with NO attitude
# change (t 2..3).  At t=2.5 roll trapq has only the completed move in history.
Q = rpy_to_quat(0., 0., 0.)  # global fallback pose (stale)
st, rs_, re_, ru = pose_segment([], [SegMove(1.0, 1.0, 0., 20. * DEG)], 2.5)
# pitch/yaw never moved -> state 0 -> fallback; roll holds 20deg.
r0 = rs_ if st else 0.
q_held = rpy_to_quat(r0, 0., 0.)
held_r = math.degrees(quat_to_rpy(q_held)[0])
check("attitude held at 20 deg during pure XYZ", abs(held_r - 20.) < 1e-9,
      "roll=%.3f deg" % held_r)

print("=" * 68)
print("PASS=%d  FAIL=%d" % (PASS, FAIL))
sys.exit(0 if FAIL == 0 else 1)
