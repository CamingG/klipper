// 6-RSS parallel robot stepper kinematics
//
// Ported from CamingG/6-RSS-Robot (RSS/RSSCaculate.cs, 2024) into Klipper's
// itersolve framework.  Each of the six legs has one revolute shoulder joint
// driven by a stepper.  The stepper position is the shoulder angle (radians).
//
// Coordinate convention:
//   move coord x/y/z  -> platform translation (px, py, pz) in mm
//   pose roll/pitch/yaw -> platform rotation (set globally via rss6_stepper_set_pose)
//   Sr = Rz(yaw) * Ry(pitch) * Rx(roll)  (angles in radians here)
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <math.h> // sin, cos, sqrt, asin, atan2
#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memset
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "trapq.h" // move_get_coord

struct rss6_stepper {
    struct stepper_kinematics sk;
    int leg;                 // leg index 0..5
    double roll, pitch, yaw; // platform pose in radians (fallback / RSS6_POSE)
    // Optional pose trapqs (roll/pitch/yaw).  When set, the pose used at each
    // step is sampled from these queues at the absolute print time, enabling
    // G1 X/Y/Z + A/B/C trajectory-linked attitude.  NULL => use global pose.
    struct trapq *pose_tq[3];
    // Precomputed static shoulder point A[leg]
    double Ax, Ay, Az;
    // Geometry (mm, radians)
    double base_angle;    // s0[leg] - moving platform joint angle
    double rx, hz, fy;    // base radius, base height, base offset
    double arm_len;       // Lab - shoulder arm length
    double rod_len;       // Lbc - connecting rod length
    double plat_radius;   // Rx
    double plat_height;   // Hz
};

// Sample a pose trapq at absolute print time `print_time`.  The pose trapq is
// written by the virtual A/B/C axes with the same print_time base as the main
// XYZ trapq, so the active move is the one covering this instant.  Moves that
// have been processed may live in either `moves` or `history` (see
// motion_queuing.py finalize), so both lists are searched.  Returns `fallback`
// if no move covers the instant (e.g. pose axis idle) so the caller keeps its
// last pose.
static double
rss6_pose_sample(struct trapq *tq, double print_time, double fallback)
{
    if (tq == NULL)
        return fallback;
    struct move *m;
    // Moves in `moves` are ordered oldest->newest; find the one covering t.
    list_for_each_entry(m, &tq->moves, node) {
        if (m->move_t <= 0.)
            continue;             // sentinel
        double mt = print_time - m->print_time;
        if (mt < 0.)
            break;                // future move
        if (mt <= m->move_t)
            return move_get_coord(m, mt).x;
    }
    // Processed moves live in `history` (also ordered).  Pick the covering
    // one; if several overlap, the last covering move is the most recent.
    double result = fallback;
    list_for_each_entry(m, &tq->history, node) {
        if (m->move_t <= 0.)
            continue;
        double mt = print_time - m->print_time;
        if (mt < 0.)
            continue;
        if (mt <= m->move_t)
            result = move_get_coord(m, mt).x;
    }
    return result;
}

// Apply Sr = Rz(yaw)*Ry(pitch)*Rx(roll) to vector v, write to out.
// This is the exact analogue of _mat_vec(Sr, v) in rss_math.py.
static void
rss6_rotate(double roll, double pitch, double yaw,
            double vx, double vy, double vz,
            double *ox, double *oy, double *oz)
{
    double cp = cos(pitch), sp = sin(pitch);
    double cr = cos(roll),  sr = sin(roll);
    double cy = cos(yaw),   sy = sin(yaw);
    // Rx(roll)
    double x1 = vx;
    double y1 = vy * cr - vz * sr;
    double z1 = vy * sr + vz * cr;
    // Ry(pitch)
    double x2 = x1 * cp + z1 * sp;
    double y2 = y1;
    double z2 = -x1 * sp + z1 * cp;
    // Rz(yaw)
    double x3 = x2 * cy - y2 * sy;
    double y3 = x2 * sy + y2 * cy;
    double z3 = z2;
    *ox = x3; *oy = y3; *oz = z3;
}

static double
rss6_stepper_calc_position(struct stepper_kinematics *sk, struct move *m,
                           double move_time)
{
    struct rss6_stepper *rs = container_of(sk, struct rss6_stepper, sk);
    struct coord c = move_get_coord(m, move_time);
    double px = c.x, py = c.y, pz = c.z;

    // Attitude: sample the pose trapqs at this step's absolute time when the
    // virtual A/B/C axes are configured; otherwise use the global pose set
    // by RSS6_POSE.  Sampling is per-step, so attitude follows the trajectory
    // continuously (G1 X/Y/Z + A/B/C linkage) and feeds the same IK.
    double roll = rs->roll, pitch = rs->pitch, yaw = rs->yaw;
    if (rs->pose_tq[0] != NULL || rs->pose_tq[1] != NULL
        || rs->pose_tq[2] != NULL) {
        double abs_time = m->print_time + move_time;
        roll = rss6_pose_sample(rs->pose_tq[0], abs_time, roll);
        pitch = rss6_pose_sample(rs->pose_tq[1], abs_time, pitch);
        yaw = rss6_pose_sample(rs->pose_tq[2], abs_time, yaw);
    }
    double s0i = rs->base_angle;
    double cs = cos(s0i), ss = sin(s0i);

    // C_local = Rz(s0i) * (plat_radius, +/-fy, plat_height)
    // NOTE: original C# uses lowercase fy (base offset) here, not platform Fy.
    double fyy = (rs->leg == 0 || rs->leg == 2 || rs->leg == 4)
                 ? -rs->fy : rs->fy;
    double clx = rs->plat_radius * cs - fyy * ss;
    double cly = rs->plat_radius * ss + fyy * cs;
    double clz = rs->plat_height;

    // c = Sr * C_local + Sp
    double cx, cy, cz;
    rss6_rotate(roll, pitch, yaw, clx, cly, clz, &cx, &cy, &cz);
    cx += px; cy += py; cz += pz;

    // ac = c - A
    double nx = cx - rs->Ax;
    double ny = cy - rs->Ay;
    double nz = cz - rs->Az;

    double Lab = rs->arm_len, Lbc = rs->rod_len;
    double ac2 = nx * nx + ny * ny + nz * nz;

    // Port of RSSCaculate.cs lines 222-235, with the even-leg fy bug fixed:
    // the compensation term uses the same signed offset (fyy) as the A point.
    // The C# used a fixed +fy, leaving a 2fy*(nx*sin s0 - ny*cos s0) closure
    // residual on legs 0/2/4 at off-center poses.  Atan(b/a) is intentional.
    double w = (Lbc * Lbc - Lab * Lab - ac2) / 2.0;
    w += rs->Ax * nx + rs->Ay * ny + rs->Az * nz;
    w += (-rs->rx * nx * cs + fyy * nx * ss
          - rs->rx * ny * ss - fyy * ny * cs
          - rs->hz * nz);
    double a = -nz * Lab;
    double b = nx * cs * Lab + ny * ss * Lab;
    double ab2 = sqrt(a * a + b * b);
    if (ab2 < 1e-9)
        return 0.;
    w /= ab2;
    if (w < -1.0) w = -1.0;
    if (w > 1.0)  w = 1.0;
    double seta2 = (a == 0.) ? copysign(1.5707963267948966, b) : atan(b / a);
    return asin(w) - seta2;   // motor angle in radians
}

struct stepper_kinematics * __visible
rss6_stepper_alloc(int leg, double Ax, double Ay, double Az,
                   double base_angle, double rx, double hz, double fy,
                   double arm_len, double rod_len,
                   double plat_radius, double plat_height)
{
    struct rss6_stepper *rs = malloc(sizeof(*rs));
    memset(rs, 0, sizeof(*rs));
    rs->leg = leg;
    rs->Ax = Ax; rs->Ay = Ay; rs->Az = Az;
    rs->base_angle = base_angle;
    rs->rx = rx; rs->hz = hz; rs->fy = fy;
    rs->arm_len = arm_len;
    rs->rod_len = rod_len;
    rs->plat_radius = plat_radius;
    rs->plat_height = plat_height;
    rs->sk.calc_position_cb = rss6_stepper_calc_position;
    rs->sk.active_flags = AF_X | AF_Y | AF_Z;
    return &rs->sk;
}

// Update the shared platform pose for a stepper (radians).
void __visible
rss6_stepper_set_pose(struct stepper_kinematics *sk,
                      double roll, double pitch, double yaw)
{
    struct rss6_stepper *rs = container_of(sk, struct rss6_stepper, sk);
    rs->roll = roll;
    rs->pitch = pitch;
    rs->yaw = yaw;
}

// Attach optional pose trapqs (one per attitude axis: roll/pitch/yaw).
// Pass NULL for an axis to keep using the global pose for that component.
void __visible
rss6_stepper_set_pose_trapqs(struct stepper_kinematics *sk,
                             struct trapq *tq_roll,
                             struct trapq *tq_pitch,
                             struct trapq *tq_yaw)
{
    struct rss6_stepper *rs = container_of(sk, struct rss6_stepper, sk);
    rs->pose_tq[0] = tq_roll;
    rs->pose_tq[1] = tq_pitch;
    rs->pose_tq[2] = tq_yaw;
}
