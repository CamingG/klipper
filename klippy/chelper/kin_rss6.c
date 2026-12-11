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

#include <math.h> // sin, cos, sqrt, asin, atan, copysign
#include <stddef.h> // offsetof
#include <stdlib.h> // malloc
#include <string.h> // memset
#include "compiler.h" // __visible
#include "itersolve.h" // struct stepper_kinematics
#include "trapq.h" // move_get_coord, move_get_distance

#define RSS6_DEG2RAD 0.017453292519943295

struct rss6_stepper {
    struct stepper_kinematics sk;
    int leg;                 // leg index 0..5
    double roll, pitch, yaw; // platform pose in radians (fallback / RSS_POSE)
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

// ---------------------------------------------------------------------------
// Quaternion attitude interpolation (SLERP).
//
// The three A/B/C pose trapqs now each carry a segment for EVERY move, with
// identical print_time and duration (see RSS6PoseAxis.always_process_move in
// rss6.py).  Unchanged axes get a zero-distance "hold" segment.  Because all
// three queues share the same time windows, their normalized progress u is
// identical and it is safe to drive one quaternion SLERP from it.
//
// This removes the previous failure mode: when an axis was left unchanged by
// a G1 (eg. G1 A5 B3 C-2 keeps A=5), toolhead.py simply never called
// process_move() for that axis, leaving a stale segment in its trapq while
// the other two axes used a new one.  The u values desynced, jumped 1 -> 0 at
// a step boundary, the IK motor angles oscillated and stepcompress aborted
// with "Invalid sequence".
//
// Quaternion convention (Hamilton, w+x+y+z) matches Sr=Rz(yaw)Ry(pitch)Rx(roll)
// from rss_math.py.  Verified element-by-element by tools/test_rss6_slerp.py.
// ---------------------------------------------------------------------------

struct rss6_quat { double w, x, y, z; };

// Euler angles (radians) -> quaternion, ZYX order = Rz(yaw)Ry(pitch)Rx(roll).
static struct rss6_quat
rss6_quat_from_rpy(double roll, double pitch, double yaw)
{
    double cr = cos(roll * .5), sr = sin(roll * .5);
    double cp = cos(pitch * .5), sp = sin(pitch * .5);
    double cy = cos(yaw * .5), sy = sin(yaw * .5);
    struct rss6_quat q;
    q.w = cr*cp*cy + sr*sp*sy;
    q.x = sr*cp*cy - cr*sp*sy;
    q.y = cr*sp*cy + sr*cp*sy;
    q.z = cr*cp*sy - sr*sp*cy;
    return q;
}

// Quaternion -> Euler (radians), inverse of rss6_quat_from_rpy (ZYX).
static void
rss6_quat_to_rpy(struct rss6_quat q, double *roll, double *pitch, double *yaw)
{
    double sinr_cosp = 2. * (q.w*q.x + q.y*q.z);
    double cosr_cosp = 1. - 2. * (q.x*q.x + q.y*q.y);
    *roll = atan2(sinr_cosp, cosr_cosp);
    double sinp = 2. * (q.w*q.y - q.z*q.x);
    if (sinp > 1.) sinp = 1.;
    if (sinp < -1.) sinp = -1.;
    *pitch = asin(sinp);
    double siny_cosp = 2. * (q.w*q.z + q.x*q.y);
    double cosy_cosp = 1. - 2. * (q.y*q.y + q.z*q.z);
    *yaw = atan2(siny_cosp, cosy_cosp);
}

// Spherical linear interpolation between qa and qb at fraction t in [0,1].
// Takes the shortest path (negates qb when qa.qb<0) and normalizes the result.
static struct rss6_quat
rss6_quat_slerp(struct rss6_quat qa, struct rss6_quat qb, double t)
{
    double dot = qa.w*qb.w + qa.x*qb.x + qa.y*qb.y + qa.z*qb.z;
    if (dot < 0.) {
        qb.w = -qb.w; qb.x = -qb.x; qb.y = -qb.y; qb.z = -qb.z;
        dot = -dot;
    }
    double wa, wb;
    if (dot > .9995) {
        wa = 1. - t;
        wb = t;
    } else {
        double theta = acos(dot);
        double st = sin(theta);
        wa = sin((1. - t) * theta) / st;
        wb = sin(t * theta) / st;
    }
    struct rss6_quat q;
    q.w = wa*qa.w + wb*qb.w;
    q.x = wa*qa.x + wb*qb.x;
    q.y = wa*qa.y + wb*qb.y;
    q.z = wa*qa.z + wb*qb.z;
    double norm = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (norm > 1e-12) {
        q.w /= norm; q.x /= norm; q.y /= norm; q.z /= norm;
    }
    return q;
}

// Inspect one pose trapq at absolute time `print_time`.  Searches both the
// active `moves` list and `history` (processed moves are moved there by
// motion_queuing.py).  Return codes:
//   2 - a move covers this instant: fills segment start/end angles and the
//        normalized distance progress u in [0,1] (used to drive the slerp).
//   1 - no covering move, but a completed move exists: axis is idle here, so
//        start=end=that move's final angle (modal hold, do NOT fall back to
//        the global RSS_POSE - that would snap the attitude back on a pure
//        XYZ move that does not touch this attitude axis).
//   0 - no move at all: caller uses its fallback pose.
static int
rss6_pose_segment(struct trapq *tq, double print_time,
                  double *start, double *end, double *u, double *value)
{
    if (tq == NULL)
        return 0;
    struct move *m;
    struct move *covering = NULL;
    struct move *last_done = NULL;
    double last_done_end = 0.;
    list_for_each_entry(m, &tq->moves, node) {
        // trapq keeps sentinel moves with an enormous move_t and zero axes_r;
        // they are not real motion and must not override a covering segment.
        if (m->move_t <= 0.
            || (m->axes_r.x == 0. && m->axes_r.y == 0. && m->axes_r.z == 0.))
            continue;
        double mt = print_time - m->print_time;
        double total = move_get_distance(m, m->move_t);
        double mend = m->start_pos.x + m->axes_r.x * total;
        if (mt >= 0. && mt < m->move_t) {
            covering = m;             // active segment
        } else if (mt >= m->move_t) {
            last_done = m;            // finished (ordered -> latest wins)
            last_done_end = mend;
        }
    }
    if (covering == NULL) {
        list_for_each_entry(m, &tq->history, node) {
            if (m->move_t <= 0.
                || (m->axes_r.x == 0. && m->axes_r.y == 0.
                    && m->axes_r.z == 0.))
                continue;
            double mt = print_time - m->print_time;
            double total = move_get_distance(m, m->move_t);
            double mend = m->start_pos.x + m->axes_r.x * total;
            if (mt >= 0. && mt < m->move_t) {
                covering = m;         // last covering history move is newest
            } else if (mt >= m->move_t) {
                last_done = m;
                last_done_end = mend;
            }
        }
    }
    if (covering != NULL) {
        double mt = print_time - covering->print_time;
        double total = move_get_distance(covering, covering->move_t);
        *start = covering->start_pos.x;
        *end = covering->start_pos.x + covering->axes_r.x * total;
        // A descending attitude segment (eg. A=5 -> 0) has a negative total
        // distance.  move_get_distance() is negative too, so the ratio stays
        // in [0,1]; use fabs() only to test for a degenerate zero-length
        // segment.  Testing `total > 0` here used to force u=1 on every
        // descending segment, which snapped the SLERP straight to its end
        // pose and produced a stepcompress Invalid sequence at the boundary.
        *u = (fabs(total) > 0.) ? move_get_distance(covering, mt) / total : 1.;
        if (*u < 0.) *u = 0.;
        if (*u > 1.) *u = 1.;
        if (value != NULL)
            *value = move_get_coord(covering, mt).x;
        return 2;
    }
    if (last_done != NULL) {
        *start = *end = last_done_end;
        *u = 1.;
        if (value != NULL)
            *value = last_done_end;
        return 1;
    }
    return 0;
}

// Sample the three attitude axes at absolute time and return the RPY pose.
//
// With always_process_move enabled in rss6.py, each axis has a segment for
// every move (zero-distance for an unchanged axis), so when all three axes
// are enabled every pose_segment() returns state 2 over the same time window
// and their u values are identical.  We then run a single quaternion SLERP
// between the segment endpoints (great-circle, uniform rate).  The fallback
// branch handles the case where some axes are disabled: per-axis continuous
// coordinate sampling is piecewise-linear and never jumps.
static void
rss6_pose_slerp(struct rss6_stepper *rs, double abs_time,
                double *roll, double *pitch, double *yaw)
{
    double fallback[3] = { rs->roll, rs->pitch, rs->yaw };
    double st[3], en[3], val[3], u[3] = {-1., -1., -1.};
    int state[3];
    int i;
    for (i = 0; i < 3; i++) {
        st[i] = en[i] = val[i] = fallback[i] / RSS6_DEG2RAD;
        state[i] = rss6_pose_segment(rs->pose_tq[i], abs_time,
                                     &st[i], &en[i], &u[i], &val[i]);
    }
    if (state[0] == 2 && state[1] == 2 && state[2] == 2) {
        // All three axes mid-segment with a shared, identical time window.
        // Hold segments (zero distance) report u=1; pick the progress from
        // an axis that actually moves this segment.  If every axis is a
        // hold the whole pose is constant, so u=1 is correct.
        double progress = 1.;
        for (i = 0; i < 3; i++) {
            if (u[i] >= 0. && fabs(en[i] - st[i]) > 1e-9) {
                progress = u[i];
                break;
            }
        }
        struct rss6_quat qa = rss6_quat_from_rpy(
            st[0] * RSS6_DEG2RAD, st[1] * RSS6_DEG2RAD, st[2] * RSS6_DEG2RAD);
        struct rss6_quat qb = rss6_quat_from_rpy(
            en[0] * RSS6_DEG2RAD, en[1] * RSS6_DEG2RAD, en[2] * RSS6_DEG2RAD);
        struct rss6_quat q = rss6_quat_slerp(qa, qb, progress);
        rss6_quat_to_rpy(q, roll, pitch, yaw);
        return;
    }
    // Partial/disabled axes: fall back to independent continuous sampling.
    // move_get_coord() is continuous across segment boundaries, so this can
    // never produce the u jump that broke the old design.
    int any = 0;
    for (i = 0; i < 3; i++)
        if (state[i]) any = 1;
    if (!any)
        return;  // caller keeps its fallback pose
    *roll  = val[0] * RSS6_DEG2RAD;
    *pitch = val[1] * RSS6_DEG2RAD;
    *yaw   = val[2] * RSS6_DEG2RAD;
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
    // by RSS_POSE.  Sampling is per-step, so attitude follows the trajectory
    // continuously (G1 X/Y/Z + A/B/C linkage) and feeds the same IK.
    double roll = rs->roll, pitch = rs->pitch, yaw = rs->yaw;
    if (rs->pose_tq[0] != NULL || rs->pose_tq[1] != NULL
        || rs->pose_tq[2] != NULL) {
        double abs_time = m->print_time + move_time;
        rss6_pose_slerp(rs, abs_time, &roll, &pitch, &yaw);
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
