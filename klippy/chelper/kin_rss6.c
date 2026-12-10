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
    int ik_mode;             // 0=original C# port, 1=geometric closure
    double roll, pitch, yaw; // platform pose in radians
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

// Apply Sr = Rz(yaw)*Ry(pitch)*Rx(roll) to vector v, write to out.
// This is the exact analogue of _mat_vec(Sr, v) in rss_math.py.
static void
rss6_rotate(struct rss6_stepper *rs, double vx, double vy, double vz,
            double *ox, double *oy, double *oz)
{
    double cp = cos(rs->pitch), sp = sin(rs->pitch);
    double cr = cos(rs->roll),  sr = sin(rs->roll);
    double cy = cos(rs->yaw),   sy = sin(rs->yaw);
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
    rss6_rotate(rs, clx, cly, clz, &cx, &cy, &cz);
    cx += px; cy += py; cz += pz;

    // ac = c - A
    double nx = cx - rs->Ax;
    double ny = cy - rs->Ay;
    double nz = cz - rs->Az;

    double Lab = rs->arm_len, Lbc = rs->rod_len;
    double ac2 = nx * nx + ny * ny + nz * nz;

    // w = (Lbc^2 - Lab^2 - |ac|^2)/2 + A.ac
    //     - rx*nx*cos(s0i) + fy*nx*sin(s0i)
    //     - rx*ny*sin(s0i) - fy*ny*cos(s0i) - hz*nz
    double a = -nz * Lab;
    double b = nx * cs * Lab + ny * ss * Lab;
    double ab2 = sqrt(a * a + b * b);
    if (ab2 < 1e-9)
        return 0.;
    double seta2 = atan2(b, a);
    double base;
    if (rs->ik_mode == 0) {
        // Faithful port of the 2024 C# solver (includes its fy term).
        w = (Lbc * Lbc - Lab * Lab - ac2) / 2.0;
        w += rs->Ax * nx + rs->Ay * ny + rs->Az * nz;
        w += (-rs->rx * nx * cs + rs->fy * nx * ss
              - rs->rx * ny * ss - rs->fy * ny * cs
              - rs->hz * nz);
        w /= ab2;
    } else {
        // Physically consistent closure |C - B| == Lbc:
        // ab2*sin(omega+seta2) = (|ac|^2 + Lab^2 - Lbc^2)/2
        w = (ac2 + Lab * Lab - Lbc * Lbc) / (2.0 * ab2);
    }
    if (w < -1.0) w = -1.0;
    if (w > 1.0)  w = 1.0;
    base = (rs->ik_mode == 0) ? asin(w)
        : (3.14159265358979323846 - asin(w));
    return base - seta2;      // motor angle in radians
}

struct stepper_kinematics * __visible
rss6_stepper_alloc(int leg, int ik_mode,
                   double Ax, double Ay, double Az,
                   double base_angle, double rx, double hz, double fy,
                   double arm_len, double rod_len,
                   double plat_radius, double plat_height)
{
    struct rss6_stepper *rs = malloc(sizeof(*rs));
    memset(rs, 0, sizeof(*rs));
    rs->leg = leg;
    rs->ik_mode = ik_mode;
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
