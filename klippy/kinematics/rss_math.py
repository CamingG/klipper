# 6-RSS parallel robot inverse kinematics math
#
# Faithful port of CamingG/6-RSS-Robot (RSS/RSSCaculate.cs, 2024) by
# Caming Yang.  The C# original used MathNet.Numerics complex
# DenseMatrix/DenseVector; this module implements the same math with plain
# Python floats and tuples (Klipper has no external math deps).
#
# IMPORTANT: the C# solver uses Math.Atan(b/a), NOT Math.Atan2(b,a).
# These differ by 180 degrees when a<0.  Do not "fix" this - it is required
# to reproduce the original solver's motor angles.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
#
# Geometry (6-RSS = 6 legs, each Revolute-Spherical-Spherical):
#   - A fixed base platform with 3 pairs of shoulder joints
#   - A moving platform with 3 pairs of leg attachment points
#   - 6 identical legs: shoulder arm (Lab) + connecting rod (Lbc)
#   - Each shoulder joint is driven by a motor angle (omega)
"""
Pure-python inverse kinematics for the 6-RSS parallel robot.

Inputs (pose):
    roll, pitch, yaw : platform rotation in DEGREES (RoX, RoY, RoZ)
    px, py, pz       : platform translation (Sp, mm)

Output:
    six motor angles omega[0..5] in DEGREES (one per leg)

The algorithm is a direct port of RssCaculate.GetMotorRotation().
Rotation convention matches the original:
    Sr = Rz(alpha) * Ry(beta) * Rx(gamma)
where alpha=yaw(RoZ), beta=pitch(RoY), gamma=roll(RoX).
"""

import math

# Default geometry from the original C# console tool (6RSSrobot/Program.cs)
DEFAULT_GEOMETRY = {
    'base_radius': 200.0,     # rx  - static platform joint radius
    'base_height': 20.0,      # hz  - static platform axis height
    'base_offset': 30.0,      # fy  - static platform link offset
    'base_angles': (0., 0., 120., 120., 240., 240.),   # p0 (degrees)
    'arm_length': 200.0,      # Lab - shoulder arm length
    'rod_length': 400.0,      # Lbc - connecting rod length
    'platform_radius': 100.0, # Rx  - moving platform joint radius
    'platform_height': -20.0, # Hz  - moving platform axis height
    'platform_offset': 30.0,  # Fy  - moving platform link offset
    'platform_angles': (0., 0., 120., 120., 240., 240.),  # s0 (degrees)
}

DEG = math.pi / 180.0


def _rot_x(angle_deg):
    """Rotation matrix about X, angle in degrees. Returns 3x3 tuple of tuples."""
    a = angle_deg * DEG
    c, s = math.cos(a), math.sin(a)
    return ((1., 0., 0.), (0., c, -s), (0., s, c))


def _rot_y(angle_deg):
    """Rotation matrix about Y, angle in degrees."""
    a = angle_deg * DEG
    c, s = math.cos(a), math.sin(a)
    return ((c, 0., s), (0., 1., 0.), (-s, 0., c))


def _rot_z(angle_deg):
    """Rotation matrix about Z, angle in degrees."""
    a = angle_deg * DEG
    c, s = math.cos(a), math.sin(a)
    return ((c, -s, 0.), (s, c, 0.), (0., 0., 1.))


def _mat_mul(a, b):
    """3x3 matrix multiply."""
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3))
                       for j in range(3)) for i in range(3))


def _mat_vec(m, v):
    """3x3 matrix times vector."""
    return tuple(sum(m[i][j] * v[j] for j in range(3)) for i in range(3))


def _vec_sub(a, b):
    return tuple(a[i] - b[i] for i in range(3))


def _vec_add(a, b):
    return tuple(a[i] + b[i] for i in range(3))


def _dot(a, b):
    return sum(a[i] * b[i] for i in range(3))


def _norm(a):
    return math.sqrt(_dot(a, a))


def _clamp(v):
    return max(-1.0, min(1.0, v))


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _atan_div(b, a):
    """C# Math.Atan(b/a).  Differs from atan2 by pi when a<0."""
    if a == 0.:
        return math.copysign(math.pi / 2., b)
    return math.atan(b / a)


class RSS6Solver:
    """6-RSS inverse kinematics solver (faithful C# port).

    Geometry parameters are passed as a dict (see DEFAULT_GEOMETRY).
    """

    def __init__(self, geometry=None):
        g = dict(DEFAULT_GEOMETRY)
        if geometry:
            g.update(geometry)
        self.g = g
        # Precompute the six static-platform shoulder points
        # A[i] = Rz(p0[i]) * (rx, +/-fy, hz)
        rx = g['base_radius']
        hz = g['base_height']
        fy = g['base_offset']
        self.A = []
        for i, ang in enumerate(g['base_angles']):
            fyy = -fy if i in (0, 2, 4) else fy
            self.A.append(_mat_vec(_rot_z(ang), (rx, fyy, hz)))

    def rotation_matrix(self, roll, pitch, yaw):
        """Sr = Rz(yaw) * Ry(pitch) * Rx(roll), all degrees."""
        return _mat_mul(_mat_mul(_rot_z(yaw), _rot_y(pitch)), _rot_x(roll))

    def motor_angles(self, roll, pitch, yaw, px, py, pz, degrees=True):
        """Solve the six motor angles for a given platform pose.

        Returns (success, angles) where angles is a tuple of 6 motor angles.
        By default angles are in DEGREES (matching the C# original).  Pass
        degrees=False to get radians (handy for Klipper stepper positions).
        """
        g = self.g
        Sr = self.rotation_matrix(roll, pitch, yaw)
        Sp = (px, py, pz)
        Lab = g['arm_length']
        Lbc = g['rod_length']
        rx = g['base_radius']
        hz = g['base_height']
        fy = g['base_offset']
        Rx = g['platform_radius']
        Hz = g['platform_height']

        angles = []
        success = True
        for i in range(6):
            # C[i] = Sr * (Rz(s0[i]) * (Rx, +/-fy, Hz)) + Sp
            # NOTE: the C# uses lowercase 'fy' (base_offset) here, not 'Fy'.
            fyy = -fy if i in (0, 2, 4) else fy
            c_local = _mat_vec(_rot_z(g['platform_angles'][i]), (Rx, fyy, Hz))
            c = _vec_add(_mat_vec(Sr, c_local), Sp)

            ac = _vec_sub(c, self.A[i])
            nx, ny, nz = ac
            s0i = g['platform_angles'][i] * DEG

            # C# w formula (RSSCaculate.cs lines 222-228) with the even-leg
            # fy bug fixed: the compensation term must use the same signed
            # offset (fyy) as the A point.  The C# used a fixed +fy, which
            # left a 2fy*(nx*sin s0 - ny*cos s0) closure residual on legs
            # 0/2/4 at off-center poses.  Using fyy cancels it identically.
            w = (Lbc * Lbc - Lab * Lab - _dot(ac, ac)) / 2.0
            w += _dot(self.A[i], ac)
            w += (-rx * nx * math.cos(s0i) + fyy * nx * math.sin(s0i)
                  - rx * ny * math.sin(s0i) - fyy * ny * math.cos(s0i)
                  - hz * nz)
            a = -nz * Lab
            b = nx * math.cos(s0i) * Lab + ny * math.sin(s0i) * Lab
            ab2 = math.sqrt(a * a + b * b)
            if ab2 < 1e-9:
                success = False
                angles.append(0.)
                continue
            w /= ab2
            if w < -1.0 or w > 1.0:
                success = False
            # C# uses Atan(b/a), NOT Atan2(b,a) - the 180-degree difference
            seta2 = _atan_div(b, a)
            omega = math.asin(_clamp(w)) - seta2
            angles.append(omega if not degrees else omega / DEG)

        return success, tuple(angles)

    def b_point(self, omega_deg, leg):
        """B = A + Rz(s0[leg]) * Ry(omega) * (arm_length, 0, 0).

        Used by the self-test to check rod-length closure.
        """
        g = self.g
        w = omega_deg * DEG
        v = (g['arm_length'] * math.cos(w), 0.,
             -g['arm_length'] * math.sin(w))
        return _vec_add(self.A[leg],
                        _mat_vec(_rot_z(g['platform_angles'][leg]), v))

    def c_local(self, leg):
        """Moving-platform joint in its own leg frame."""
        g = self.g
        fyy = -g['base_offset'] if leg in (0, 2, 4) else g['base_offset']
        return _mat_vec(_rot_z(g['platform_angles'][leg]),
                        (g['platform_radius'], fyy, g['platform_height']))

    def cartesian_from_angles(self, angles_deg, roll=0., pitch=0., yaw=0.,
                              initial=None):
        """Forward kinematics: six motor angles -> platform translation.

        The C# solver is only approximately geometrically closed (the fy
        offset term leaves a small residual on even legs at off-center
        poses), so there is no exact closed-form forward solution.  Use a
        damped Gauss-Newton inversion of the same IK; 'initial' seeds it.
        """
        p = list(initial) if initial else [0., 0., 300.]
        for _ in range(20):
            ok, cur = self.motor_angles(roll, pitch, yaw, *p)
            resid = [(cur[i] - angles_deg[i]) * DEG for i in range(6)]
            if max(abs(v) for v in resid) < 1e-8:
                break
            h = 0.05
            cols = []
            for k in range(3):
                pp = list(p)
                pp[k] += h
                ok2, nxt = self.motor_angles(roll, pitch, yaw, *pp)
                cols.append([(nxt[i] - cur[i]) * DEG / h for i in range(6)])
            jac = [[cols[u][i] for u in range(3)] for i in range(6)]
            hmat = [[sum(jac[i][u] * jac[i][v] for i in range(6))
                     for v in range(3)] for u in range(3)]
            gvec = [sum(jac[i][u] * resid[i] for i in range(6))
                    for u in range(3)]
            dp = _solve3(hmat, gvec)
            if dp is None:
                break
            for k in range(3):
                p[k] -= max(-25., min(25., dp[k]))
        return tuple(p)

    def get_shoulder_points(self):
        """Return the six static shoulder points A[i] (for diagnostics)."""
        return self.A


def _solve3(h, b):
    """Solve a 3x3 linear system by Gaussian elimination with pivoting."""
    m = [list(h[i]) + [b[i]] for i in range(3)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            return None
        m[col], m[piv] = m[piv], m[col]
        for row in range(col + 1, 3):
            f = m[row][col] / m[col][col]
            for k in range(col, 4):
                m[row][k] -= f * m[col][k]
    out = [0.] * 3
    for row in (2, 1, 0):
        out[row] = (m[row][3] - sum(m[row][k] * out[k]
                                   for k in range(row + 1, 3))) / m[row][row]
    return out


def load_solver_from_config(geometry):
    """Build a solver from a dict of Klipper config values (mm/degrees)."""
    keys = {
        'base_radius': 'base_radius', 'base_height': 'base_height',
        'base_offset': 'base_offset', 'arm_length': 'arm_length',
        'rod_length': 'rod_length', 'platform_radius': 'platform_radius',
        'platform_height': 'platform_height',
        'platform_offset': 'platform_offset',
    }
    g = {}
    for dst, src in keys.items():
        if src in geometry:
            g[dst] = geometry[src]
    for name in ('base_angles', 'platform_angles'):
        if name in geometry:
            val = geometry[name]
            if isinstance(val, str):
                val = tuple(float(x) for x in val.replace(',', ' ').split())
            g[name] = val
    return RSS6Solver(g)
