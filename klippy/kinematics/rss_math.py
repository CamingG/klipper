# 6-RSS parallel robot inverse kinematics math
#
# Ported from CamingG/6-RSS-Robot (RSS/RSSCaculate.cs) which was
# developed in 2024 by Caming Yang.  The C# original used MathNet.Numerics
# complex DenseMatrix/DenseVector; this module implements the same math with
# plain Python floats and tuples (Klipper has no external math deps).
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

The algorithm is a direct port of RssCaculate.GetMotorRotation() from the
original C# project.  Rotation convention matches the original:
    Sr = Rz(alpha) * Ry(beta) * Rx(gamma)
where alpha=yaw(RoZ), beta=pitch(RoY), gamma=roll(RoX).

IK modes
--------
'original'  (default) : byte-for-byte faithful port of the 2024 C# solver,
                        including its fy offset term.  NOTE: that term makes
                        the solver inconsistent with the forward geometry
                        implied by RssCaculate.GetBpoint().  Use this mode
                        only to reproduce results from the old simulator.
'geometric'           : physically self-consistent closure, i.e.
                        |C - B| == rod_length with
                        B = A + Rz(s0)*Ry(omega)*(arm_length, 0, 0).
                        Forward kinematics is exact in this mode.  This is
                        the recommended mode for real hardware.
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


def _trilateration(c1, c2, c3, radius2):
    """Intersect three equal-radius spheres.  Returns one of two roots."""
    s21 = _vec_sub(c2, c1)
    s31 = _vec_sub(c3, c1)
    d = _norm(s21)
    if d < 1e-9:
        raise ValueError("degenerate sphere centers")
    ex = tuple(v / d for v in s21)
    i = _dot(ex, s31)
    vey = _vec_sub(s31, tuple(i * v for v in ex))
    eyn = _norm(vey)
    if eyn < 1e-9:
        raise ValueError("collinear sphere centers")
    ey = tuple(v / eyn for v in vey)
    ez = _cross(ex, ey)
    j = _dot(ey, s31)
    x = (radius2 - radius2 + d * d) / (2. * d)
    y = (radius2 - radius2 - x * x + (x - i)**2 + j*j) / (2. * j)
    z = -math.sqrt(max(0., radius2 - x*x - y*y))
    off = _vec_add(tuple(x*v for v in ex),
                   _vec_add(tuple(y*v for v in ey), tuple(z*v for v in ez)))
    return _vec_add(c1, off)


def _reflect_point(p, centers):
    """Mirror p across the plane defined by three sphere centers."""
    c1 = centers[0]
    n = _cross(_vec_sub(centers[1], c1), _vec_sub(centers[2], c1))
    nn = _norm(n)
    if nn < 1e-9:
        return p
    dist = _dot(_vec_sub(p, c1), n) / nn
    return tuple(p[k] - 2. * dist * n[k] / nn for k in range(3))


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


class RSS6Solver:
    """6-RSS inverse kinematics solver.

    Geometry parameters are passed as a dict (see DEFAULT_GEOMETRY).
    """

    def __init__(self, geometry=None, ik_mode='original'):
        g = dict(DEFAULT_GEOMETRY)
        if geometry:
            g.update(geometry)
        if ik_mode not in ('original', 'geometric'):
            raise ValueError("Unknown ik_mode: %s" % (ik_mode,))
        self.g = g
        self.ik_mode = ik_mode
        # Precompute the six static-platform shoulder points A[i] = Rz(p0[i]) * (rx, +/-fy, hz)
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
            # Moving-platform joint C[i] = Sr * (Rz(s0[i]) * (Rx, +/-fy, Hz)) + Sp
            # NOTE: the original C# uses the lowercase 'fy' (base_offset) here,
            # not the uppercase 'Fy' field.  We preserve that behavior.
            fyy = -fy if i in (0, 2, 4) else fy
            c_local = _mat_vec(_rot_z(g['platform_angles'][i]), (Rx, fyy, Hz))
            c = _vec_add(_mat_vec(Sr, c_local), Sp)

            ac = _vec_sub(c, self.A[i])
            nx, ny, nz = ac
            s0i = g['platform_angles'][i] * DEG

            a = -nz * Lab
            b = nx * math.cos(s0i) * Lab + ny * math.sin(s0i) * Lab
            ab2 = math.sqrt(a * a + b * b)
            if ab2 < 1e-9:
                # Degenerate: arm projection is zero, angle undefined
                success = False
                angles.append(0.)
                continue
            seta2 = math.atan2(b, a)
            if self.ik_mode == 'original':
                # Faithful 2024 C# port (note the extra fy term).
                w = (Lbc * Lbc - Lab * Lab - _dot(ac, ac)) / 2.0
                w += _dot(self.A[i], ac)
                w += (-rx * nx * math.cos(s0i) + fy * nx * math.sin(s0i)
                      - rx * ny * math.sin(s0i) - fy * ny * math.cos(s0i)
                      - hz * nz)
                w /= ab2
                base = math.asin(_clamp(w))
            else:
                # Geometric closure: |C - B| == Lbc with
                # B = A + Rz(s0)*Ry(omega)*(Lab, 0, 0).
                # ab2*sin(omega+seta2) = (|ac|^2 + Lab^2 - Lbc^2)/2
                w = (_dot(ac, ac) + Lab * Lab - Lbc * Lbc) / (2.0 * ab2)
                base = math.pi - math.asin(_clamp(w))
            if w < -1.0 or w > 1.0:
                # Target pose unreachable for this leg (asin domain error)
                success = False
            omega = base - seta2
            angles.append(omega if not degrees else omega / DEG)

        return success, tuple(angles)

    def b_point(self, omega_deg, leg):
        """B = A + Rz(s0[leg]) * Ry(omega) * (arm_length, 0, 0)."""
        g = self.g
        w = omega_deg * DEG
        v = (g['arm_length'] * math.cos(w), 0.,
             -g['arm_length'] * math.sin(w))
        return _vec_add(self.A[leg],
                        _mat_vec(_rot_z(g['platform_angles'][leg]), v))

    def c_local(self, leg):
        """Moving-platform joint in its own leg frame (C# uses fy, not Fy)."""
        g = self.g
        fyy = -g['base_offset'] if leg in (0, 2, 4) else g['base_offset']
        return _mat_vec(_rot_z(g['platform_angles'][leg]),
                        (g['platform_radius'], fyy, g['platform_height']))

    def cartesian_from_angles(self, angles_deg, roll=0., pitch=0., yaw=0.,
                              initial=None):
        """Forward kinematics: six motor angles -> platform translation.

        In 'geometric' mode this is an exact trilateration (the inverse of
        motor_angles()).  In 'original' mode no closed form exists because
        the C# solver's fy term breaks the closure, so a damped Gauss-Newton
        inversion of motor_angles() is used instead; 'initial' seeds it.
        """
        if self.ik_mode == 'geometric':
            Sr = self.rotation_matrix(roll, pitch, yaw)
            legs = (0, 2, 4)
            centers = [_vec_sub(self.b_point(angles_deg[i], i),
                                _mat_vec(Sr, self.c_local(i)))
                       for i in legs]
            r2 = self.g['rod_length'] ** 2
            p = _trilateration(*centers, r2)
            p_alt = _reflect_point(p, centers)
            # Platform is above the base plane: pick the upper root.
            return p if p[2] >= p_alt[2] else p_alt
        # Original mode: numerical inversion of the exact same IK used for
        # step generation, so G92 / position reporting stay consistent.
        p = list(initial) if initial else [0., 0., 300.]
        for _ in range(15):
            ok, cur = self.motor_angles(roll, pitch, yaw, *p)
            resid = [(cur[i] - angles_deg[i]) * DEG for i in range(6)]
            if max(abs(v) for v in resid) < 1e-7:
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
    return RSS6Solver(g, geometry.get('ik_mode', 'original'))
