# Klipper kinematics for the 6-RSS parallel robot
#
# Ported from CamingG/6-RSS-Robot (2024).  The host side (this file plus
# rss_math.py) performs the inverse kinematics and feeds six revolute
# shoulder joints to the C itersolve helper in chelper/kin_rss6.c.
#
# Klipper's struct coord only carries x/y/z, so:
#   G1 X/Y/Z -> moving-platform translation (mm)
#   roll/pitch/yaw -> platform attitude, set with RSS_POSE (degrees)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, logging
import stepper, chelper
from . import rss_math
from . import rss6_homing

LEG_NAMES = 'abcdef'


class RSS6PoseAxis:
    """A virtual (motor-less) G-code axis carrying one attitude component.

    It participates in toolhead lookahead like a manual_stepper's GCODE_AXIS,
    but its trapq is not consumed by any physical stepper -- instead the six
    rss6 itersolvers sample it to obtain the per-step attitude.  G1 "A/B/C"
    values therefore interpolate along the same trapezoid as XYZ and feed IK.
    """
    def __init__(self, toolhead, motion_queuing, axis_id, init_pos, max_rate):
        self.axis_id = axis_id
        self.commanded_pos = init_pos
        # Opt in to process_move() on every move, even when this axis' value
        # is unchanged.  That appends a zero-distance "hold" segment so all
        # three pose trapqs stay time-synchronized (fixes stepcompress crash
        # on G1 A5 B3 C-2 where A does not move).
        self.always_process_move = True
        self.max_rate = max_rate  # max |deg/s| (0 = unlimited)
        self.trapq = motion_queuing.allocate_trapq()
        self.trapq_append = motion_queuing.lookup_trapq_append()
        self.toolhead_trapq = toolhead.get_trapq()
        toolhead.add_extra_axis(self, init_pos)

    def get_axis_gcode_id(self):
        return self.axis_id

    def get_name(self):
        return 'rss6_pose_' + self.axis_id.lower()

    def process_move(self, print_time, move, ea_index):
        # The pose trapq only needs a start value, an end value and the same
        # print-time window as the main move.  Use one constant-velocity
        # segment instead of trapq's three-phase trapezoid: SLERP wants a
        # single geodesic across the whole move, and this avoids ambiguous
        # state at accel/cruise/decel boundaries.
        total_t = move.accel_t + move.cruise_t + move.decel_t
        start_pos = move.start_pos[ea_index]
        # Use the SAME accel/cruise/decel profile as the main move, scaled by
        # this axis' direction ratio -- exactly how Klipper's extruder and
        # manual_stepper append extra-axis trapq moves.  A constant-velocity
        # segment here would interpolate A/B/C linearly in TIME while XYZ
        # follows its trapezoid; itersolve then computes step times from the
        # main move's distance profile and the mismatch bunches steps into the
        # same clock tick -> stepcompress "Invalid sequence".
        axis_r = move.axes_r[ea_index]
        accel = move.accel * axis_r
        start_v = move.start_v * axis_r
        cruise_v = move.cruise_v * axis_r

        # A pure attitude move has no XYZ component, so the main trapq has no
        # active axis and itersolve would skip all six rss6 steppers.  Append
        # one activation move with a negligible displacement; the physical
        # position change is negligible, but calc_position() samples the pose
        # trapqs at each step and drives the IK.
        if not move.is_kinematic_move and not getattr(
                move, '_rss6_pose_dummy_added', False):
            dummy_dist = 1e-6
            dummy_v = dummy_dist / total_t if total_t > 0. else 0.
            self.trapq_append(self.toolhead_trapq, print_time,
                              total_t, 0., 0.,
                              move.start_pos[0], move.start_pos[1],
                              move.start_pos[2], 1., 0., 0.,
                              dummy_v, dummy_v, 0.)
            move._rss6_pose_dummy_added = True

        self.trapq_append(self.trapq, print_time,
                          move.accel_t, move.cruise_t, move.decel_t,
                          start_pos, 0., 0., 1., 0., 0.,
                          start_v, cruise_v, accel)
        self.commanded_pos = move.end_pos[ea_index]

    def calc_junction(self, prev_move, move, ea_index):
        # Attitude axes: allow a configurable corner velocity; keep it simple
        # (same approach as manual_stepper's GCODE_AXIS path).
        diff_r = move.axes_r[ea_index] - prev_move.axes_r[ea_index]
        if diff_r:
            return (10. / abs(diff_r)) ** 2
        return move.max_cruise_v2

    def check_move(self, move, ea_index):
        # Workspace/reachability is checked by the rss6 IK on the resulting
        # pose.  The optional max_rate (deg/s) is applied here by converting
        # the axis speed limit into the main move's speed limit, the same way
        # manual_stepper's GCODE_AXIS does.  0 disables the limit.
        if not self.max_rate:
            return
        axis_d = move.axes_d[ea_index]
        if not axis_d:
            return
        axis_ratio = move.move_d / abs(axis_d)
        move.limit_speed(self.max_rate * axis_ratio, float('inf'))


def _parse_angles(value, default, config):
    if value is None:
        return tuple(default)
    vals = tuple(float(v) for v in value.replace(',', ' ').split())
    if len(vals) != 6:
        raise config.error("rss6: expected 6 angles, got %d" % (len(vals),))
    return vals


class RSS6Kinematics:
    def __init__(self, toolhead, config):
        self.printer = config.get_printer()
        self.toolhead = toolhead
        # Geometry may live in [rss6] or directly in [printer]
        gcfg = config.getsection('rss6') if config.has_section('rss6') \
            else config.getsection('printer')
        self.gcfg = gcfg

        base_radius = gcfg.getfloat('base_radius', 200., above=0.)
        base_height = gcfg.getfloat('base_height', 20.)
        base_offset = gcfg.getfloat('base_offset', 30.)
        base_angles = _parse_angles(gcfg.get('base_angles', None),
                                    (0., 0., 120., 120., 240., 240.), gcfg)
        arm_length = gcfg.getfloat('arm_length', 200., above=0.)
        rod_length = gcfg.getfloat('rod_length', 400., above=0.)
        plat_radius = gcfg.getfloat('platform_radius', 100., above=0.)
        plat_height = gcfg.getfloat('platform_height', -20.)
        plat_offset = gcfg.getfloat('platform_offset', 30.)
        plat_angles = _parse_angles(gcfg.get('platform_angles', None),
                                    (0., 0., 120., 120., 240., 240.), gcfg)
        geometry = {
            'base_radius': base_radius, 'base_height': base_height,
            'base_offset': base_offset, 'base_angles': base_angles,
            'arm_length': arm_length, 'rod_length': rod_length,
            'platform_radius': plat_radius, 'platform_height': plat_height,
            'platform_offset': plat_offset, 'platform_angles': plat_angles,
        }
        self.solver = rss_math.RSS6Solver(geometry)
        self.geometry = geometry

        # Platform attitude (degrees).  XYZ in G1 remains the translation.
        self.roll = gcfg.getfloat('roll', 0.)
        self.pitch = gcfg.getfloat('pitch', 0.)
        self.yaw = gcfg.getfloat('yaw', 0.)

        # Home is a virtual home (no endstops required on the platform).
        self.home_position = tuple(
            gcfg.getfloat('home_' + a, default)
            for a, default in zip('xyz', (0., 0., 300.)))
        # Speed (mm/s) used by the software G28 to drive back to home pose.
        self.home_speed = gcfg.getfloat('home_speed', 30., above=0.)
        # Hardware endstop homing (enabled with 'endstop_homing: True'):
        #   homing_start_*  : the cartesian pose the planner assumes at the
        #                     start of the search (forcepos).  Set this near
        #                     the switches so IK stays reachable.
        #   homing_target_* : the pose to search toward, beyond the switches.
        #                     Six joint endstops trigger along this path, then
        #                     Klipper retracts and does a second slow search.
        # Both are calibrated after the switches are physically mounted.
        def _pose(prefix, default):
            return tuple(gcfg.getfloat(prefix + a, d)
                         for a, d in zip('xyzabc', default))
        self.homing_start = _pose('homing_start_', (0., 0., 300., 0., 0., 0.))
        self.homing_target = _pose('homing_target_', (0., 0., 250., 0., 0., 0.))
        # Joint-space independent homing parameters.  The six joints are
        # searched one at a time toward their own endstop (see rss6_homing).
        #   joint_home_speed : search speed in rad/s (joint rotation)
        #   joint_home_travel: max search travel in degrees before error
        #   joint_home_dir   : +1/-1 per leg; sign of the search direction
        #   ref_pose_*       : the physical datum pose (P_ref) used to compute
        #                      offset = mechanical_zero - IK(P_ref)
        self.joint_homing = gcfg.getboolean('joint_homing', False)
        self.joint_home_speed = gcfg.getfloat(
            'joint_home_speed', 0.35, above=0.)
        self.joint_home_travel = gcfg.getfloat(
            'joint_home_travel', 90., above=0.)
        dir_cfg = gcfg.get('joint_home_dir', '-1 -1 -1 -1 -1 -1')
        dirs = tuple(float(v) for v in dir_cfg.replace(',', ' ').split())
        if len(dirs) != 6 or any(d not in (-1., 1.) for d in dirs):
            raise config.error("rss6: joint_home_dir needs 6 values of +1/-1")
        self.joint_home_dir = dirs
        self.ref_pose = _pose('ref_pose_', (0., 0., 300., 0., 0., 0.))
        self.calib_offset = tuple(
            gcfg.getfloat('calib_offset_' + a, 0.) for a in LEG_NAMES)
        self.calib_valid = gcfg.getboolean('calib_valid', False)
        self.need_home = True
        self.min_z = gcfg.getfloat('min_z', 150.)
        self.max_z = gcfg.getfloat('max_z', 400., minval=self.min_z)
        self.max_xy = gcfg.getfloat('max_xy', 180., above=0.)
        self.axes_min = toolhead.Coord((-self.max_xy, -self.max_xy, self.min_z))
        self.axes_max = toolhead.Coord((self.max_xy, self.max_xy, self.max_z))
        self._last_pos = list(self.home_position)

        # Setup the six shoulder steppers.  rotation_distance is in radians
        # per motor revolution for these axes (2*pi for a direct drive).
        #
        # Each stepper is wrapped in a single-stepper rail so it can carry an
        # endstop for hardware homing.  The rail is built from the same
        # [stepper_rss6_X] section (which may contain endstop_pin); when no
        # endstop_pin is present the rail still works for M119-style probing
        # but home() falls back to the software home pose.
        self.steppers = []
        self.sks = []
        self.rails = []
        self.endstops = []  # list of (mcu_endstop, name) or None per leg
        self._endstop_names = []
        self._sconfigs = []  # stepper section wrappers (for joint homing)
        homing_enabled = gcfg.getboolean('endstop_homing', False)
        ffi_main, self.ffi_lib = chelper.get_ffi()
        for i, name in enumerate(LEG_NAMES):
            sconfig = config.getsection('stepper_rss6_' + name)
            self._sconfigs.append(sconfig)
            s = stepper.PrinterStepper(sconfig)
            ax, ay, az = self.solver.A[i]
            s.setup_itersolve(
                'rss6_stepper_alloc', i, ax, ay, az,
                math.radians(plat_angles[i]), base_radius, base_height,
                base_offset, arm_length, rod_length, plat_radius,
                plat_height)
            s.set_trapq(toolhead.get_trapq())
            self.steppers.append(s)
            self.sks.append(s.get_stepper_kinematics())
            # Build a rail around this same stepper for endstop homing.  The
            # rail only reads pin/homing settings; it reuses our stepper so
            # the IK itersolve and G1 motion path stay untouched.
            if sconfig.get('endstop_pin', None) is not None:
                rail = stepper.GenericPrinterRail(
                    sconfig, need_position_minmax=False,
                    default_position_endstop=0.)
                rail.add_stepper(s)
                self.rails.append(rail)
                es_list = rail.get_endstops()
                self.endstops.append(es_list[0] if es_list else None)
                self._endstop_names.append(es_list[0][1] if es_list else None)
            else:
                self.rails.append(None)
                self.endstops.append(None)
                self._endstop_names.append(None)
        self.homing_enabled = homing_enabled and all(
            r is not None for r in self.rails)
        # Joint-space homers: wrap each stepper as an independent cartesian
        # axis.  Built lazily on first use so G1 motion path is untouched at
        # startup.  motion_queuing is shared with the rest of Klipper.
        self._homers = None
        self._homing_active = False
        # Optional virtual attitude axes (A/B/C -> roll/pitch/yaw).  When
        # enabled, G1 A/B/C values are interpolated by the toolhead into these
        # axes' trapqs; the six itersolvers sample them per step (see C code).
        # Default is disabled so existing RSS_POSE setups are unaffected.
        self.pose_axes = {}   # 'A'/'B'/'C' -> RSS6PoseAxis
        pose_axis_ids = gcfg.get('pose_axes', '').split()
        if pose_axis_ids:
            valid = {'A': 0, 'B': 1, 'C': 2}
            init_pose = {'A': self.roll, 'B': self.pitch, 'C': self.yaw}
            max_rate = gcfg.getfloat('pose_axis_max_rate', 0., minval=0.)
            motion_queuing = self.printer.load_object(config, 'motion_queuing')
            tq_by_idx = [None, None, None]
            for aid in pose_axis_ids:
                aid = aid.upper()
                if aid not in valid:
                    raise config.error(
                        "rss6: pose_axes contains invalid axis '%s' "
                        "(use A/B/C)" % aid)
                if aid in self.pose_axes:
                    raise config.error("rss6: duplicate pose axis '%s'" % aid)
                pa = RSS6PoseAxis(toolhead, motion_queuing, aid,
                                  init_pose[aid], max_rate)
                self.pose_axes[aid] = pa
                tq_by_idx[valid[aid]] = pa.trapq
            if tq_by_idx[0] or tq_by_idx[1] or tq_by_idx[2]:
                for sk in self.sks:
                    self.ffi_lib.rss6_stepper_set_pose_trapqs(
                        sk, tq_by_idx[0], tq_by_idx[1], tq_by_idx[2])
            logging.info("rss6: pose axes enabled: %s",
                         ", ".join(sorted(self.pose_axes)))

        self._apply_pose(self.roll, self.pitch, self.yaw)
        self.set_position(self.home_position, "")

        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('RSS_POSE', self.cmd_RSS_POSE,
                               desc=self.cmd_RSS_POSE_help)
        gcode.register_command('RSS_STATUS', self.cmd_RSS_STATUS,
                               desc=self.cmd_RSS_STATUS_help)
        gcode.register_command('RSS_CALC', self.cmd_RSS_CALC,
                               desc=self.cmd_RSS_CALC_help)
        gcode.register_command('RSS_ENDSTOPS', self.cmd_RSS_ENDSTOPS,
                               desc=self.cmd_RSS_ENDSTOPS_help)
        gcode.register_command('RSS_HOME_CALIBRATE',
                               self.cmd_RSS_HOME_CALIBRATE,
                               desc=self.cmd_RSS_HOME_CALIBRATE_help)
        gcode.register_command('RSS_HOME_JOINTS', self.cmd_RSS_HOME_JOINTS,
                               desc=self.cmd_RSS_HOME_JOINTS_help)
        # Expose rss6 as a printer object so web clients (webhooks
        # objects/query) can read structured live state without parsing
        # RSS_STATUS text.
        self.printer.add_object('rss6', self)
        logging.info(
            "rss6: initialized pose=(%.3f, %.3f, %.3f) "
            "home=(%.3f, %.3f, %.3f)", self.roll, self.pitch,
            self.yaw, *self.home_position)

    # Joint-space homing helpers -----------------------------------------
    def _build_homers(self):
        if self._homers is not None:
            return
        mq = self.printer.lookup_object('motion_queuing')
        homers = []
        for i, name in enumerate(LEG_NAMES):
            homers.append(rss6_homing.RSS6JointAxis(
                self.printer, self._sconfigs[i], self.steppers[i],
                self.rails[i], self.endstops[i], mq))
        self._homers = homers

    def _home_joints(self):
        """Search each joint toward its endstop independently.

        Returns the list of six mechanical-zero joint angles in radians.
        All six steppers are switched into independent cartesian mode first;
        each is then homed in turn.  A stepper not being homed stays at its
        commanded position (its trapq has no move), so only one joint moves
        at a time and the mechanism cannot fight itself.
        """
        self._build_homers()
        homers = self._homers
        self._homing_active = True
        try:
            for h in homers:
                h.enter()
        except Exception:
            for h in homers:
                h.leave()
            self._homing_active = False
            raise
        zeros = [None] * 6
        try:
            travel = math.radians(self.joint_home_travel)
            speed = self.joint_home_speed
            accel = speed * 4.  # ramp within ~0.25s
            for i, h in enumerate(homers):
                cur = h.commanded_pos
                target = cur + self.joint_home_dir[i] * travel
                zeros[i] = h.do_homing_move(target, speed, accel)
                logging.info("rss6: joint %s home trigger at %.6f rad",
                             LEG_NAMES[i], zeros[i])
        finally:
            for h in homers:
                h.leave()
            self._homing_active = False
        return zeros

    def _pose_from_angles(self, angles_rad):
        """FK: six joint angles (rad) -> platform pose (roll/pitch/yaw fixed)."""
        angles_deg = [math.degrees(a) for a in angles_rad]
        pos = self.solver.cartesian_from_angles(
            angles_deg, self.roll, self.pitch, self.yaw, initial=self._last_pos)
        return pos

    # Kinematics API ------------------------------------------------------
    def get_steppers(self):
        return list(self.steppers)

    def calc_position(self, stepper_positions):
        angles = []
        for s in self.steppers:
            radians = stepper_positions[s.get_name()]
            angles.append(math.degrees(radians))
        pos = self.solver.cartesian_from_angles(
            angles, self.roll, self.pitch, self.yaw, initial=self._last_pos)
        self._last_pos = list(pos)
        return pos

    def set_position(self, newpos, homing_axes):
        for s in self.steppers:
            s.set_position(newpos)
        self._last_pos = list(newpos[:3])
        if homing_axes == 'xyz':
            self.need_home = False

    def clear_homing_state(self, clear_axes):
        if set(clear_axes) & {0, 1, 2}:
            self.need_home = True

    def home(self, homing_state):
        homing_state.set_axes([0, 1, 2])
        if self.homing_enabled:
            if self.joint_homing:
                # Joint-space independent homing: each motor searches toward
                # its own endstop with IK disconnected.  This is the only way
                # six switches at different joint angles can all trigger.
                zeros = self._home_joints()
                if self.calib_valid:
                    # Subtract the stored mechanical-zero offset to express
                    # each joint in the P_ref coordinate frame, then FK to
                    # recover the platform pose.
                    rel = [zeros[i] - self.calib_offset[i] for i in range(6)]
                    pos = self._pose_from_angles(rel)
                else:
                    # No calibration yet: report zeros directly.  The pose
                    # is still FK-derived from the physical joint angles.
                    pos = self._pose_from_angles(zeros)
                self.toolhead.set_position(list(pos[:3]) + [0., 0., 0.])
                self._last_pos = list(pos[:3])
                for aid, ea_index in (('A', 4), ('B', 5), ('C', 6)):
                    pa = self.pose_axes.get(aid)
                    if pa is not None:
                        self.toolhead.commanded_pos[ea_index] = 0.
                        pa.commanded_pos = 0.
                logging.info("rss6: joint home pose=(%.3f %.3f %.3f) calib=%s",
                             pos[0], pos[1], pos[2], self.calib_valid)
            else:
                # Legacy cartesian rail homing (kept for fallback only).
                forcepos = list(self.homing_start[:3])
                movepos = list(self.homing_target[:3])
                homing_state.home_rails(self.rails, forcepos, movepos)
                for aid, ea_index in (('A', 4), ('B', 5), ('C', 6)):
                    pa = self.pose_axes.get(aid)
                    if pa is not None:
                        pa.commanded_pos = self.toolhead.commanded_pos[ea_index]
            self.need_home = False
            self.printer.send_event("homing:home_axes", homing_state)
            return
        # Software home (no endstops configured): drive to the known home
        # pose through IK.  Cold start (0,0,0) is below min_z and unreachable,
        # so declare home there without moving to avoid IK asin saturation.
        cur = list(self.toolhead.get_position())
        goal = list(cur)
        goal[0] = self.home_position[0]
        goal[1] = self.home_position[1]
        goal[2] = self.home_position[2]
        for aid, ea_index in (('A', 4), ('B', 5), ('C', 6)):
            if aid in self.pose_axes:
                goal[ea_index] = 0.
        cur_reachable = (self.min_z <= cur[2] <= self.max_z
                         and abs(cur[0]) <= self.max_xy
                         and abs(cur[1]) <= self.max_xy)
        need_move = any(abs(cur[i] - goal[i]) > 1e-6
                        for i in (0, 1, 2, 4, 5, 6))
        speed = min(self.toolhead.max_velocity, self.home_speed)
        if not cur_reachable:
            self.toolhead.set_position(goal, homing_axes='xyz')
            for aid, ea_index in (('A', 4), ('B', 5), ('C', 6)):
                if aid in self.pose_axes:
                    self.toolhead.commanded_pos[ea_index] = 0.
                    self.pose_axes[aid].commanded_pos = 0.
        elif need_move:
            self.toolhead.move(goal, speed)
        self.need_home = False
        self.printer.send_event("homing:home_axes", homing_state)

    def check_move(self, move):
        if not move.is_kinematic_move:
            return
        end = move.end_pos
        if (abs(end[0]) > self.max_xy or abs(end[1]) > self.max_xy
                or end[2] < self.min_z or end[2] > self.max_z):
            raise move.move_error("rss6: outside workspace")
        if not self._reachable(end):
            raise move.move_error("rss6: pose unreachable")

    def get_status(self, eventtime):
        # Global RSS_POSE attitude (set via RSS_POSE).
        pose_global = {'roll': self.roll, 'pitch': self.pitch,
                       'yaw': self.yaw}
        # Live virtual attitude axes driven by G1 A/B/C (degrees).  When
        # pose_axes are enabled these are the effective roll/pitch/yaw used
        # by the per-step IK; otherwise fall back to the global posture.
        pose_cmd = {}
        for idx, aid in enumerate(('A', 'B', 'C')):
            pa = self.pose_axes.get(aid)
            pose_cmd[aid] = pa.commanded_pos if pa is not None else (
                pose_global[('roll', 'pitch', 'yaw')[idx]])
        # NOTE: endstop states are intentionally NOT reported here.  Calling
        # MCU query_endstop() from get_status() runs during webhooks object
        # polling and violates the reactor's pause rules ("reactor pause
        # disabled"), which shuts the printer down.  Use the RSS_ENDSTOPS
        # gcode command (or M119) to read switches instead.
        return {
            'homed_axes': '' if self.need_home else 'xyz',
            'axis_minimum': self.axes_min,
            'axis_maximum': self.axes_max,
            'roll': self.roll, 'pitch': self.pitch, 'yaw': self.yaw,
            'motor_angles': self._current_angles(degrees=True),
            'pose_axes': pose_cmd,
            'pose_axes_enabled': bool(self.pose_axes),
            'endstops_enabled': any(es is not None for es in self.endstops),
            'joint_homing': self.joint_homing and self.homing_enabled,
            'calib_valid': self.calib_valid,
            'ref_pose': list(self.ref_pose),
            'calib_offset': [math.degrees(o) for o in self.calib_offset],
        }

    # Helpers -------------------------------------------------------------
    def _reachable(self, pos):
        ok, angles = self.solver.motor_angles(
            self.roll, self.pitch, self.yaw, pos[0], pos[1], pos[2],
            degrees=False)
        return ok

    def _current_angles(self, degrees=False):
        angles = [s.get_commanded_position() for s in self.steppers]
        if degrees:
            angles = [math.degrees(a) for a in angles]
        return tuple(angles)

    def _apply_pose(self, roll, pitch, yaw):
        # Keep the physical motor positions unchanged while remapping the
        # commanded cartesian position to the new attitude.
        old_cmd = [s.get_commanded_position() for s in self.steppers]
        old_off = [s._mcu_position_offset for s in self.steppers]
        rr, pp, yy = math.radians(roll), math.radians(pitch), math.radians(yaw)
        for sk in self.sks:
            self.ffi_lib.rss6_stepper_set_pose(sk, rr, pp, yy)
        for s, cmd, off in zip(self.steppers, old_cmd, old_off):
            s._mcu_position_offset = off + cmd - s.get_commanded_position()
        self.roll, self.pitch, self.yaw = roll, pitch, yaw

    # G-Code commands -----------------------------------------------------
    cmd_RSS_POSE_help = "Set platform attitude in degrees (RSS_POSE ROLL= PITCH= YAW=)"
    def cmd_RSS_POSE(self, gcmd):
        self.toolhead.flush_step_generation()
        roll = gcmd.get_float('ROLL', self.roll)
        pitch = gcmd.get_float('PITCH', self.pitch)
        yaw = gcmd.get_float('YAW', self.yaw)
        self._apply_pose(roll, pitch, yaw)
        gcmd.respond_info(
            "rss6 pose: roll=%.3f pitch=%.3f yaw=%.3f" % (roll, pitch, yaw))

    cmd_RSS_STATUS_help = "Report 6-RSS attitude, position and motor angles"
    def cmd_RSS_STATUS(self, gcmd):
        self.toolhead.flush_step_generation()
        pos = self.toolhead.get_position()
        angles = self._current_angles(degrees=True)
        pose_axes = " ".join(
            "%s=%.3f" % (aid, pa.commanded_pos)
            for aid, pa in sorted(self.pose_axes.items()))
        gcmd.respond_info(
            "rss6: pose=(%.3f, %.3f, %.3f)\n"
            "position=(%.3f, %.3f, %.3f) reachable=%s\n"
            "motor angles (deg): %s\n"
            "pose axes commanded (deg): %s" % (
                self.roll, self.pitch, self.yaw,
                pos[0], pos[1], pos[2], self._reachable(pos),
                " ".join("%s=%.3f" % (n, a)
                         for n, a in zip(LEG_NAMES, angles)),
                pose_axes or "(disabled)"))

    cmd_RSS_ENDSTOPS_help = "Probe six joint endstops and motor angles (read-only)"
    def cmd_RSS_ENDSTOPS(self, gcmd):
        print_time = self.toolhead.get_last_move_time()
        states = []
        for i, es in enumerate(self.endstops):
            if es is None:
                states.append("none")
            else:
                try:
                    states.append("TRIGGERED" if es[0].query_endstop(print_time)
                                  else "open")
                except (AttributeError, self.printer.command_error):
                    states.append("notready")
        angles = self._current_angles(degrees=True)
        gcmd.respond_info(
            "rss6 endstops: %s\n"
            "motor angles (deg): %s\n"
            "position=(%.3f, %.3f, %.3f)" % (
                " ".join("%s:%s" % (n, st)
                         for n, st in zip(LEG_NAMES, states)),
                " ".join("%s=%.4f" % (n, a)
                         for n, a in zip(LEG_NAMES, angles)),
                *self.toolhead.get_position()[:3]))

    cmd_RSS_HOME_JOINTS_help = ("Home six joints independently to endstops "
                                "(report mechanical zeros, no pose change)")
    def cmd_RSS_HOME_JOINTS(self, gcmd):
        # Diagnostic: run the joint-space search and just report the raw
        # mechanical-zero angles without applying any calibration.
        if not self.homing_enabled:
            raise gcmd.error("rss6: endstop_homing is not enabled")
        zeros = self._home_joints()
        gcmd.respond_info(
            "rss6 joint mechanical zeros (deg): %s\n"
            "pose from angles: %s" % (
                " ".join("%s=%.4f" % (n, math.degrees(z))
                         for n, z in zip(LEG_NAMES, zeros)),
                ["%.3f" % v for v in self._pose_from_angles(zeros)[:3]]))

    cmd_RSS_HOME_CALIBRATE_help = ("Calibrate joint endstop offsets at the "
                                   "physical datum pose P_ref")
    def cmd_RSS_HOME_CALIBRATE(self, gcmd):
        # Prerequisite: motors were power-cycled and the platform was placed
        # at the physical datum (挡块) before running this command.
        if not self.homing_enabled:
            raise gcmd.error("rss6: endstop_homing is not enabled")
        # 1) Software pose = P_ref.  Compute theoretical joint angles there.
        rx, ry, rz, rr, rp, rw = self.ref_pose
        ok, ideal_deg = self.solver.motor_angles(
            rr, rp, rw, rx, ry, rz, degrees=True)
        if not ok:
            raise gcmd.error("rss6: P_ref pose is unreachable")
        ideal_rad = [math.radians(a) for a in ideal_deg]
        # 2) Home each joint to its physical endstop.
        zeros = self._home_joints()
        # 3) offset = mechanical_zero - IK(P_ref)
        offsets = [zeros[i] - ideal_rad[i] for i in range(6)]
        # 4) Report values to paste into [rss6].
        gcmd.respond_info(
            "rss6 calibration at P_ref=(%.1f %.1f %.1f %.1f %.1f %.1f)\n"
            "IK(P_ref) angles (deg): %s\n"
            "mechanical zeros (deg): %s\n"
            "--- paste into [rss6] ---\n"
            "calib_valid: True\n"
            "%s" % (
                rx, ry, rz, rr, rp, rw,
                " ".join("%s=%.4f" % (n, a)
                         for n, a in zip(LEG_NAMES, ideal_deg)),
                " ".join("%s=%.4f" % (n, math.degrees(z))
                         for n, z in zip(LEG_NAMES, zeros)),
                "\n".join("calib_offset_%s: %.6f" % (n, o)
                          for n, o in zip(LEG_NAMES, offsets))))

    cmd_RSS_CALC_help = "Solve (without moving) six motor angles for X/Y/Z"
    def cmd_RSS_CALC(self, gcmd):
        pos = self.toolhead.get_position()
        px = gcmd.get_float('X', pos[0])
        py = gcmd.get_float('Y', pos[1])
        pz = gcmd.get_float('Z', pos[2])
        ok, angles = self.solver.motor_angles(
            self.roll, self.pitch, self.yaw, px, py, pz, degrees=True)
        gcmd.respond_info(
            "rss6 calc (%.3f, %.3f, %.3f) reachable=%s: %s" % (
                px, py, pz, ok,
                " ".join("%s=%.3f" % (n, a)
                         for n, a in zip(LEG_NAMES, angles))))


def load_kinematics(toolhead, config):
    return RSS6Kinematics(toolhead, config)
