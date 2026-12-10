# Klipper kinematics for the 6-RSS parallel robot
#
# Ported from CamingG/6-RSS-Robot (2024).  The host side (this file plus
# rss_math.py) performs the inverse kinematics and feeds six revolute
# shoulder joints to the C itersolve helper in chelper/kin_rss6.c.
#
# Klipper's struct coord only carries x/y/z, so:
#   G1 X/Y/Z -> moving-platform translation (mm)
#   roll/pitch/yaw -> platform attitude, set with RSS6_POSE (degrees)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, logging
import stepper, chelper
from . import rss_math

LEG_NAMES = 'abcdef'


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
        ik_mode = gcfg.get('ik_mode', 'original').lower()
        if ik_mode not in ('original', 'geometric'):
            raise gcfg.error("rss6: ik_mode must be original or geometric")
        self.ik_mode = ik_mode

        geometry = {
            'base_radius': base_radius, 'base_height': base_height,
            'base_offset': base_offset, 'base_angles': base_angles,
            'arm_length': arm_length, 'rod_length': rod_length,
            'platform_radius': plat_radius, 'platform_height': plat_height,
            'platform_offset': plat_offset, 'platform_angles': plat_angles,
        }
        self.solver = rss_math.RSS6Solver(geometry, ik_mode=ik_mode)
        self.geometry = geometry

        # Platform attitude (degrees).  XYZ in G1 remains the translation.
        self.roll = gcfg.getfloat('roll', 0.)
        self.pitch = gcfg.getfloat('pitch', 0.)
        self.yaw = gcfg.getfloat('yaw', 0.)

        # Home is a virtual home (no endstops required on the platform).
        self.home_position = tuple(
            gcfg.getfloat('home_' + a, default)
            for a, default in zip('xyz', (0., 0., 300.)))
        self.need_home = True
        self.min_z = gcfg.getfloat('min_z', 150.)
        self.max_z = gcfg.getfloat('max_z', 400., minval=self.min_z)
        self.max_xy = gcfg.getfloat('max_xy', 180., above=0.)
        self.axes_min = toolhead.Coord((-self.max_xy, -self.max_xy, self.min_z))
        self.axes_max = toolhead.Coord((self.max_xy, self.max_xy, self.max_z))
        self._last_pos = list(self.home_position)

        # Setup the six shoulder steppers.  rotation_distance is in radians
        # per motor revolution for these axes (2*pi for a direct drive).
        self.steppers = []
        self.sks = []
        ffi_main, self.ffi_lib = chelper.get_ffi()
        for i, name in enumerate(LEG_NAMES):
            sconfig = config.getsection('stepper_rss6_' + name)
            s = stepper.PrinterStepper(sconfig)
            ax, ay, az = self.solver.A[i]
            s.setup_itersolve(
                'rss6_stepper_alloc', i, 0 if ik_mode == 'original' else 1,
                ax, ay, az, math.radians(plat_angles[i]),
                base_radius, base_height, base_offset, arm_length,
                rod_length, plat_radius, plat_height)
            s.set_trapq(toolhead.get_trapq())
            self.steppers.append(s)
            self.sks.append(s.get_stepper_kinematics())
        self._apply_pose(self.roll, self.pitch, self.yaw)
        self.set_position(self.home_position, "")

        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('RSS6_POSE', self.cmd_RSS6_POSE,
                               desc=self.cmd_RSS6_POSE_help)
        gcode.register_command('RSS6_STATUS', self.cmd_RSS6_STATUS,
                               desc=self.cmd_RSS6_STATUS_help)
        gcode.register_command('RSS6_CALC', self.cmd_RSS6_CALC,
                               desc=self.cmd_RSS6_CALC_help)
        logging.info(
            "rss6: initialized ik_mode=%s pose=(%.3f, %.3f, %.3f) "
            "home=(%.3f, %.3f, %.3f)", ik_mode, self.roll, self.pitch,
            self.yaw, *self.home_position)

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
        # Virtual home: declare the configured pose as home.  Move the
        # platform there manually (or with G1) before homing.
        homing_state.set_axes([0, 1, 2])
        homing_state.set_homed_position(self.home_position)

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
        return {
            'homed_axes': '' if self.need_home else 'xyz',
            'axis_minimum': self.axes_min,
            'axis_maximum': self.axes_max,
            'ik_mode': self.ik_mode,
            'roll': self.roll, 'pitch': self.pitch, 'yaw': self.yaw,
            'motor_angles': self._current_angles(degrees=True),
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
    cmd_RSS6_POSE_help = "Set platform attitude in degrees (RSS6_POSE ROLL= PITCH= YAW=)"
    def cmd_RSS6_POSE(self, gcmd):
        self.toolhead.flush_step_generation()
        roll = gcmd.get_float('ROLL', self.roll)
        pitch = gcmd.get_float('PITCH', self.pitch)
        yaw = gcmd.get_float('YAW', self.yaw)
        self._apply_pose(roll, pitch, yaw)
        gcmd.respond_info(
            "rss6 pose: roll=%.3f pitch=%.3f yaw=%.3f" % (roll, pitch, yaw))

    cmd_RSS6_STATUS_help = "Report 6-RSS attitude, position and motor angles"
    def cmd_RSS6_STATUS(self, gcmd):
        pos = self.toolhead.get_position()
        angles = self._current_angles(degrees=True)
        gcmd.respond_info(
            "rss6: ik_mode=%s pose=(%.3f, %.3f, %.3f)\n"
            "position=(%.3f, %.3f, %.3f) reachable=%s\n"
            "motor angles (deg): %s" % (
                self.ik_mode, self.roll, self.pitch, self.yaw,
                pos[0], pos[1], pos[2], self._reachable(pos),
                " ".join("%s=%.3f" % (n, a)
                         for n, a in zip(LEG_NAMES, angles))))

    cmd_RSS6_CALC_help = "Solve (without moving) six motor angles for X/Y/Z"
    def cmd_RSS6_CALC(self, gcmd):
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
