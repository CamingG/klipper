# Joint-space independent homing helper for the 6-RSS kinematics.
#
# The 6-RSS has six independent revolute joints.  Cartesian XYZ homing via
# home_rails() cannot work: at fixed attitude all six joint angles are equal,
# so six switches spread over -1.5..-10.8 degrees can never all trigger.
# This helper temporarily re-allocates each stepper as an independent
# cartesian axis (radians) so it can search toward its own endstop alone.
# Klipper's standard homing.manual_home() drives the search (with retract and
# second slow pass) and records the exact trigger position.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, logging
import chelper

LEG_NAMES = 'abcdef'


def calc_move_time(dist, speed, accel):
    """Trapezoid timing for a single axis (same as extras.force_move)."""
    axis_r = 1.
    if dist < 0.:
        axis_r = -1.
        dist = -dist
    if not accel or not dist:
        return axis_r, 0., dist / speed, speed
    max_cruise_v2 = dist * accel
    if max_cruise_v2 < speed ** 2:
        speed = math.sqrt(max_cruise_v2)
    accel_t = speed / accel
    accel_decel_d = accel_t * speed
    cruise_t = (dist - accel_decel_d) / speed
    return axis_r, accel_t, cruise_t, speed


class RSS6JointAxis:
    """Wrap one existing rss6 stepper as a standalone homable linear axis.

    Implements the minimal "toolhead-like" interface HomingMove needs (the
    same set manual_stepper.py exposes), while reusing the real stepper and
    its endstop rail.  Position unit is radians because rotation_distance on
    the rss6 steppers is 2*pi.
    """
    def __init__(self, printer, sconfig, stepper, rail, endstop, motion_queuing):
        self.printer = printer
        self.sconfig = sconfig
        self.stepper = stepper
        self.rail = rail
        self.endstop = endstop  # (mcu_endstop, name) or None
        self.motion_queuing = motion_queuing
        self.trapq_append = motion_queuing.lookup_trapq_append()
        self.homing_accel = 0.
        self.next_cmd_time = 0.
        self.commanded_pos = 0.
        self.active = False
        self.saved_sk = None
        self.saved_trapq = None
        self.legacy_trapq = None
        self._alloc_legacy()

    def _alloc_legacy(self):
        # A cartesian (single axis) stepper kinematic - same as ForceMove.
        ffi_main, ffi_lib = chelper.get_ffi()
        self.cart_sk = ffi_main.gc(
            ffi_lib.cartesian_stepper_alloc(1., 0., 0.), ffi_lib.free)
        self.legacy_trapq = self.motion_queuing.allocate_trapq()

    def enter(self):
        """Switch the physical stepper into independent cartesian mode."""
        s = self.stepper
        self.toolhead = self.printer.lookup_object('toolhead')
        self.toolhead.flush_step_generation()
        self.saved_sk = s.get_stepper_kinematics()
        self.saved_trapq = s.get_trapq()
        # Current joint angle in radians is the cartesian X coordinate.
        self.commanded_pos = s.get_commanded_position()
        s.set_stepper_kinematics(self.cart_sk)
        s.set_trapq(self.legacy_trapq)
        s.set_position([self.commanded_pos, 0., 0.])
        self.next_cmd_time = self.toolhead.get_last_move_time()
        self.active = True

    def leave(self):
        """Restore the rss6 itersolve and main trapq after homing."""
        if not self.active:
            return
        s = self.stepper
        self.toolhead.flush_step_generation()
        s.set_stepper_kinematics(self.saved_sk)
        s.set_trapq(self.saved_trapq)
        # Re-seat the commanded joint angle so IK stays consistent.
        s.set_position([self.commanded_pos, 0., 0.])
        self.active = False

    # ---- helpers for HomingMove -----------------------------------------
    def sync_print_time(self):
        toolhead = self.toolhead
        print_time = toolhead.get_last_move_time()
        if self.next_cmd_time > print_time:
            toolhead.dwell(self.next_cmd_time - print_time)
        else:
            self.next_cmd_time = print_time

    def _submit_move(self, movetime, movepos, speed, accel):
        cp = self.commanded_pos
        dist = movepos - cp
        axis_r, accel_t, cruise_t, cruise_v = calc_move_time(
            dist, speed, accel)
        self.trapq_append(self.legacy_trapq, movetime,
                          accel_t, cruise_t, accel_t,
                          cp, 0., 0., axis_r, 0., 0.,
                          0., cruise_v, accel)
        self.commanded_pos = movepos
        return movetime + accel_t + cruise_t + accel_t

    # ---- "toolhead" interface for homing.manual_home --------------------
    def flush_step_generation(self):
        self.toolhead.flush_step_generation()

    def get_position(self):
        return [self.commanded_pos, 0., 0., 0.]

    def set_position(self, newpos, homing_axes=""):
        self.commanded_pos = newpos[0]
        self.stepper.set_position([self.commanded_pos, 0., 0.])

    def get_last_move_time(self):
        self.sync_print_time()
        return self.next_cmd_time

    def dwell(self, delay):
        self.next_cmd_time += max(0., delay)

    def drip_move(self, newpos, speed, drip_completion):
        self.sync_print_time()
        start_time = self.next_cmd_time
        end_time = self._submit_move(start_time, newpos[0], speed,
                                     self.homing_accel)
        self.motion_queuing.drip_update_time(start_time, end_time,
                                             drip_completion)
        self.motion_queuing.wipe_trapq(self.legacy_trapq)

    def get_kinematics(self):
        return self

    def get_steppers(self):
        return [self.stepper]

    def calc_position(self, stepper_positions):
        return [stepper_positions[self.stepper.get_name()], 0., 0.]

    # ---- public homing operation ----------------------------------------
    def do_homing_move(self, movepos, speed, accel):
        """Home toward movepos (radians).  Returns trigger position (radians)."""
        if self.endstop is None:
            raise self.printer.command_error("rss6: no endstop for this joint")
        self.homing_accel = accel
        phoming = self.printer.lookup_object('homing')
        epos = phoming.manual_home(
            self, [self.endstop], [movepos, 0., 0., 0.], speed,
            False, True, True)
        self.sync_print_time()
        return epos[0]
