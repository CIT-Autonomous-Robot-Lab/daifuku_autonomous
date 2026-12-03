#!/usr/bin/env python3
# Copyright 2026 Keita Sekiguchi / nop
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""The ROS-facing lifecycle node of the userspace Raspberry Pi Cat driver.

The contract is the one raspimouse (raspimouse2) offers, so robot_bringup,
the EKF and Nav2 do not care which driver is running:

  subscribe  cmd_vel        geometry_msgs/Twist
  subscribe  leds           raspimouse_msgs/Leds
  subscribe  buzzer         std_msgs/Int16      (data = Hz, 0 = silence)
  publish    odom           nav_msgs/Odometry
  publish    switches       raspimouse_msgs/Switches  (true = pressed)
  publish    odom -> base_footprint TF   (publish_tf, unlike raspimouse)
  publish    motor_power_state  std_msgs/Bool  (latched, unlike raspimouse)
  service    motor_power    std_srvs/SetBool
  lifecycle  configure -> activate, driven by robot_bringup.launch.py

motor_power_state is ours alone: raspimouse takes the SetBool and tells nobody,
so everything that wants to show whether the power is on (joy_teleop's LEDs)
had to mirror its own request and drifted the moment anyone else called the
service.  It is latched (transient local, depth 1) because it changes a few
times an hour and a late subscriber has no other way to ask.  Consumers must
treat it as optional -- with driver:=raspimouse nothing publishes it.

Everything below the node is a Backend (backend.py, pi4.py, pi5.py); this file
never mentions a register, a chip label or a kernel module.

Still not provided: the light sensors.  They hang off the board's SPI ADC
rather than a GPIO line, nothing in this workspace reads /light_sensors, and
polling them at 100 Hz is what wedges rtmouse on the real robot
(docs/usage/troubleshooting.md).

The three peripherals that are provided are optional in a way the motor path
is not: if a line cannot be claimed the node says so and carries on driving.

The motors are geared DC with encoders (26:1, RT-RASPICAT spec) and the control
board closes its own loop around them, so the frequency written to a PWM
channel is a speed command to that board -- not a step clock.  On a Raspberry
Pi Mouse the same interface really is one, and the names kept here (step
frequency, steps_per_revolution, StepClock) are that inheritance rather than a
description of this hardware.  Do not put another PI around it: one lived here
until 2026-08-09, and the +22% it was removing had been measured with
steps_per_revolution still at 570 -- the floor calibration to 447 should
account for that on its own (not yet measured without the trim).

Two deliberate differences from raspimouse:
  * the encoder and the command are counted separately.  On this robot a wheel
    revolution is 1073 encoder counts but 447 command pulses (measured on the
    floor 2026-08-08), so the single number raspimouse uses cannot serve both:
    pulses_per_revolution converts counts to metres, steps_per_revolution
    converts cmd_vel to a frequency.  raspimouse_component.cpp hardcodes 400.0
    on the command side and cannot be corrected by a parameter at all.
  * with the pulse counters live, the published Twist is measured rather than
    commanded.  mid360_ekf.yaml takes vx (and nothing else) from this message,
    so feeding it the command would close a loop on our own output.  The
    counter registers only latch about every 55 ms (see COUNTER_STALE_SEC),
    so the twist is measured across the counter's own updates, not per tick.

An I2C stall cannot wedge the robot the way rtmouse does: the ioctl returns
ETIMEDOUT to us, the counters are read by their own worker, and
repeated failures fall back to integrating cmd_vel until the bus answers
again.  It is not free either -- see docs/setup/raspberry-pi-5.md.
"""

import math
import sys
import threading
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from raspimouse_msgs.msg import Leds, Switches
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.lifecycle import LifecycleNode, LifecycleState, TransitionCallbackReturn
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Int16
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster

from .backend import create_backend, Hardware, LEFT, RIGHT, Wiring
from .odom_worker import OdomWorker

# Index into the GPIO line bundle opened by the backend; the first two are the
# direction lines, so LEFT/RIGHT double as their indices.
MOTOR_ENABLE = 2

SIDE_NAMES = ('left', 'right')

# How far past "max_step_frequency for the whole interval" a pulse delta may
# land before it is treated as noise rather than motion.  Only has to separate
# real travel from the ~2**16 a bad delta carries, so it is deliberately loose.
PLAUSIBLE_DELTA_MARGIN = 4.0

# The control board latches the counter registers about every 55 ms however
# fast they are read (2026-08-20, wheel in the air: reads at 492 Hz advanced
# only every 54.6-56.9 ms, ~42 counts at a time).  A per-tick delta at odom_hz
# is therefore a square wave -- zero, zero, three ticks' worth at once -- so
# velocity is measured across the counter's own updates instead.  The time
# between two updates can only be a multiple of the latch period, but a 50 Hz
# read quantises it to 40/60 ms, which alone puts +-35% on the speed -- so the
# elapsed time is rounded to the nearest multiple of the period (safe while
# the period error stays under half a period over one stale timeout; measured
# jitter is ~2% per period against the ~3 periods the timeout spans).
COUNTER_LATCH_SEC = 0.0548

# A wheel whose counter has not moved for this long counts as stopped (three
# latch periods; one can pass legitimately between updates at low speed).
COUNTER_STALE_SEC = 0.18

# Twist covariance for the measured branch.  One count over one latch period
# quantises a wheel's speed by ~0.01 m/s and the latch timing jitters ~2%;
# vyaw combines both wheels over the tread.  The unmeasured axes carry a large
# variance rather than the 0.0 that robot_localization would read as 1e-6
# ("near perfect") -- that misreading is how the pre-fix wz spikes were able
# to crush the IMU (2026-08-20).
TWIST_VARIANCE_VX = 4.0e-4
TWIST_VARIANCE_VYAW = 2.0e-3
TWIST_VARIANCE_UNMEASURED = 1.0e6


class RaspicatDriver(LifecycleNode):
    """cmd_vel in, odom out, with the hardware hidden behind a backend."""

    def __init__(self):
        super().__init__('raspicat_driver')

        self.declare_parameter('model', 'auto')

        self.declare_parameter('use_pulse_counters', True)
        self.declare_parameter('odometry_scale_left_wheel', 1.0)
        self.declare_parameter('odometry_scale_right_wheel', 1.0)
        self.declare_parameter('wheel_diameter', 0.2)
        self.declare_parameter('wheel_tread', 0.35)
        self.declare_parameter('pulses_per_revolution', 1073.0)
        self.declare_parameter('steps_per_revolution', 447.0)
        self.declare_parameter('odom_hz', 50.0)
        self.declare_parameter('initial_motor_power', False)
        self.declare_parameter('cmd_vel_timeout', 1.0)
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('odom_child_frame_id', 'base_footprint')
        self.declare_parameter('odom_frame_prefix', '')

        self.declare_parameter('min_step_frequency', 5.0)
        self.declare_parameter('max_step_frequency', 10000.0)

        self.declare_parameter('gpiochip_label', '')
        self.declare_parameter('gpiochip_device', '')
        self.declare_parameter('gpio_direction_left', 16)
        self.declare_parameter('gpio_direction_right', 6)
        self.declare_parameter('gpio_motor_enable', 5)
        self.declare_parameter('direction_left_forward_level', 0)
        self.declare_parameter('direction_right_forward_level', 1)

        self.declare_parameter('pwmchip_match', '')
        self.declare_parameter('pwmchip_path', '')
        self.declare_parameter('pwm_channel_left', 0)
        self.declare_parameter('pwm_channel_right', 1)

        self.declare_parameter('use_leds', True)
        self.declare_parameter('use_switches', True)
        self.declare_parameter('use_buzzer', True)
        self.declare_parameter('gpio_leds', [25, 24, 23, 18])
        self.declare_parameter('gpio_switches', [20, 26, 21])
        self.declare_parameter('gpio_buzzer', 19)
        self.declare_parameter('switch_pull_up', True)
        self.declare_parameter('switches_hz', 10.0)
        self.declare_parameter('buzzer_pwm_channel', -1)
        self.declare_parameter('buzzer_max_frequency', 5000.0)

        self.declare_parameter('i2c_bus', '/dev/i2c-1')
        self.declare_parameter('i2c_address_left', 0x10)
        self.declare_parameter('i2c_address_right', 0x11)
        self.declare_parameter('counter_error_limit', 5)
        self.declare_parameter('counter_retry_period', 1.0)

        self.declare_parameter('allow_rtmouse', False)

        self._motor_group = MutuallyExclusiveCallbackGroup()
        # LEDs, buzzer and switches share a group of their own: they must not
        # sit behind a cmd_vel callback, and an odom tick must not sit behind
        # them.
        self._aux_group = MutuallyExclusiveCallbackGroup()

        self._state_lock = threading.Lock()
        # The clocks are written from the cmd_vel callback and, on shutdown and
        # watchdog stops, from other callback groups, so without this two
        # threads can be halfway through the same sysfs channel at once.
        self._motor_lock = threading.Lock()
        self._backend = None
        self._hardware = Hardware()
        self._odom_pub = None
        self._switches_pub = None
        self._motor_power_pub = None
        self._tf_broadcaster = None
        self._odom_worker = OdomWorker(self._publish_odometry)
        self._watchdog_timer = None
        self._switches_timer = None
        self._cmd_vel_sub = None
        self._leds_sub = None
        self._buzzer_sub = None
        self._motor_power_srv = None
        self._forward = [True, True]

        self._reset_state()

    # -- lifecycle ---------------------------------------------------------

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Pick the backend, claim the hardware and create every entity."""
        try:
            wiring = self._load_parameters()
            self._backend = create_backend(self.get_parameter('model').value)
            self._backend.preflight(wiring, self.get_logger())
            self._hardware = self._backend.open_hardware(wiring, self.get_logger())
        except Exception as exc:
            # rclpy swallows an exception here and reports ERROR with no
            # message, so catch it while we still know what happened.
            self.get_logger().error('configure failed: %s' % exc)
            self._hardware.close()
            return TransitionCallbackReturn.FAILURE

        self._reset_state()
        self._arm_directions()

        self._odom_pub = self.create_lifecycle_publisher(Odometry, 'odom', 10)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._cmd_vel_sub = self.create_subscription(
            Twist, 'cmd_vel', self._on_cmd_vel, 10, callback_group=self._motor_group
        )
        self._motor_power_srv = self.create_service(
            SetBool,
            'motor_power',
            self._on_motor_power,
            callback_group=self._motor_group,
        )
        self._leds_sub = self.create_subscription(
            Leds, 'leds', self._on_leds, 10, callback_group=self._aux_group
        )
        self._buzzer_sub = self.create_subscription(
            Int16, 'buzzer', self._on_buzzer, 10, callback_group=self._aux_group
        )
        self._switches_pub = self.create_lifecycle_publisher(Switches, 'switches', 10)
        # Not a lifecycle publisher: the state has to reach the LEDs from
        # on_deactivate and teardown too, and a lifecycle publisher drops
        # exactly those (leaving the last "on" as the newest thing anyone can
        # read).  Latched so a subscriber that comes up later still knows.
        self._motor_power_pub = self.create_publisher(
            Bool,
            'motor_power_state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        # Check four times per timeout so the motors stop within 1.25x of it.
        self._watchdog_timer = self.create_timer(
            min(1.0, self._cmd_vel_timeout / 4.0), self._check_watchdog,
            callback_group=self._motor_group,
        )
        self._watchdog_timer.cancel()
        self._switches_timer = self.create_timer(
            1.0 / max(self._switches_hz, 1.0),
            self._publish_switches,
            callback_group=self._aux_group,
        )
        self._switches_timer.cancel()

        self._set_motor_power(False)
        self.get_logger().info(
            'configured: model=%s (%s) gpiochip=%s pwmchip=%s counters=%s'
            % (self._backend.name, self._backend.soc, self._hardware.gpiochip_path,
               self._hardware.pwmchip_path, 'on' if self._use_pulse_counters else 'off')
        )
        self.get_logger().info(
            'peripherals: leds=%s switches=%s buzzer=%s'
            % ('on' if self._hardware.leds is not None else 'off',
               'on' if self._hardware.switches is not None else 'off',
               self._hardware.buzzer_kind or 'off')
        )
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Start periodic work.  The pose survives from before deactivate."""
        super().on_activate(state)
        self._reset_runtime()
        self._arm_directions()
        self._active = True
        self._watchdog_timer.reset()
        self._switches_timer.reset()
        self._set_motor_power(self._initial_motor_power)
        self._odom_worker.start(self._odom_period, self.executor)
        self.get_logger().info('activated')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Stop the wheels but keep the hardware claimed."""
        self._active = False
        self._stop_motors()
        self._set_motor_power(False)
        # An inactive node publishes no switch states, so leaving the LEDs lit
        # and the buzzer sounding would be reporting something we no longer
        # know.  raspimouse silences its buzzer here for the same reason.
        self._silence_buzzer()
        self._clear_leds()
        for timer in (self._watchdog_timer, self._switches_timer):
            if timer is not None:
                timer.cancel()
        self._odom_worker.stop()
        super().on_deactivate(state)
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Release everything; on_configure builds it again."""
        self.teardown()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Release everything."""
        self.teardown()
        return TransitionCallbackReturn.SUCCESS

    def on_error(self, state: LifecycleState) -> TransitionCallbackReturn:
        """Never leave the wheels turning because a transition failed."""
        self.get_logger().error('error processing; stopping motors')
        self.teardown()
        return TransitionCallbackReturn.SUCCESS

    def teardown(self):
        """Stop the wheels and release every handle.  Safe to call twice."""
        self._active = False
        self._stop_motors()
        self._set_motor_power(False)
        self._silence_buzzer()
        self._clear_leds()
        self._odom_worker.stop()
        self._hardware.close()
        # Entities are recreated by on_configure, so drop them here rather than
        # leaving a second subscription/timer behind after a cleanup+configure.
        for timer in (self._watchdog_timer, self._switches_timer):
            if timer is not None:
                timer.cancel()
                self.destroy_timer(timer)
        self._watchdog_timer = None
        self._switches_timer = None
        for subscription in (self._cmd_vel_sub, self._leds_sub, self._buzzer_sub):
            if subscription is not None:
                self.destroy_subscription(subscription)
        self._cmd_vel_sub = None
        self._leds_sub = None
        self._buzzer_sub = None
        if self._motor_power_srv is not None:
            self.destroy_service(self._motor_power_srv)
            self._motor_power_srv = None
        for publisher in (self._odom_pub, self._switches_pub):
            if publisher is not None:
                self.destroy_lifecycle_publisher(publisher)
        self._odom_pub = None
        self._switches_pub = None
        # Ordinary publisher (see on_configure), so not in the loop above.  It
        # has already carried the "off" from _set_motor_power at the top of
        # this method.
        if self._motor_power_pub is not None:
            self.destroy_publisher(self._motor_power_pub)
            self._motor_power_pub = None
        self._tf_broadcaster = None

    # -- setup -------------------------------------------------------------

    def _load_parameters(self):
        """Read every parameter into attributes and return the Wiring."""
        get = self.get_parameter
        self._use_pulse_counters = get('use_pulse_counters').value
        self._scale = (
            get('odometry_scale_left_wheel').value,
            get('odometry_scale_right_wheel').value,
        )
        self._wheel_diameter = get('wheel_diameter').value
        self._wheel_tread = get('wheel_tread').value
        # Two separate numbers, and on this robot they differ by 2.40: what the
        # encoder counts is not what the control board is commanded in.
        # Crossing them makes the robot travel at the wrong speed while odom
        # reports the commanded one, which nothing but a tape measure can see.
        self._pulses_per_revolution = get('pulses_per_revolution').value
        self._steps_per_revolution = get('steps_per_revolution').value
        odom_hz = get('odom_hz').value
        if not math.isfinite(odom_hz):
            raise ValueError('odom_hz must be finite')
        self._odom_period = 1.0 / max(odom_hz, 1.0)
        # Longest interval still worth integrating cmd_vel over.  Generous
        # against scheduling jitter, well under the ~1 s an I2C adapter takes
        # to give up on a stuck bus.
        self._max_odom_dt = max(5.0 * self._odom_period, 0.2)
        self._initial_motor_power = get('initial_motor_power').value
        self._cmd_vel_timeout = get('cmd_vel_timeout').value
        self._publish_tf = get('publish_tf').value
        self._min_step = get('min_step_frequency').value
        self._max_step = get('max_step_frequency').value
        self._counter_error_limit = get('counter_error_limit').value
        self._counter_retry_period = get('counter_retry_period').value
        self._switches_hz = get('switches_hz').value
        # Every edge costs an ioctl and, in the software buzzer, a spin to the
        # microsecond -- so the ceiling is a CPU budget, not a musical one.
        self._buzzer_max = get('buzzer_max_frequency').value

        prefix = get('odom_frame_prefix').value
        self._odom_frame = get('odom_frame_id').value
        self._base_frame = get('odom_child_frame_id').value
        if prefix:
            self._odom_frame = '%s/%s' % (prefix, self._odom_frame)
            self._base_frame = '%s/%s' % (prefix, self._base_frame)

        if self._wheel_diameter <= 0.0 or self._wheel_tread <= 0.0:
            raise ValueError('wheel_diameter and wheel_tread must be positive')
        if self._pulses_per_revolution <= 0.0:
            raise ValueError('pulses_per_revolution must be positive')
        if self._steps_per_revolution <= 0.0:
            raise ValueError('steps_per_revolution must be positive')
        # The message has a fixed number of fields, so a short list here would
        # otherwise become an IndexError inside a callback.
        if len(get('gpio_leds').value) != 4:
            raise ValueError('gpio_leds must have 4 entries (Leds has led0..led3)')
        if len(get('gpio_switches').value) != 3:
            raise ValueError(
                'gpio_switches must have 3 entries (Switches has switch0..switch2)'
            )

        self._forward_level = (
            get('direction_left_forward_level').value,
            get('direction_right_forward_level').value,
        )

        return Wiring(
            gpiochip_label=get('gpiochip_label').value,
            gpiochip_device=get('gpiochip_device').value,
            gpio_direction=(
                get('gpio_direction_left').value,
                get('gpio_direction_right').value,
            ),
            gpio_motor_enable=get('gpio_motor_enable').value,
            pwmchip_match=get('pwmchip_match').value,
            pwmchip_path=get('pwmchip_path').value,
            pwm_channel=(
                get('pwm_channel_left').value,
                get('pwm_channel_right').value,
            ),
            i2c_bus=get('i2c_bus').value,
            i2c_address=(
                get('i2c_address_left').value,
                get('i2c_address_right').value,
            ),
            use_pulse_counters=self._use_pulse_counters,
            allow_rtmouse=get('allow_rtmouse').value,
            gpio_leds=tuple(get('gpio_leds').value),
            gpio_switches=tuple(get('gpio_switches').value),
            gpio_buzzer=get('gpio_buzzer').value,
            switch_pull_up=get('switch_pull_up').value,
            buzzer_pwm_channel=get('buzzer_pwm_channel').value,
            use_leds=get('use_leds').value,
            use_switches=get('use_switches').value,
            use_buzzer=get('use_buzzer').value,
        )

    def _reset_state(self):
        """Full reset, for configure time only."""
        self._pose = [0.0, 0.0, 0.0]          # x, y, theta
        self._commanded = (0.0, 0.0)          # linear [m/s], angular [rad/s]
        self._reset_runtime()

    def _reset_runtime(self):
        """Reset what must not carry across an inactive period.

        The pose is deliberately kept: a deactivate/activate cycle must not
        teleport the odom frame out from under emcl2.
        """
        self._active = False
        self._motor_power = False
        self._last_cmd_time = time.monotonic()
        self._watchdog_tripped = False
        self._last_odom_time = None
        self._counters_ready = False
        self._counter_errors = 0
        self._counter_retry_at = 0.0
        self._counter_degraded = False
        self._last_raw = [0, 0]
        self._wheel_speed = [0.0, 0.0]        # measured wheel speed [m/s]
        self._wheel_accum = [0.0, 0.0]        # travel since the counter moved [m]
        self._wheel_moved_at = [None, None]   # when it last moved [s]
        self._target_omega = [0.0, 0.0]       # wheel speed asked for [rad/s]
        # What each clock is already doing, so an unchanged command is not
        # rewritten.  None means "unknown", which forces the next write.
        self._last_frequency = [None, None]

    def _arm_directions(self):
        """Drive both direction lines to "forward" and record that we did.

        The lines come up low, but forward is level 0 on the left and 1 on the
        right (rtmouse clears MOTDIR_L and sets MOTDIR_R for a positive
        frequency), so the right line has to be written before _forward can
        claim both wheels are pointing forward.
        """
        self._forward = [True, True]
        if self._hardware.gpio is None:
            return
        self._hardware.gpio.set_value(LEFT, self._forward_level[LEFT])
        self._hardware.gpio.set_value(RIGHT, self._forward_level[RIGHT])

    # -- motor path (motor callback group) ---------------------------------

    def _on_cmd_vel(self, msg):
        linear, angular = msg.linear.x, msg.angular.z
        # Do not let non-finite input turn into maximum frequency when clamped.
        if not (math.isfinite(linear) and math.isfinite(angular)):
            linear = angular = 0.0
        with self._state_lock:
            self._commanded = (linear, angular)
            self._last_cmd_time = time.monotonic()
            self._watchdog_tripped = False
        self._apply_velocity(linear, angular)

    def _apply_velocity(self, linear, angular):
        radius = self._wheel_diameter / 2.0
        with self._state_lock:
            self._target_omega = [
                (linear - angular * self._wheel_tread / 2.0) / radius,
                (linear + angular * self._wheel_tread / 2.0) / radius,
            ]
        self._push_command()

    def _push_command(self):
        """Write the commanded wheel speeds to both clocks.

        The one place the clocks are driven from.  The control board closes its
        own loop around the encoders, so the frequency written here is the
        whole command; nothing reads the counters back into it.
        """
        turns_to_steps = self._steps_per_revolution / (2.0 * math.pi)
        with self._state_lock:
            omega = list(self._target_omega)
        with self._motor_lock:
            self._drive(LEFT, omega[LEFT] * turns_to_steps)
            self._drive(RIGHT, omega[RIGHT] * turns_to_steps)

    def _drive(self, side, frequency):
        """Set one step clock.  Call with the motor lock held."""
        # rtmouse resets anything below MOTOR_UNCONTROLLABLE_FREQ to zero
        # because the driver cannot hold a step that slow.
        if abs(frequency) < self._min_step:
            frequency = 0.0
        frequency = max(-self._max_step, min(self._max_step, frequency))
        # cmd_vel repeats the same value for as long as a speed is held, so
        # most calls ask the clock for what it is already doing.  Rewriting the
        # period for no change is an extra chance to land a write between two
        # edges.
        if frequency == self._last_frequency[side]:
            return
        # A write that does not complete leaves the clock in a state we cannot
        # name, so the cache is only set once the hardware has taken the value.
        self._last_frequency[side] = None

        clock = self._hardware.clocks[side]
        if frequency == 0.0:
            # Stop the clock but leave the direction line alone: pulses already
            # counted and not yet read must keep the sign of the motion that
            # produced them.
            if clock is not None:
                try:
                    clock.stop()
                except OSError as exc:
                    self.get_logger().error('step clock stop failed: %s' % exc)
                    return
            self._last_frequency[side] = 0.0
            return
        forward = frequency > 0.0

        # Direction before clock: a wheel already turning must not meet the
        # next edge with the direction line still on the old level.
        gpio = self._hardware.gpio
        if gpio is not None and forward != self._forward[side]:
            level = self._forward_level[side] if forward else 1 - self._forward_level[side]
            try:
                gpio.set_value(side, level)
            except OSError as exc:
                self.get_logger().error('direction line write failed: %s' % exc)
                return
        # _read_counters signs each delta with this, from the other thread.
        with self._state_lock:
            self._forward[side] = forward

        if clock is not None:
            try:
                clock.set_frequency(abs(frequency))
            except OSError as exc:
                self.get_logger().error('step clock write failed: %s' % exc)
                return
        self._last_frequency[side] = frequency

    def _stop_motors(self):
        # The target has to go with the clocks: anything that pushes the
        # command again would otherwise write back the speed we just stopped.
        with self._state_lock:
            self._commanded = (0.0, 0.0)
            self._target_omega = [0.0, 0.0]
        with self._motor_lock:
            for side in (LEFT, RIGHT):
                clock = self._hardware.clocks[side]
                if clock is not None:
                    try:
                        clock.stop()
                    except OSError as exc:
                        self.get_logger().error('step clock stop failed: %s' % exc)
                        self._last_frequency[side] = None
                        continue
                self._last_frequency[side] = 0.0

    def _set_motor_power(self, enabled: bool) -> bool:
        if self._hardware.gpio is None:
            return False
        try:
            self._hardware.gpio.set_value(MOTOR_ENABLE, 1 if enabled else 0)
        except OSError as exc:
            self.get_logger().error('motor enable write failed: %s' % exc)
            if not enabled:
                self._stop_motors()
            return False
        self._motor_power = bool(enabled)
        if self._motor_power_pub is not None:
            self._motor_power_pub.publish(Bool(data=self._motor_power))
        if enabled:
            with self._state_lock:
                self._last_cmd_time = time.monotonic()
        else:
            self._stop_motors()
        self.get_logger().info('motors %s' % ('on' if enabled else 'off'))
        return True

    def _on_motor_power(
        self, request: SetBool.Request, response: SetBool.Response,
    ) -> SetBool.Response:
        state = 'on' if request.data else 'off'
        response.success = self._set_motor_power(request.data)
        response.message = (
            f'Motors are {state}' if response.success else f'Failed to turn motors {state}'
        )
        return response

    def _check_watchdog(self):
        if not self._motor_power:
            return
        with self._state_lock:
            idle = time.monotonic() - self._last_cmd_time
            tripped = self._watchdog_tripped
        if tripped or idle < self._cmd_vel_timeout:
            return
        with self._state_lock:
            self._watchdog_tripped = True
        self.get_logger().warning('no cmd_vel for %.1f s; stopping motors' % idle)
        self._stop_motors()

    # -- LEDs, buzzer and switches (aux callback group) --------------------

    def _on_leds(self, msg):
        """Light the LEDs the message asks for.  High is lit, as in rtmouse."""
        leds = self._hardware.leds
        if leds is None:
            return
        try:
            leds.set_many((msg.led0, msg.led1, msg.led2, msg.led3))
        except OSError as exc:
            self.get_logger().error(
                'LED write failed: %s' % exc, throttle_duration_sec=5.0
            )

    def _on_buzzer(self, msg):
        """Sound the buzzer at msg.data Hz; 0 (or less) is silence."""
        buzzer = self._hardware.buzzer
        if buzzer is None:
            return
        frequency = float(msg.data)
        if frequency > self._buzzer_max:
            self.get_logger().warning(
                'buzzer asked for %.0f Hz; capped at buzzer_max_frequency (%.0f Hz)'
                % (frequency, self._buzzer_max),
                throttle_duration_sec=5.0,
            )
            frequency = self._buzzer_max
        try:
            if frequency <= 0.0:
                buzzer.stop()
            else:
                buzzer.set_frequency(frequency)
        except OSError as exc:
            self.get_logger().error(
                'buzzer write failed: %s' % exc, throttle_duration_sec=5.0
            )

    def _silence_buzzer(self):
        if self._hardware.buzzer is None:
            return
        try:
            self._hardware.buzzer.stop()
        except OSError as exc:
            self.get_logger().error('buzzer stop failed: %s' % exc)

    def _clear_leds(self):
        if self._hardware.leds is None:
            return
        try:
            self._hardware.leds.set_many((False, False, False, False))
        except OSError as exc:
            self.get_logger().error('LED write failed: %s' % exc)

    def _publish_switches(self):
        """Publish the three push switches.  True is pressed, as raspimouse has it."""
        switches = self._hardware.switches
        if not self._active or self._switches_pub is None or switches is None:
            return
        try:
            levels = switches.read()
        except OSError as exc:
            self.get_logger().error(
                'switch read failed: %s' % exc, throttle_duration_sec=5.0
            )
            return
        message = Switches()
        # The switches pull their line to ground, so a pressed one reads low.
        message.switch0 = levels[0] == 0
        message.switch1 = levels[1] == 0
        message.switch2 = levels[2] == 0
        self._switches_pub.publish(message)

    # -- odometry path (dedicated worker) ---------------------------------

    def _publish_odometry(self):
        if not self._active or self._odom_pub is None:
            return
        now = self.get_clock().now()
        if self._last_odom_time is None:
            self._last_odom_time = now
            return
        dt = (now - self._last_odom_time).nanoseconds / 1e9
        self._last_odom_time = now
        if dt <= 0.0:
            return
        travelled = self._read_counters(dt) if self._use_pulse_counters else None
        if travelled is not None:
            left, right = travelled
            # Same order as raspimouse_component.cpp: heading first, then the
            # step is taken along the new heading.  No clamp is needed on this
            # branch -- a pulse delta is exact however long the interval was.
            delta_theta = math.atan2(right - left, self._wheel_tread)
            advance = (left + right) / 2.0
            self._pose[2] += delta_theta
            self._pose[0] += advance * math.cos(self._pose[2])
            self._pose[1] += advance * math.sin(self._pose[2])
            linear, angular = self._measured_twist(
                travelled, now.nanoseconds / 1e9
            )
        else:
            with self._state_lock:
                linear, angular = self._commanded
            # A timed-out I2C transfer blocks this callback for about a second.
            # Integrating a second-old command in one step would jump the pose
            # by up to a full second of travel, so drop the interval instead.
            if dt > self._max_odom_dt:
                self.get_logger().warning(
                    'odom interval stretched to %.2f s; not integrating cmd_vel over it' % dt
                )
            else:
                self._pose[0] += linear * math.cos(self._pose[2]) * dt
                self._pose[1] += linear * math.sin(self._pose[2]) * dt
                self._pose[2] += angular * dt

        stamp = now.to_msg()
        half = self._pose[2] / 2.0
        qz = math.sin(half)
        qw = math.cos(half)

        message = Odometry()
        message.header.stamp = stamp
        message.header.frame_id = self._odom_frame
        message.child_frame_id = self._base_frame
        message.pose.pose.position.x = self._pose[0]
        message.pose.pose.position.y = self._pose[1]
        message.pose.pose.orientation.z = qz
        message.pose.pose.orientation.w = qw
        message.twist.twist.linear.x = linear
        message.twist.twist.angular.z = angular
        covariance = message.twist.covariance
        covariance[0] = TWIST_VARIANCE_VX
        covariance[35] = TWIST_VARIANCE_VYAW
        for index in (7, 14, 21, 28):  # vy, vz, vroll, vpitch
            covariance[index] = TWIST_VARIANCE_UNMEASURED
        self._odom_pub.publish(message)

        if not self._publish_tf or self._tf_broadcaster is None:
            return
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self._odom_frame
        transform.child_frame_id = self._base_frame
        transform.transform.translation.x = self._pose[0]
        transform.transform.translation.y = self._pose[1]
        transform.transform.rotation.z = qz
        transform.transform.rotation.w = qw
        self._tf_broadcaster.sendTransform(transform)

    def _measured_twist(self, travelled, now_sec):
        """Wheel speeds measured across the counter's own updates.

        The counters advance every ~55 ms however fast they are read (see
        COUNTER_STALE_SEC), so travelled/dt at odom_hz would be a square wave
        spiking to several times the true speed -- and, with the two wheels'
        updates landing in different ticks, a yaw rate of hundreds of degrees
        per second that never happened (2026-08-20; fused into the EKF this
        broke localization outdoors).  Instead each wheel's speed is the
        travel accumulated between two counter updates over the time between
        them.  The pose keeps integrating per tick -- the lumps are exact.
        """
        for side in (LEFT, RIGHT):
            self._wheel_accum[side] += travelled[side]
            moved_at = self._wheel_moved_at[side]
            if travelled[side] != 0.0:
                if moved_at is not None and now_sec > moved_at:
                    # The true span is a multiple of the latch period; the
                    # read tick only quantises it (see COUNTER_LATCH_SEC).
                    periods = max(
                        1, round((now_sec - moved_at) / COUNTER_LATCH_SEC)
                    )
                    self._wheel_speed[side] = (
                        self._wheel_accum[side] / (periods * COUNTER_LATCH_SEC)
                    )
                self._wheel_moved_at[side] = now_sec
                self._wheel_accum[side] = 0.0
            elif moved_at is None or now_sec - moved_at > COUNTER_STALE_SEC:
                self._wheel_speed[side] = 0.0
        linear = (self._wheel_speed[LEFT] + self._wheel_speed[RIGHT]) / 2.0
        angular = (
            self._wheel_speed[RIGHT] - self._wheel_speed[LEFT]
        ) / self._wheel_tread
        return linear, angular

    def _read_counters(self, dt):
        """Distance travelled by each wheel since the last call, in metres.

        Returns None when the counters are unavailable, which tells the caller
        to fall back to integrating cmd_vel for this tick.  `dt` is the length
        of the interval, used only to bound how far a wheel could have gone.
        """
        counters = self._hardware.counters
        if counters[LEFT] is None or counters[RIGHT] is None:
            return None

        if not self._counters_ready:
            if time.monotonic() < self._counter_retry_at:
                return None
            try:
                self._last_raw = [counters[LEFT].read(), counters[RIGHT].read()]
            except OSError:
                self._counter_retry_at = time.monotonic() + self._counter_retry_period
                return None
            self._counters_ready = True
            self._counter_errors = 0
            if self._counter_degraded:
                self._counter_degraded = False
                self.get_logger().info(
                    'pulse counters answered again; odometry back on encoders'
                )
            return None

        try:
            raw = [counters[LEFT].read(), counters[RIGHT].read()]
        except OSError as exc:
            self._counter_errors += 1
            if self._counter_errors >= self._counter_error_limit:
                # Nothing is stuck here -- unlike rtmouse, a failed transfer
                # returns to us and the robot stays drivable.  Drop to the
                # open-loop estimate and keep retrying.
                self._counters_ready = False
                self._counter_degraded = True
                self._counter_retry_at = time.monotonic() + self._counter_retry_period
                self.get_logger().error(
                    'pulse counters failed %d times (%s); integrating cmd_vel instead'
                    % (self._counter_errors, exc)
                )
            return None
        self._counter_errors = 0

        with self._state_lock:
            forward = list(self._forward)

        # Widest delta a wheel could really produce over this interval.  A
        # delta past it is not travel: the counters cannot report a decrease,
        # so anything that looks like one -- a read torn across a carry, or a
        # wheel turned by hand against the direction the sign is borrowed from
        # -- comes back as nearly 2**16, worth about 100 m.  The floor keeps a
        # short interval from making the bound absurdly tight.
        # max_step is in motor steps, the delta is in encoder counts, so the
        # ratio between the two revolutions has to come along.
        counts_per_step = self._pulses_per_revolution / self._steps_per_revolution
        limit = max(
            self._max_step * counts_per_step * dt * PLAUSIBLE_DELTA_MARGIN,
            self._pulses_per_revolution,
        )

        travelled = []
        for side in (LEFT, RIGHT):
            # The counters are 16-bit up-counters that do not know direction,
            # so the wrap is exact modulo 2**16 and the sign comes from the
            # command that produced the pulses.
            delta = (raw[side] - self._last_raw[side]) & 0xFFFF
            if delta > limit:
                # Resync on the value we just read rather than integrating it;
                # the interval's real travel is lost, which is worth far less
                # than the pose.
                self.get_logger().warning(
                    '%s pulse delta %d exceeds the %d possible in %.3f s; '
                    'dropping the interval' % (SIDE_NAMES[side], delta, int(limit), dt),
                    throttle_duration_sec=5.0,
                )
                delta = 0
            if not forward[side]:
                delta = -delta
            revolutions = delta / self._pulses_per_revolution
            travelled.append(revolutions * math.pi * self._wheel_diameter * self._scale[side])
        self._last_raw = raw
        return travelled


def main():
    """Spin the node until it is shut down, then stop the wheels."""
    rclpy.init(args=sys.argv)
    node = RaspicatDriver()
    # The motor, peripherals and lifecycle run independently; odometry uses
    # its own worker so neither I2C nor its periodic dispatch delays cmd_vel.
    executor = MultiThreadedExecutor(num_threads=5)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # Never leave the wheels turning because the process went away.
        try:
            node.teardown()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
