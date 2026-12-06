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

"""Make the raw Mid-360 IMU message usable by robot_localization.

livox_ros_driver2 forwards what the sensor sends and nothing else, so
three things have to happen before the EKF sees it.

  * Covariance.  Every field is left at zero, which REP-145 consumers
    read as "perfectly certain".

  * Gyro bias.  The Mid-360 has a large turn-on bias -- +0.013960 rad/s
    (+0.800 deg/s) on the z axis of this unit, measured over 5001
    samples at rest (2026-08-05).  robot_localization does not estimate
    sensor bias, so whatever is left here goes straight into yaw: that
    figure is 48 deg/min of drift while standing still, which is far
    worse than the wheel odometry it is supposed to improve.  The bias
    is measured from the first still window after startup, so **the
    robot must not be moving when this node comes up**.

  * Units.  Livox reports acceleration in g, not m/s^2 (measured
    |a| = 0.997 at rest).  Nothing consumes it today -- mid360_ekf.yaml
    takes vyaw only -- but a message published as sensor_msgs/Imu is
    read as m/s^2 by everything downstream.

Topics are the relative imu_in / imu_out, remapped by
odom_fusion.launch.py -- the same shape as elevation_filter.py.  imu_in is
**not** the raw /livox/imu: imu_throttle thins its 200 Hz down
first, because rclpy's per-message cost is what makes this node
expensive, not the arithmetic below.  bias_samples assumes that thinned
rate.
"""

import math
from typing import Final

from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu

STANDARD_GRAVITY: Final = 9.80665
IMU_MAX_GAP_NS: Final = 200_000_000  # well above normal throttled IMU spacing
# Average across several ~55 ms counter latches, not the instantaneous wheel twist.
WHEEL_YAW_WINDOW_NS: Final = 200_000_000
WHEEL_YAW_VARIANCE: Final = 2.5e-3  # noisier than the gyro (4e-4 rad²/s²)


class PrepareMid360Imu(Node):

    def __init__(self):
        super().__init__('prepare_mid360_imu')
        gyro_variance = self.declare_parameter('gyro_variance', 4.0e-4).value
        accel_variance = self.declare_parameter('accel_variance', 4.0e-2).value
        self._accel_in_g = self.declare_parameter('accel_in_g', True).value
        self._bias = list(
            self.declare_parameter('gyro_bias', [0.0, 0.0, 0.0]).value
        )
        self._estimating = self.declare_parameter(
            'estimate_gyro_bias', True
        ).value
        self._bias_samples = self.declare_parameter('bias_samples', 100).value
        self._bias_max_sd = self.declare_parameter('bias_max_sd', 0.005).value
        self._bias_max = self.declare_parameter('bias_max', 0.05).value
        self._window = []
        self._rejected = 0

        self._gyro_covariance = [
            gyro_variance, 0.0, 0.0,
            0.0, gyro_variance, 0.0,
            0.0, 0.0, gyro_variance,
        ]
        self._accel_covariance = [
            accel_variance, 0.0, 0.0,
            0.0, accel_variance, 0.0,
            0.0, 0.0, accel_variance,
        ]
        self._publisher = self.create_publisher(Imu, 'imu_out', qos_profile_sensor_data)
        self._subscription = self.create_subscription(
            Imu, 'imu_in', self._callback, qos_profile_sensor_data
        )
        self._last_imu_stamp: int | None = None
        self._wheel_yaw_start: tuple[int, float] | None = None
        self._wheel_yaw_publisher = self.create_publisher(
            TwistWithCovarianceStamped, 'wheel_yaw_out', qos_profile_sensor_data,
        )
        self._wheel_subscription = self.create_subscription(
            Odometry, 'wheel_odom_in', self._on_wheel_odom, qos_profile_sensor_data,
        )

    def _on_wheel_odom(self, message: Odometry) -> None:
        """Feed the EKF wheel yaw rate only while fresh gyroscope data is missing."""
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        q = message.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        start, last_imu = self._wheel_yaw_start, self._last_imu_stamp
        if start is None or stamp < start[0]:
            self._wheel_yaw_start = (stamp, yaw)
            if start is not None and last_imu is not None and last_imu > stamp:
                self._last_imu_stamp = None
            return

        elapsed = stamp - start[0]
        if elapsed < WHEEL_YAW_WINDOW_NS:
            return
        self._wheel_yaw_start = (stamp, yaw)
        if last_imu is not None and stamp - last_imu < IMU_MAX_GAP_NS:
            return

        rate = TwistWithCovarianceStamped()
        rate.header.stamp = message.header.stamp
        rate.header.frame_id = message.child_frame_id
        rate.twist.twist.angular.z = math.remainder(yaw - start[1], math.tau) / (elapsed / 1e9)
        rate.twist.covariance[35] = WHEEL_YAW_VARIANCE
        self._wheel_yaw_publisher.publish(rate)

    def _estimate_bias(self, message):
        """Adopt the mean of one still window as the gyro bias.

        A window is rejected when it is not still, so the node keeps
        looking instead of freezing a wrong offset in.  Both tests are
        needed: the standard deviation alone accepts a *steady* turn
        (its samples are as quiet as a resting sensor), and the mean
        alone rejects nothing while the robot ramps up.

        Only the z axis decides.  Judging on all three rejects a robot
        that is standing perfectly still, because the x axis of this
        sensor is four times noisier than z (sd 0.0054 vs 0.0014 rad/s
        at rest, 2026-08-05) -- and z is the only axis the EKF reads
        (two_d_mode with vyaw alone).  The bias of all three is still
        measured and subtracted; it is the *gate* that looks at z.
        """
        window = self._window
        window.append((
            message.angular_velocity.x,
            message.angular_velocity.y,
            message.angular_velocity.z,
        ))
        if len(window) < self._bias_samples:
            return

        count = len(window)
        means = [sum(s[i] for s in window) / count for i in range(3)]
        deviations = [
            math.sqrt(sum((s[i] - means[i]) ** 2 for s in window) / count)
            for i in range(3)
        ]
        window.clear()

        if deviations[2] > self._bias_max_sd or abs(means[2]) > self._bias_max:
            self._rejected += 1
            # Once per ~10 windows: at 44 Hz and 100 samples that is a
            # line every 23 s, enough to notice without drowning the log.
            if self._rejected % 10 == 1:
                self.get_logger().warning(
                    'prepare_mid360_imu: still moving, so the gyro bias is not '
                    'measured yet (%d windows rejected; the gate is z, limits '
                    'are |mean| <= %.4f and sd <= %.4f rad/s). '
                    'mean=[%+.5f, %+.5f, %+.5f] sd=[%.5f, %.5f, %.5f] rad/s. '
                    'Keep the robot still, or pass the bias in with '
                    'estimate_gyro_bias:=false and gyro_bias:=[x, y, z].'
                    % (self._rejected, self._bias_max, self._bias_max_sd,
                       means[0], means[1], means[2],
                       deviations[0], deviations[1], deviations[2])
                )
            return

        self._bias = means
        self._estimating = False
        self.get_logger().info(
            'prepare_mid360_imu: gyro bias = [%+.6f, %+.6f, %+.6f] rad/s '
            '(z = %+.3f deg/s = %.1f deg/min of yaw if left in), '
            'measured over %d samples at rest'
            % (means[0], means[1], means[2],
               math.degrees(means[2]), math.degrees(means[2]) * 60.0, count)
        )

    def _callback(self, message: Imu) -> None:
        self._last_imu_stamp = Time.from_msg(message.header.stamp).nanoseconds
        if self._estimating:
            self._estimate_bias(message)

        message.angular_velocity.x -= self._bias[0]
        message.angular_velocity.y -= self._bias[1]
        message.angular_velocity.z -= self._bias[2]

        if self._accel_in_g:
            message.linear_acceleration.x *= STANDARD_GRAVITY
            message.linear_acceleration.y *= STANDARD_GRAVITY
            message.linear_acceleration.z *= STANDARD_GRAVITY

        # Mid-360 supplies acceleration and angular velocity, not a fused
        # orientation. REP-145 uses -1 in element zero for unavailable data.
        message.orientation_covariance = [-1.0, 0.0, 0.0,
                                          0.0, 0.0, 0.0,
                                          0.0, 0.0, 0.0]
        message.angular_velocity_covariance = self._gyro_covariance
        message.linear_acceleration_covariance = self._accel_covariance
        self._publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = PrepareMid360Imu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
