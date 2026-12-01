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

"""Mid-360 の角速度が途切れても、実 EKF が車輪と IMU で追跡を続けることを確認する."""

import math
from pathlib import Path
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.node import Node as RosNode
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


@pytest.mark.launch_test
def generate_test_description() -> LaunchDescription:
    fusion = Path(get_package_share_directory('daifuku_robot')) / 'launch'
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '78'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--frame-id', 'base_footprint', '--child-frame-id', 'livox_frame']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(fusion / 'odom_fusion.launch.py')),
            launch_arguments={'use_mid360_imu': 'true'}.items(),
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMid360Recovery(unittest.TestCase):

    def test_odom_preserves_heading_and_tracks_when_imu_returns(self) -> None:
        rclpy.init()
        node = RosNode('mid360_recovery_test')
        imu_pub = node.create_publisher(Imu, '/livox/imu', qos_profile_sensor_data)
        wheel_pub = node.create_publisher(Odometry, '/wheel/odom', 10)
        odometry: list[Odometry] = []
        node.create_subscription(Odometry, '/odom', odometry.append, qos_profile_sensor_data)
        imu_rate: float | None = 0.33
        wheel_rate = 0.0
        wheel_yaw = math.pi - 0.04
        last_wheel_time = time.monotonic()

        def publish() -> None:
            nonlocal wheel_yaw, last_wheel_time
            now = time.monotonic()
            wheel_yaw += wheel_rate * (now - last_wheel_time)
            last_wheel_time = now
            stamp = node.get_clock().now().to_msg()
            wheel = Odometry()
            wheel.header.frame_id = 'odom'
            wheel.header.stamp = stamp
            wheel.child_frame_id = 'base_footprint'
            wheel.pose.pose.orientation.z = math.sin(wheel_yaw / 2)
            wheel.pose.pose.orientation.w = math.cos(wheel_yaw / 2)
            wheel.twist.covariance[0] = 0.001
            # The raw twist is not an oracle for yaw; only the wheel pose integrates the turn.
            wheel.twist.twist.angular.z = -3.0
            wheel_pub.publish(wheel)
            if imu_rate is not None:
                imu = Imu()
                imu.header.stamp = stamp
                imu.header.frame_id = 'livox_frame'
                imu.angular_velocity.z = imu_rate
                imu.linear_acceleration.z = 1.0
                imu_pub.publish(imu)

        def turn_in_odom(message: Odometry) -> float:
            q = message.pose.pose.orientation
            return 2 * math.atan2(q.z, q.w)

        def drive_for(seconds: float) -> None:
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.01)

        try:
            node.create_timer(0.02, publish)
            deadline = time.monotonic() + 10.0
            while not odometry or abs(odometry[-1].twist.twist.angular.z - 0.33) > 0.03:
                self.assertLess(time.monotonic(), deadline, 'EKF did not fuse the initial IMU')
                rclpy.spin_once(node, timeout_sec=0.01)
            before = turn_in_odom(odometry[-1])

            # Stop only the IMU input. The stationary wheels continue producing odometry.
            imu_rate = None
            odometry.clear()
            drive_for(4.0)
            self.assertTrue(odometry, 'wheel odometry stopped reaching the EKF')
            after_gap = turn_in_odom(odometry[-1])
            gap_error = math.remainder(after_gap - before, math.tau)

            # The fallback must also track a real wheel turn, including across +pi.
            wheel_rate = 0.5
            drive_for(2.0)
            before_return = turn_in_odom(odometry[-1])
            wheel_turn = math.remainder(before_return - after_gap, math.tau)

            # Once new IMU samples arrive, they must override even inconsistent wheel yaw.
            wheel_rate = 0.0
            imu_rate = -0.4
            odometry.clear()
            drive_for(1.0)
            self.assertTrue(odometry, 'odometry did not resume after the IMU returned')
            resumed = math.remainder(turn_in_odom(odometry[-1]) - before_return, math.tau)
            self.assertAlmostEqual(odometry[-1].twist.twist.angular.z, -0.4, delta=0.05)
            self.assertAlmostEqual(resumed, -0.4, delta=0.15, msg='yaw jumped on IMU return')
            self.assertLess(abs(gap_error), 0.2, f'phantom yaw during gap: {gap_error:.3f} rad')
            self.assertAlmostEqual(wheel_turn, 1.0, delta=0.2, msg='wheel turn lost during gap')
        finally:
            node.destroy_node()
            rclpy.shutdown()
