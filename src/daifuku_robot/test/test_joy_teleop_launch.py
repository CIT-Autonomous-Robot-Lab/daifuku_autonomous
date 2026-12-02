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

import math
import os
import signal
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
import launch_testing.util
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Joy
from std_msgs.msg import Empty, Int16


@pytest.mark.launch_test
def generate_test_description() -> tuple[LaunchDescription, dict[str, Node]]:
    params = get_package_share_directory('daifuku_config') + '/robot/robot/joy_teleop.yaml'
    teleop = Node(
        package='daifuku_robot', executable='joy_teleop.py',
        parameters=[params, {'hold_seconds': 0.15, 'leds': False}],
        remappings=[
            ('joy', '/dpad_test/joy'), ('cmd_vel_teleop', '/dpad_test/cmd_vel'),
            ('buzzer', '/dpad_test/buzzer'), ('motor_power', '/dpad_test/motor_power'),
            ('stop_zone/stopped', '/dpad_test/zone_stopped'),
            ('/imu/mid360', '/dpad_test/imu'), ('/odom', '/dpad_test/odom'),
        ],
    )
    return LaunchDescription([
        teleop,
        launch_testing.util.KeepAliveProc(),
        launch_testing.actions.ReadyToTest(),
    ]), {'teleop': teleop}


class TestJoyTeleop(unittest.TestCase):

    def test_teleop_speed_with_sticks_boost_and_dpad(self, teleop: Node) -> None:
        rclpy.init()
        node = rclpy.create_node('dpad_test')
        publisher = node.create_publisher(Joy, '/dpad_test/joy', 10)
        imu = node.create_publisher(Imu, '/dpad_test/imu', qos_profile_sensor_data)
        odom = node.create_publisher(Odometry, '/dpad_test/odom', qos_profile_sensor_data)
        stopped = node.create_publisher(Empty, '/dpad_test/zone_stopped', 10)
        received: list[Twist] = []
        node.create_subscription(Twist, '/dpad_test/cmd_vel', received.append, 10)
        tones: list[int] = []
        node.create_subscription(
            Int16, '/dpad_test/buzzer', lambda msg: tones.append(msg.data), 10,
        )
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        timer = node.create_timer(0.05, lambda: publisher.publish(joy))

        def wait_for_yaw_subscriptions(expected: int) -> None:
            deadline = time.monotonic() + 3.0
            while time.monotonic() < deadline:
                counts = (imu.get_subscription_count(), odom.get_subscription_count())
                if counts == (expected, expected):
                    return
                rclpy.spin_once(node, timeout_sec=0.05)
            pytest.fail(f'IMU/odom subscribers: expected {expected} each, got {counts}')

        def wait_for_tune(expected: list[int]) -> None:
            deadline = time.monotonic() + 3.0
            while len(tones) < len(expected) and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            assert tones == expected
            tones.clear()

        def wait_for_velocity(expected: tuple[float, float], *, samples: int = 3) -> None:
            received.clear()
            deadline = time.monotonic() + 3.0
            consecutive = 0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
                if received:
                    last = received.pop()
                    actual = (last.linear.x, last.angular.z)
                    if all(math.isclose(a, b, abs_tol=1e-6) for a, b in zip(actual, expected)):
                        consecutive += 1
                        if consecutive == samples:
                            return
                    else:
                        consecutive = 0
            pytest.fail(f'velocity did not settle at {expected}')

        try:
            joy.buttons[6] = 1  # START
            wait_for_velocity((0.0, 0.0))
            joy.buttons[6] = 0
            wait_for_tune([1397, 1976, 0])
            wait_for_yaw_subscriptions(1)
            assert stopped.get_subscription_count() == 1
            stopped.publish(Empty())
            wait_for_tune([1568, 0, 1568, 0])
            joy.buttons[4] = 1  # BACK。モータ電源サービスがないので拒否音が鳴る。
            wait_for_tune([1175, 0, 1175, 0])  # 無音になったあとも次の旋律が鳴る
            joy.buttons[4] = 0
            joy.axes[0] = 0.1500005  # 不感帯をわずかに超える
            wait_for_velocity((0.0, 0.4))
            joy.axes[0], joy.axes[1], joy.axes[2] = -1.0, -1.0, 1.0
            wait_for_velocity((-0.8, -1.2))  # 右スティック優先、後退時に旋回反転
            joy.axes[5] = -0.5  # RT を半分引く
            wait_for_velocity((-1.0, -1.2))
            joy.buttons[10] = 1  # RB
            wait_for_velocity((-1.2, -1.2))  # RT と加算しない
            joy.buttons[10] = 0
            joy.axes[1], joy.axes[5] = 1.0, -1.0  # 前進、RT を全引き
            wait_for_velocity((1.2, 1.2))

            joy.axes[5] = 0.0
            joy.buttons[11] = 1  # 上
            wait_for_velocity((0.8, 1.2))  # 右スティックで旋回
            joy.axes[5] = -0.5
            wait_for_velocity((1.0, 1.2))  # 十字キーでも RT は引き量に比例
            joy.buttons[10] = 1
            wait_for_velocity((1.2, 1.2))  # 十字キーでも RB と RT は加算しない
            joy.buttons[10], joy.axes[5] = 0, 0.0
            joy.axes[2] = 0.0
            wait_for_velocity((0.8, -1.2))  # 右を離すと左スティックで旋回
            joy.buttons[12] = 1  # 上下同時
            wait_for_velocity((0.0, 0.0))
            joy.buttons[11] = 0  # 下だけ
            wait_for_velocity((-0.5, 1.2))  # 左スティックの旋回を反転
            joy.buttons[10] = 1
            wait_for_velocity((-0.75, 1.2))  # RB 単独で後退の通常速度にも同じ倍率
            joy.buttons[10] = 0

            joy.axes = [0.0] * 6
            joy.buttons[12], joy.buttons[13] = 0, 1  # 下を離し、左だけ
            wait_for_velocity((0.0, 0.0))
            joy.buttons[11] = 1
            wait_for_velocity((0.8, 0.0))

            joy.buttons[6] = 1
            wait_for_tune([1976, 1397, 0])
            joy.buttons[6] = 0
            wait_for_velocity((0.0, 0.0))
            wait_for_yaw_subscriptions(0)
            joy.buttons[6] = 1
            wait_for_tune([1397, 1976, 0])
            joy.buttons[6] = 0
            wait_for_yaw_subscriptions(1)
            wait_for_velocity((0.8, 0.0))

            timer.cancel()  # /joy の受信断でも停止する
            wait_for_velocity((0.0, 0.0))

            timer.reset()
            wait_for_velocity((0.8, 0.0))
            os.kill(teleop.process_details['pid'], signal.SIGINT)
            wait_for_velocity((0.0, 0.0), samples=1)  # 終了時に一度だけ出す停止指令
        finally:
            node.destroy_node()
            rclpy.shutdown()
