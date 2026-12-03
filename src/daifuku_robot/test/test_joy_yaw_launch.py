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

from collections.abc import Callable
import math
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
import launch_testing.actions
from nav_msgs.msg import Odometry
import rclpy
from sensor_msgs.msg import Imu, Joy


def generate_test_description() -> LaunchDescription:
    params = get_package_share_directory('daifuku_config') + '/robot/robot/joy_teleop.yaml'
    return LaunchDescription([
        Node(
            package='daifuku_robot', executable='joy_teleop.py',
            parameters=[params, {'start_enabled': True, 'buzzer': False, 'leds': False}],
            namespace='yaw_test',
            remappings=[('/odom', '/yaw_test/odom'), ('/imu/mid360', '/yaw_test/imu')],
        ),
        launch_testing.actions.ReadyToTest(),
    ])


class YawRig:
    """Send independent odom and gyro observations to the running teleop node."""

    def __init__(self) -> None:
        self.node = rclpy.create_node('yaw_test_inputs')
        self.joy_pub = self.node.create_publisher(Joy, '/yaw_test/joy', 10)
        self.odom_pub = self.node.create_publisher(Odometry, '/yaw_test/odom', 10)
        self.imu_pub = self.node.create_publisher(Imu, '/yaw_test/imu', 10)
        self.node.create_subscription(Twist, '/yaw_test/cmd_vel_teleop', self.on_cmd, 10)
        self.command: Twist | None = None
        self.joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        self.yaw = math.pi - 0.04
        self.yaw_goal: float | None = None
        self.rate = 0.0
        self.send_imu = True
        self.send_odom = True
        self.last_time = time.monotonic()
        self.node.create_timer(0.02, self.publish_inputs)

    def on_cmd(self, msg: Twist) -> None:
        self.command = msg

    def wait_for_subscribers(self) -> None:
        deadline = time.monotonic() + 5.0
        inputs = (self.joy_pub, self.odom_pub, self.imu_pub)
        while not all(publisher.get_subscription_count() for publisher in inputs):
            if time.monotonic() >= deadline:
                missing = [p.topic_name for p in inputs if not p.get_subscription_count()]
                raise AssertionError(f'teleop subscribers not discovered: {missing}')
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def publish_inputs(self) -> None:
        now = time.monotonic()
        step = self.rate * (now - self.last_time)
        goal = self.yaw_goal
        if goal is not None and abs(math.remainder(goal - self.yaw, math.tau)) <= abs(step):
            self.yaw = goal
            self.rate = 0.0
            self.yaw_goal = None
        else:
            self.yaw = math.remainder(self.yaw + step, math.tau)
        self.last_time = now
        stamp = self.node.get_clock().now().to_msg()
        self.joy_pub.publish(self.joy)
        if self.send_odom:
            odom = Odometry()
            odom.header.stamp = stamp
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.orientation.z = math.sin(self.yaw / 2)
            odom.pose.pose.orientation.w = math.cos(self.yaw / 2)
            self.odom_pub.publish(odom)
        if self.send_imu:
            imu = Imu()
            imu.header.stamp = stamp
            imu.angular_velocity.z = self.rate
            imu.angular_velocity_covariance[8] = 0.0004
            self.imu_pub.publish(imu)

    def expect(self, predicate: Callable[[Twist], bool], label: str) -> None:
        consecutive = 0
        deadline = time.monotonic() + 3.0
        last_command: tuple[float, float] | None = None
        while time.monotonic() < deadline:
            self.command = None
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.command is not None:
                last_command = (self.command.linear.x, self.command.angular.z)
                consecutive = consecutive + 1 if predicate(self.command) else 0
                if consecutive == 3:
                    return
        raise AssertionError(f'teleop did not reach {label}; last (vx, wz): {last_command}')


class TestJoyYaw(unittest.TestCase):

    @classmethod
    def setUpClass(cls) -> None:
        # 起動した teleop と同じ寿命で DDS の接続を維持する。
        rclpy.init()
        cls.addClassCleanup(rclpy.shutdown)
        cls.rig = YawRig()
        cls.addClassCleanup(cls.rig.node.destroy_node)
        cls.rig.wait_for_subscribers()

    def setUp(self) -> None:
        self.rig.joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        self.rig.rate = 0.0
        self.rig.yaw_goal = None
        self.rig.send_imu = True
        self.rig.send_odom = True
        self.rig.expect(
            lambda cmd: cmd.linear.x == 0.0 and cmd.angular.z == 0.0,
            '入力を中立に戻したときの停止',
        )

    def test_turn_tracking_and_zero_on_release(self) -> None:
        self.rig.rate = 0.25
        self.rig.joy.axes[2] = 0.3625  # 目標 0.6 rad/s
        self.rig.expect(lambda cmd: 0.68 < cmd.angular.z <= 0.721, '補正した正方向の旋回')
        self.rig.joy.axes[2] = 0.0
        self.rig.expect(lambda cmd: cmd.angular.z == 0.0, 'スティック解放後の旋回ゼロ')
        self.rig.send_odom = False
        self.rig.joy.axes[2] = 0.3625
        self.rig.expect(lambda cmd: abs(cmd.angular.z - 0.6) < 1e-6, 'odom 欠測時の手動旋回')

    def test_dpad_heading_hold_stops_correcting_on_imu_loss(self) -> None:
        self.rig.joy.buttons[11] = 1
        self.rig.rate = 0.25
        self.rig.expect(
            lambda cmd: abs(cmd.linear.x - 0.8) < 1e-6 and -0.121 <= cmd.angular.z < -0.08,
            '十字キー走行中の向き保持',
        )
        self.rig.send_imu = False
        self.rig.expect(
            lambda cmd: abs(cmd.linear.x - 0.8) < 1e-6 and cmd.angular.z == 0.0,
            'odom が続いていても IMU が途切れたら従来の手動走行',
        )
        self.rig.send_imu = True
        self.rig.rate = -0.25
        self.rig.expect(lambda cmd: 0.08 < cmd.angular.z <= 0.121, 'IMU 復帰後の向き保持')
        self.rig.joy.buttons[12] = 1
        self.rig.expect(
            lambda cmd: cmd.linear.x == 0.0 and cmd.angular.z == 0.0,
            '十字キー上下同時の停止',
        )

    def test_dpad_heading_hold_retains_reference_through_saturation(self) -> None:
        self.rig.joy.buttons[11] = 1
        self.rig.expect(
            lambda cmd: abs(cmd.linear.x - 0.8) < 1e-6 and cmd.angular.z == 0.0,
            '十字キー走行と初期方位での旋回ゼロ',
        )
        initial_yaw = self.rig.yaw
        self.rig.yaw_goal = math.remainder(initial_yaw + 0.2, math.tau)
        self.rig.rate = 0.5
        self.rig.expect(
            lambda cmd: self.rig.yaw_goal is None and abs(cmd.angular.z + 0.08) < 1e-6,
            '方位ずれ 0.2 rad に対して -0.08 rad/s で補正する',
        )
        self.rig.yaw_goal = math.remainder(initial_yaw + 0.5, math.tau)
        self.rig.rate = 0.5
        self.rig.expect(
            lambda cmd: self.rig.yaw_goal is None and abs(cmd.angular.z + 0.12) < 1e-6,
            '方位ずれ 0.5 rad で補正が上限に達する',
        )
        self.rig.yaw_goal = initial_yaw
        self.rig.rate = -0.5
        self.rig.expect(
            lambda cmd: self.rig.yaw_goal is None and abs(cmd.angular.z) < 1e-6,
            '十字キーを離さず元の方位に戻ったときの旋回ゼロ',
        )
