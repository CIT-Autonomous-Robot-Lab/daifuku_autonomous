# Copyright 2026 Keita Sekiguchi / nop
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
"""駆動・LiDAR の代わりに、指令を積分してオドメトリと 2D スキャンを出す."""

import math
from pathlib import Path
import sys

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

sys.path.insert(0, str(Path(__file__).resolve().parent))
from world import raycast, read_map  # noqa: E402

LASER_FRAME = 'laser'
SCAN_BEAMS = 360
SCAN_RANGE = (0.1, 20.0)


def quaternion_z(yaw: float) -> tuple[float, float]:
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class FakeRobot(Node):
    """差動二輪の運動学だけを持つ機体。真値は /e2e/ground_truth に出す.

    実機の自前ドライバは指令が途切れても最後の指令を保持する (cmd_vel_timeout 60 秒)。
    同じ振る舞いにして、計画側がゼロを送らずに止まったつもりになる不具合を隠さない。
    """

    def __init__(self) -> None:
        super().__init__('e2e_fake_robot')
        map_yaml = self.declare_parameter('map_yaml', '').value
        self._grid = read_map(Path(map_yaml))
        self._x = float(self.declare_parameter('x', 0.0).value)
        self._y = float(self.declare_parameter('y', 0.0).value)
        self._yaw = float(self.declare_parameter('yaw', 0.0).value)
        # odom の原点は起動時の姿勢。map→odom は推定器が決める。
        self._start = (self._x, self._y, self._yaw)
        self._cmd = Twist()
        self._angles = np.linspace(-math.pi, math.pi, SCAN_BEAMS, endpoint=False)

        self.create_subscription(Twist, 'cmd_vel_smooth', self._on_cmd, 10)
        self._odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self._truth_pub = self.create_publisher(Odometry, 'e2e/ground_truth', 10)
        self._scan_pub = self.create_publisher(LaserScan, 'scan_raw', 10)
        self._tf = TransformBroadcaster(self)
        laser = TransformStamped()
        laser.header.stamp = self.get_clock().now().to_msg()
        laser.header.frame_id, laser.child_frame_id = 'base_footprint', LASER_FRAME
        laser.transform.rotation.w = 1.0
        StaticTransformBroadcaster(self).sendTransform(laser)

        self._period = 0.02
        self.create_timer(self._period, self._step)
        self.create_timer(0.1, self._publish_scan)

    def _on_cmd(self, msg: Twist) -> None:
        self._cmd = msg

    def _step(self) -> None:
        v, w = self._cmd.linear.x, self._cmd.angular.z
        self._yaw += w * self._period
        self._x += v * math.cos(self._yaw) * self._period
        self._y += v * math.sin(self._yaw) * self._period
        stamp = self.get_clock().now().to_msg()

        # odom フレームでの姿勢 = 起動姿勢から見た相対姿勢。
        sx, sy, syaw = self._start
        dx, dy = self._x - sx, self._y - sy
        ox = math.cos(-syaw) * dx - math.sin(-syaw) * dy
        oy = math.sin(-syaw) * dx + math.cos(-syaw) * dy
        oyaw = self._yaw - syaw

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
        odom.pose.pose.position.x, odom.pose.pose.position.y = ox, oy
        qz, qw = quaternion_z(oyaw)
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v, w
        self._odom_pub.publish(odom)

        edge = TransformStamped()
        edge.header = odom.header
        edge.child_frame_id = 'base_footprint'
        edge.transform.translation.x, edge.transform.translation.y = ox, oy
        edge.transform.rotation = odom.pose.pose.orientation
        self._tf.sendTransform(edge)

        truth = Odometry()
        truth.header.stamp = stamp
        truth.header.frame_id, truth.child_frame_id = 'map', 'base_footprint'
        truth.pose.pose.position.x, truth.pose.pose.position.y = self._x, self._y
        qz, qw = quaternion_z(self._yaw)
        truth.pose.pose.orientation.z, truth.pose.pose.orientation.w = qz, qw
        truth.twist.twist.linear.x, truth.twist.twist.angular.z = v, w
        self._truth_pub.publish(truth)

    def _publish_scan(self) -> None:
        ranges = raycast(
            self._grid, self._x, self._y, self._angles + self._yaw, SCAN_RANGE[1],
        )
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = LASER_FRAME
        scan.angle_min = float(self._angles[0])
        scan.angle_increment = float(self._angles[1] - self._angles[0])
        scan.angle_max = float(self._angles[-1])
        scan.scan_time = 0.1
        scan.range_min, scan.range_max = SCAN_RANGE
        scan.ranges = [float(r) for r in ranges]
        self._scan_pub.publish(scan)


def main() -> None:
    # rclpy の SIGINT ハンドラはコンテキストを先に閉じ、走行中のタイマーが publish に失敗する。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FakeRobot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
