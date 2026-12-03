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
"""Gazebo の /odom から、偽ロボットと同じ /e2e/ground_truth を作る.

usim の差動二輪は world から測った姿勢を、置いた位置を原点とする odom で出す。
置いた姿勢を足して地図座標の真値にする。推定器はこの真値を見ない。
"""

import math
import signal

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions


class GazeboBridge(Node):

    def __init__(self) -> None:
        super().__init__('e2e_gazebo_bridge')
        self._start = tuple(float(self.declare_parameter(name, 0.0).value)
                            for name in ('x', 'y', 'yaw'))
        self._truth_pub = self.create_publisher(Odometry, 'e2e/ground_truth', 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)

    def _on_odom(self, msg: Odometry) -> None:
        sx, sy, syaw = self._start
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        oyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        yaw = syaw + oyaw
        truth = Odometry()
        truth.header = msg.header
        truth.header.frame_id, truth.child_frame_id = 'map', 'base_footprint'
        truth.pose.pose.position.x = sx + math.cos(syaw) * p.x - math.sin(syaw) * p.y
        truth.pose.pose.position.y = sy + math.sin(syaw) * p.x + math.cos(syaw) * p.y
        truth.pose.pose.orientation.z = math.sin(yaw / 2.0)
        truth.pose.pose.orientation.w = math.cos(yaw / 2.0)
        truth.twist = msg.twist
        self._truth_pub.publish(truth)


def main() -> None:
    stopping = False

    def request_stop(_signum, _frame) -> None:
        nonlocal stopping
        stopping = True

    # Python の既定 SIGINT は、rclpy がメッセージを変換している途中にも例外を送る。
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, request_stop)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = GazeboBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not stopping:
            executor.spin_once(timeout_sec=0.1)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
