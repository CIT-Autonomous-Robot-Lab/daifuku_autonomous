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

from collections import deque
import math
from pathlib import Path
import random
import sys
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

import barrier

sys.path.insert(0, str(Path(__file__).resolve().parent))
from world import raycast, read_map  # noqa: E402

LASER_FRAME = 'laser'
SCAN_BEAMS = 360
SCAN_RANGE = (0.1, 20.0)
# 走行中にパラメータで切り替える故障。既定値は故障なし。
FAULTS = {
    'fault_scan_drop': False,  # /scan_raw を止める (LiDAR の途絶)
    'fault_scan_drop_ratio': 0.0,  # この割合のスキャンを落とす (通信の取りこぼし)
    'fault_scan_age': 0.0,  # [s] スキャンの stamp を古くする (センサの遅延)
    'fault_scan_jitter': 0.0,  # [s] 取得済みスキャンを配信まで最大この時間だけ保留する
    'fault_odom_drop': False,  # /odom と odom→base_footprint を止める
    'fault_truth_drop': False,  # 判定に使う独立した真値だけを止める
    'fault_barrier': False,  # 開閉できる通路閉塞。地図には描かない
    'fault_cmd_delay': 0.0,  # [s] 指令が車輪に効くまでの遅れ (モータドライバの応答遅れ)
    'fault_odom_scale': 1.0,  # オドメトリの移動量の倍率 (車輪の滑り・径の誤差)
    'scan_obstacle': [0.0, 0.0, 0.0],  # 地図に無い円柱 (x, y, 半径) [m]
    # 設定した瞬間に真の姿勢を (dx, dy, dyaw) だけ動かす。オドメトリには現れない (誘拐)
    'fault_shift': [0.0, 0.0, 0.0],
}


def quaternion_z(yaw: float) -> tuple[float, float]:
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class FakeRobot(Node):
    """差動二輪の運動学だけを持つ機体。真値は /e2e/ground_truth に出す.

    実機の自前ドライバは指令が途切れても最後の指令を保持する (cmd_vel_timeout まで)。
    同じ振る舞いにして、計画側がゼロを送らずに止まったつもりになる不具合を隠さない。
    指令は実機と同じく twist_mux の出力 /cmd_vel_mux から受ける。
    猶予はテストが raspicat_driver.yaml の値を cmd_vel_timeout で渡す。
    """

    def __init__(self) -> None:
        super().__init__('e2e_fake_robot')
        map_yaml = self.declare_parameter('map_yaml', '').value
        self._grid = read_map(Path(map_yaml))
        self._x = float(self.declare_parameter('x', 0.0).value)
        self._y = float(self.declare_parameter('y', 0.0).value)
        self._yaw = float(self.declare_parameter('yaw', 0.0).value)
        # 車輪に効いている指令と、遅れて効くのを待つ指令 (受信時刻, 指令)。
        self._cmd = Twist()
        self._pending: deque[tuple[float, Twist]] = deque()
        self._cmd_vel_timeout = float(self.declare_parameter('cmd_vel_timeout', 1.0).value)
        self._last_received = time.monotonic()
        # odom での姿勢。原点は起動時の姿勢で、map→odom は推定器が決める。
        # 真値とは別に積分し、倍率が 1 なら真値の相対姿勢と一致する。
        self._odom = [0.0, 0.0, 0.0]
        self._faults = {name: self.declare_parameter(name, value).value
                        for name, value in FAULTS.items()}
        self.add_on_set_parameters_callback(self._on_faults)
        # 落とすスキャンを毎回同じにし、結果を運に左右させない。
        self._drops = random.Random(0)
        self._jitter = random.Random(0)
        self._pending_scans: deque[tuple[float, LaserScan]] = deque()
        self._angles = np.linspace(-math.pi, math.pi, SCAN_BEAMS, endpoint=False)

        self.create_subscription(Twist, 'cmd_vel_mux', self._on_cmd, 10)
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
        self.create_timer(0.1, self._capture_scan)

    def _on_faults(self, parameters) -> SetParametersResult:
        for parameter in parameters:
            if parameter.name in self._faults:
                self._faults[parameter.name] = parameter.value
            if parameter.name == 'fault_scan_drop' and parameter.value:
                self._pending_scans.clear()
            if parameter.name == 'fault_shift':
                dx, dy, dyaw = parameter.value
                self._x, self._y, self._yaw = self._x + dx, self._y + dy, self._yaw + dyaw
        return SetParametersResult(successful=True)

    def _on_cmd(self, msg: Twist) -> None:
        self._last_received = time.monotonic()
        self._pending.append((self._last_received, msg))

    def _step(self) -> None:
        now = time.monotonic()
        while self._pending_scans and self._pending_scans[0][0] <= now:
            self._scan_pub.publish(self._pending_scans.popleft()[1])
        # 遅れを過ぎた指令のうち最新のものが車輪に効く。
        applies_before = now - self._faults['fault_cmd_delay']
        while self._pending and self._pending[0][0] <= applies_before:
            self._cmd = self._pending.popleft()[1]
        if not self._pending and now - self._last_received > self._cmd_vel_timeout:
            self._cmd = Twist()
        v, w = self._cmd.linear.x, self._cmd.angular.z
        self._yaw += w * self._period
        self._x += v * math.cos(self._yaw) * self._period
        self._y += v * math.sin(self._yaw) * self._period
        scale = self._faults['fault_odom_scale']
        self._odom[2] += w * scale * self._period
        self._odom[0] += v * scale * math.cos(self._odom[2]) * self._period
        self._odom[1] += v * scale * math.sin(self._odom[2]) * self._period
        stamp = self.get_clock().now().to_msg()
        if not self._faults['fault_truth_drop']:
            self._publish_truth(stamp, v, w)
        if self._faults['fault_odom_drop']:
            return

        ox, oy, oyaw = self._odom
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
        odom.pose.pose.position.x, odom.pose.pose.position.y = ox, oy
        qz, qw = quaternion_z(oyaw)
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = v * scale, w * scale
        self._odom_pub.publish(odom)

        edge = TransformStamped()
        edge.header = odom.header
        edge.child_frame_id = 'base_footprint'
        edge.transform.translation.x, edge.transform.translation.y = ox, oy
        edge.transform.rotation = odom.pose.pose.orientation
        self._tf.sendTransform(edge)

    def _publish_truth(self, stamp, v: float, w: float) -> None:
        truth = Odometry()
        truth.header.stamp = stamp
        truth.header.frame_id, truth.child_frame_id = 'map', 'base_footprint'
        truth.pose.pose.position.x, truth.pose.pose.position.y = self._x, self._y
        qz, qw = quaternion_z(self._yaw)
        truth.pose.pose.orientation.z, truth.pose.pose.orientation.w = qz, qw
        truth.twist.twist.linear.x, truth.twist.twist.angular.z = v, w
        self._truth_pub.publish(truth)

    def _capture_scan(self) -> None:
        dropped = self._drops.random() < self._faults['fault_scan_drop_ratio']
        if self._faults['fault_scan_drop'] or dropped:
            return
        captured = self.get_clock().now()
        available_at = time.monotonic()
        angles = self._angles + self._yaw
        ranges = raycast(self._grid, self._x, self._y, angles, SCAN_RANGE[1])
        if self._faults['fault_barrier']:
            c = np.cos(angles)
            distance = np.divide(
                barrier.FRONT_X - self._x, c,
                out=np.full_like(c, np.inf), where=np.abs(c) > 1e-9,
            )
            y_hit = self._y + np.where(np.isfinite(distance), distance, 0.0) * np.sin(angles)
            hit = (distance >= 0.0) & (np.abs(y_hit - barrier.CENTER_Y) <= barrier.WIDTH_M / 2)
            ranges = np.minimum(ranges, np.where(hit, distance, np.inf))
        ox, oy, radius = self._faults['scan_obstacle']
        if radius > 0.0:
            dx, dy = ox - self._x, oy - self._y
            along = dx * np.cos(angles) + dy * np.sin(angles)
            across = -dx * np.sin(angles) + dy * np.cos(angles)
            chord = np.sqrt(np.maximum(0.0, radius**2 - across**2))
            hit = np.where((np.abs(across) <= radius) & (along + chord >= 0.0),
                           np.maximum(along - chord, 0.0), np.inf)
            ranges = np.minimum(ranges, np.where(hit <= SCAN_RANGE[1], hit, np.inf))
        scan = LaserScan()
        age = Duration(seconds=self._faults['fault_scan_age'])
        scan.header.stamp = (captured - age).to_msg()
        scan.header.frame_id = LASER_FRAME
        scan.angle_min = float(self._angles[0])
        scan.angle_increment = float(self._angles[1] - self._angles[0])
        scan.angle_max = float(self._angles[-1])
        scan.scan_time = 0.1
        scan.range_min, scan.range_max = SCAN_RANGE
        scan.ranges = [float(r) for r in ranges]
        jitter = self._faults['fault_scan_jitter']
        if jitter > 0.0:
            self._pending_scans.append((available_at + self._jitter.uniform(0.0, jitter), scan))
        else:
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
