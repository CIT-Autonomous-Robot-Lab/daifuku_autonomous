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

"""手動走行の目標方位を、IMU が生きている間だけ odom の方位に追従させる."""

import math
from typing import Final

from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.subscription import Subscription
from rclpy.time import Time
from sensor_msgs.msg import Imu

GAIN: Final = 0.4
MAX_CORRECTION: Final = 0.12  # rad/s
MAX_AGE_NS: Final = 250_000_000


class YawTracking:
    """旋回入力で目標方位を進め、十字キー直進中はその方位を保持する."""

    def __init__(self, node: Node, enabled: bool) -> None:
        self._node = node
        self._clock = node.get_clock()
        self._imu_stamp = 0
        self._odom: tuple[int, float] | None = None
        self._reference = 0.0
        self._mode: tuple[int, int] | None = None
        self._subscriptions: tuple[Subscription, ...] = ()
        self.set_enabled(enabled)

    def set_enabled(self, enabled: bool) -> None:
        """手動走行中だけ方位補正用のセンサーを購読する."""
        if not enabled:
            for subscription in self._subscriptions:
                self._node.destroy_subscription(subscription)
            self._subscriptions = ()
            self._imu_stamp = 0
            self._odom = None
            self.reset()
        elif not self._subscriptions:
            self._subscriptions = (
                self._node.create_subscription(
                    Imu, '/imu/mid360', self._on_imu, qos_profile_sensor_data),
                self._node.create_subscription(
                    Odometry, '/odom', self._on_odom, qos_profile_sensor_data),
            )

    def reset(self) -> None:
        """欠測や停止を跨いで目標方位を持ち越さない."""
        self._mode = None

    def _fresh(self, stamp: int, now: int) -> bool:
        return stamp > 0 and 0 <= now - stamp <= MAX_AGE_NS

    def _on_imu(self, msg: Imu) -> None:
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        variance = msg.angular_velocity_covariance[8]
        if not self._fresh(stamp, self._clock.now().nanoseconds):
            return
        if not (
            msg.angular_velocity_covariance[0] != -1.0
            and math.isfinite(msg.angular_velocity.z)
            and 0.0 < variance < math.inf
        ):
            self._imu_stamp = 0
            self.reset()
            return
        if not self._fresh(self._imu_stamp, stamp):
            self.reset()
        self._imu_stamp = stamp

    def _on_odom(self, msg: Odometry) -> None:
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if not self._fresh(stamp, self._clock.now().nanoseconds):
            return
        q = msg.pose.pose.orientation
        if not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1.0, rel_tol=0.01):
            self._odom = None
            self.reset()
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        if self._odom is not None:
            previous_stamp, previous_yaw = self._odom
            if stamp == previous_stamp:
                return
            elapsed = (stamp - previous_stamp) / 1e9
            # 方位のリセットを旋回の観測として追わない。±π を跨ぐのは正常。
            delta = math.remainder(yaw - previous_yaw, math.tau)
            if not self._fresh(previous_stamp, stamp) or abs(delta) > 0.05 + 3.0 * elapsed:
                self.reset()
        self._odom = (stamp, yaw)

    def adjust(self, rate: float, dt: float, *, dpad_direction: int) -> float:
        """手動の操舵方向は変えず、目標方位とのずれだけを小さく補う."""
        now = self._clock.now().nanoseconds
        odom = self._odom
        if (
            (rate == 0.0 and dpad_direction == 0)
            or odom is None or not self._fresh(odom[0], now)
            or not self._fresh(self._imu_stamp, now)
        ):
            self.reset()
            return rate

        _, yaw = odom
        mode = (dpad_direction, (rate > 0.0) - (rate < 0.0))
        if mode != self._mode:
            self._mode = mode
            self._reference = yaw
            return rate

        error = math.remainder(self._reference + rate * dt - yaw, math.tau)
        correction = max(-MAX_CORRECTION, min(GAIN * error, MAX_CORRECTION))
        if rate == 0.0:
            # 方位保持中は、補正が飽和しても最初に保持した方位を変えない。
            return correction

        # 旋回入力中は、飽和中に目標だけ進ませない。
        self._reference = yaw + correction / GAIN
        if rate > 0.0:
            return max(0.0, rate + correction)
        return min(0.0, rate + correction)
