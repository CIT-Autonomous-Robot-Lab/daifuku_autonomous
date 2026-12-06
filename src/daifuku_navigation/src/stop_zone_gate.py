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
"""Stop autonomous velocity inside a labeled map region until acknowledged."""

from math import hypot, isfinite
from pathlib import Path
from typing import Final

from geometry_msgs.msg import Point, Transform, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import IntegerRange, ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformException, TransformListener

from daifuku_navigation_launch.stop_zone_state import StopZoneState
from daifuku_navigation_launch.stop_zones import BACKGROUND_SHADE, StopMask


_ODOM_MAX_AGE_NS: Final = 1_000_000_000
_MAP_TF_MAX_AGE_NS: Final = 30_000_000_000
_STILL_LINEAR_MPS: Final = 0.02
_STILL_ANGULAR_RADPS: Final = 0.05


def _map_xy(point: Point, transform: Transform) -> tuple[float, float]:
    q = transform.rotation
    # Rotate by the full map correction, including EMCL3D's roll and pitch.
    u = 2.0 * (q.y * point.z - q.z * point.y)
    v = 2.0 * (q.z * point.x - q.x * point.z)
    w = 2.0 * (q.x * point.y - q.y * point.x)
    return (
        point.x + q.w * u + q.y * w - q.z * v + transform.translation.x,
        point.y + q.w * v + q.z * u - q.x * w + transform.translation.y,
    )


class StopZoneGate(Node):
    """Gate the planner only; neither the waypoint action nor teleop is owned here."""

    def __init__(self) -> None:
        super().__init__('stop_zone_gate')
        mask = self.declare_parameter('mask', '').get_parameter_value().string_value
        map_yaml = self.declare_parameter('map_yaml', '').get_parameter_value().string_value
        max_stop_step = self.declare_parameter(
            'max_stop_step', BACKGROUND_SHADE - 1,
            descriptor=ParameterDescriptor(
                read_only=True,
                integer_range=[IntegerRange(from_value=1, to_value=BACKGROUND_SHADE - 1, step=1)],
            ),
        ).get_parameter_value().integer_value
        self._mask = StopMask.load(Path(mask), Path(map_yaml))
        self._out = self.create_publisher(Twist, 'cmd_vel_gated', 1)
        self.create_subscription(Twist, 'cmd_vel_nav', self._on_command, 1)
        if self._mask is None:
            return
        self._state = StopZoneState(max_stop_step)
        self._odom: Odometry | None = None
        self._map_stamp: int | None = None
        self._map_seen_ns = 0
        self._buffer = Buffer(node=self)
        self._listener = TransformListener(self._buffer, self)
        self._stopped = self.create_publisher(Empty, 'stop_zone/stopped', 10)
        self.create_subscription(Empty, 'waypoint/resume', self._on_resume, 10)
        self.create_subscription(
            Odometry, 'odom', self._on_odom,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.create_timer(0.05, self._tick)

    def _shade_at(self, now_ns: int) -> int | None:
        assert self._mask is not None  # Position callbacks exist only with painted zones.
        odom = self._odom
        if (odom is None or odom.header.frame_id != 'odom'
                or odom.child_frame_id != 'base_footprint'):
            return None
        stamp = Time.from_msg(odom.header.stamp).nanoseconds
        if stamp <= 0 or not 0 <= now_ns - stamp <= _ODOM_MAX_AGE_NS:
            return None
        try:
            correction = self._buffer.lookup_transform('map', 'odom', Time())
        except TransformException:
            return None
        map_stamp = Time.from_msg(correction.header.stamp).nanoseconds
        if map_stamp != self._map_stamp:
            self._map_stamp = map_stamp
            self._map_seen_ns = now_ns
        # AMCL can postdate its transform. Match tf_pose's cap at first observation.
        age = now_ns - min(map_stamp, self._map_seen_ns)
        if map_stamp <= 0 or not 0 <= age <= _MAP_TF_MAX_AGE_NS:
            return None
        x, y = _map_xy(odom.pose.pose.position, correction.transform)
        if not (isfinite(x) and isfinite(y)):
            return None
        shade = self._mask.shade_at(x, y)
        return BACKGROUND_SHADE if shade is None else shade

    def _refresh(self) -> None:
        was_holding = self._state.holding
        previous_shade = self._state.shade
        previous_wait = self._state.waiting
        self._state.observe(self._shade_at(self.get_clock().now().nanoseconds))
        if not was_holding and self._state.holding:
            self._out.publish(Twist())
        if self._state.shade is None and previous_shade is not None:
            self.get_logger().warning('Stop zone position lost; waiting for fresh pose and resume')
        waiting = self._state.waiting
        if waiting is not None and waiting != previous_wait:
            self.get_logger().info(
                f'Stop zone PGM {waiting} holds motion; waiting for resume',
            )

    def _on_odom(self, msg: Odometry) -> None:
        self._odom = msg
        self._refresh()
        velocity = msg.twist.twist
        stationary = (hypot(velocity.linear.x, velocity.linear.y) <= _STILL_LINEAR_MPS
                      and abs(velocity.angular.z) <= _STILL_ANGULAR_RADPS)
        if self._state.standstill(stationary, Time.from_msg(msg.header.stamp).nanoseconds):
            self._stopped.publish(Empty())

    def _on_command(self, msg: Twist) -> None:
        if self._mask is not None:
            self._refresh()
            if self._state.holding:
                msg = Twist()
        self._out.publish(msg)

    def _on_resume(self, _msg: Empty) -> None:
        # Do not let a press meant for the old pose clear a newly discovered hold.
        was_ready = self._state.shade is not None and self._state.holding
        previous_wait = self._state.waiting
        self._refresh()
        if was_ready and previous_wait == self._state.waiting and self._state.resume():
            self.get_logger().info('Stop zone hold acknowledged')

    def _tick(self) -> None:
        self._refresh()
        if self._state.holding:
            self._out.publish(Twist())


def main() -> None:
    """Run the gate until navigation shuts down."""
    rclpy.init()
    node = None
    try:
        node = StopZoneGate()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        return
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
