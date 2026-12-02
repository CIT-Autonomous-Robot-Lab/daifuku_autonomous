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
"""Exercise the real gate over Twist, Odometry, TF and resume topics."""

from collections.abc import Callable, Iterator
from math import pi
from pathlib import Path
import runpy
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import TransformStamped, Twist, Vector3
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Empty
from tf2_ros import TransformBroadcaster

from daifuku_navigation_launch.stop_zones import BACKGROUND, StopMask, StopMaskError


@pytest.fixture
def mask_files(tmp_path: Path) -> tuple[Path, Path]:
    map_yaml = tmp_path / 'planning.yaml'
    map_yaml.write_text('image: map.pgm\nresolution: 1.0\norigin: [10.0, 0.0, 0.0]\n')
    header = b'P5\n# mask aligned to planning grid\n5 2\n255\n'
    (tmp_path / 'map.pgm').write_bytes(header + bytes([255] * 10))
    mask_path = tmp_path / 'stop.pgm'
    mask_path.write_bytes(header + bytes([10, 10, 64, 255, 10, 255, 255, 255, 10, 255]))
    return mask_path, map_yaml


def test_mask_keeps_first_pixel_and_separates_shades_and_diagonal_components(
    mask_files: tuple[Path, Path],
) -> None:
    path, map_yaml = mask_files
    map_yaml.write_text(f'image: map.pgm\nresolution: 0.5\norigin: [10, 0, {pi / 2}]\n')
    mask = StopMask.load(path, map_yaml)
    assert mask is not None

    first = mask.zone_at(9.25, 0.25)
    neighbor = mask.zone_at(9.25, 0.75)
    other_color = mask.zone_at(9.25, 1.25)
    diagonal_a = mask.zone_at(9.25, 2.25)
    diagonal_b = mask.zone_at(9.75, 1.75)

    assert first == neighbor
    assert len({first, other_color, diagonal_a, diagonal_b, BACKGROUND, None}) == 6
    assert mask.zone_at(9.75, 0.25) == BACKGROUND
    assert mask.zone_at(10.25, 0.25) is None


def test_mask_rejects_wrong_dimensions_even_with_same_number_of_pixels(
    mask_files: tuple[Path, Path],
) -> None:
    path, map_yaml = mask_files
    path.write_bytes(b'P5\n2 5\n255\n' + bytes([32] * 10))
    with pytest.raises(StopMaskError, match='5×2'):
        StopMask.load(path, map_yaml)


class GateBus:
    """An isolated ROS driver and observer for the gate."""

    def __init__(self, executor: SingleThreadedExecutor) -> None:
        self.node = rclpy.create_node('stop_zone_test')
        self._executor = executor
        executor.add_node(self.node)
        self._odom = self.node.create_publisher(Odometry, 'odom', 1)
        self._tf = TransformBroadcaster(self.node)
        self._cmd = self.node.create_publisher(Twist, 'cmd_vel_nav', 1)
        self._resume = self.node.create_publisher(Empty, 'waypoint/resume', 10)
        self.output: list[tuple[float, float]] = []
        self.stops: list[Empty] = []
        self.node.create_subscription(Twist, 'cmd_vel_gated', self._record, 10)
        self.node.create_subscription(Empty, 'stop_zone/stopped', self.stops.append, 10)
        self.position = 3.5
        self.row_y = 1.5
        self.linear_speed = 0.4
        self.odom_enabled = True
        self.tf_enabled = True
        self._elapsed_ticks = 0
        self.node.create_timer(0.025, self._tick)

    def _record(self, msg: Twist) -> None:
        self.output.append((msg.linear.x, msg.angular.z))

    def _tick(self) -> None:
        stamp = self.node.get_clock().now().to_msg()
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'map', 'odom'
        tf.transform.translation.x, tf.transform.rotation.w = 10.0, 1.0
        if self.tf_enabled:
            self._tf.sendTransform(tf)
        if self.odom_enabled:
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id = stamp, 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.position.x, odom.pose.pose.position.y = self.position, self.row_y
            odom.twist.twist.linear.x = self.linear_speed
            self._odom.publish(odom)
        self._cmd.publish(Twist(linear=Vector3(x=0.4), angular=Vector3(z=0.3)))
        self._elapsed_ticks += 1

    def wait(self, predicate: Callable[[], bool]) -> None:
        deadline = time.monotonic() + 4.0
        while not predicate():
            assert time.monotonic() < deadline, 'ROS stop gate did not reach the expected state'
            self._executor.spin_once(timeout_sec=0.025)

    def ticks(self, count: int) -> None:
        end = self._elapsed_ticks + count
        self.wait(lambda: self._elapsed_ticks >= end)

    def resume(self) -> None:
        self.wait(lambda: self._resume.get_subscription_count() == 1)
        self._resume.publish(Empty())

    def expect_velocity(self, expected: tuple[float, float]) -> None:
        self.output.clear()
        self.wait(lambda: len(self.output) >= 3 and self.output[-3:] == [expected] * 3)


@pytest.fixture
def bus(mask_files: tuple[Path, Path], request: pytest.FixtureRequest) -> Iterator[GateBus]:
    mask, map_yaml = mask_files
    if getattr(request, 'param', None) == 'blank':
        mask = Path(get_package_share_directory('daifuku_maps')) / 'maps/stop_zones_blank.pgm'
        map_yaml = map_yaml.with_name('not-loaded.yaml')
    gate_script = Path(__file__).resolve().parents[1] / 'src/stop_zone_gate.py'
    rclpy.init(args=['--ros-args', '-p', f'mask:={mask}', '-p', f'map_yaml:={map_yaml}'])
    executor = SingleThreadedExecutor()
    gate = runpy.run_path(str(gate_script))['StopZoneGate']()
    executor.add_node(gate)
    probe = GateBus(executor)
    try:
        yield probe
    finally:
        executor.shutdown()
        probe.node.destroy_node()
        gate.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('bus', ['blank'], indirect=True)
def test_installed_blank_mask_passes_velocity_without_pose(bus: GateBus) -> None:
    bus.odom_enabled = bus.tf_enabled = False

    bus.expect_velocity((0.4, 0.3))

    assert set(bus.output) == {(0.4, 0.3)}
    assert bus.stops == []


def test_resume_remembers_each_component_on_reentry(bus: GateBus) -> None:
    bus.expect_velocity((0.4, 0.3))
    bus.resume()  # A press outside a stop cannot pre-authorize the next region.
    bus.ticks(3)

    bus.position = 0.5
    bus.expect_velocity((0.0, 0.0))
    bus.resume()
    bus.expect_velocity((0.4, 0.3))
    bus.position = 1.5  # Still the same component.
    bus.expect_velocity((0.4, 0.3))
    bus.position = 2.5  # Different shade, touching the first region.
    bus.expect_velocity((0.0, 0.0))
    bus.resume()
    bus.expect_velocity((0.4, 0.3))
    bus.position = 3.5
    bus.ticks(4)
    for position in (2.5, 0.5):  # Both acknowledged components stay released.
        bus.position = position
        bus.output.clear()
        bus.ticks(6)
        assert set(bus.output) == {(0.4, 0.3)}
    bus.position = 4.5  # Same shade as the first component, disconnected.
    bus.expect_velocity((0.0, 0.0))


def test_resume_after_overshoot_releases_the_zone_that_caused_the_stop(bus: GateBus) -> None:
    bus.expect_velocity((0.4, 0.3))
    bus.position = 0.5
    bus.expect_velocity((0.0, 0.0))
    bus.position = 3.5  # The robot left the zone while braking.
    bus.expect_velocity((0.0, 0.0))
    bus.resume()
    bus.expect_velocity((0.4, 0.3))

    bus.position = 0.5
    bus.output.clear()
    bus.ticks(6)
    assert set(bus.output) == {(0.4, 0.3)}


@pytest.mark.parametrize('input_name', ['odom_enabled', 'tf_enabled'])
def test_pose_input_loss_holds_through_recovery_until_new_resume(
    bus: GateBus, input_name: str,
) -> None:
    bus.expect_velocity((0.4, 0.3))
    setattr(bus, input_name, False)
    bus.expect_velocity((0.0, 0.0))
    bus.resume()  # Invalid pose: do not consume this as a future acknowledgement.
    bus.ticks(3)
    setattr(bus, input_name, True)
    bus.output.clear()
    bus.ticks(12)
    assert set(bus.output) == {(0.0, 0.0)}
    bus.resume()
    bus.expect_velocity((0.4, 0.3))


def test_stop_event_waits_for_stationary_odom_and_is_one_shot(bus: GateBus) -> None:
    bus.expect_velocity((0.4, 0.3))
    bus.position = 0.5
    bus.expect_velocity((0.0, 0.0))
    bus.ticks(12)  # Still moving in odometry, despite repeated zero commands.
    assert bus.stops == []
    bus.linear_speed = 0.0
    bus.wait(lambda: len(bus.stops) == 1)
    bus.ticks(12)
    assert len(bus.stops) == 1
