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
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import Empty
from tf2_ros import TransformBroadcaster

from daifuku_navigation_launch.stop_zones import StopMask, StopMaskError


@pytest.fixture
def mask_files(tmp_path: Path) -> tuple[Path, Path]:
    map_yaml = tmp_path / 'planning.yaml'
    map_yaml.write_text('image: map.pgm\nresolution: 1.0\norigin: [10.0, 0.0, 0.0]\n')
    header = b'P5\n# mask aligned to planning grid\n5 2\n255\n'
    (tmp_path / 'map.pgm').write_bytes(header + bytes([255] * 10))
    mask_path = tmp_path / 'stop.pgm'
    mask_path.write_bytes(header + bytes([10, 10, 64, 255, 10, 255, 255, 255, 10, 255]))
    return mask_path, map_yaml


def test_mask_reads_raw_shades_with_map_rotation_and_image_row_order(
    mask_files: tuple[Path, Path],
) -> None:
    path, map_yaml = mask_files
    map_yaml.write_text(f'image: map.pgm\nresolution: 0.5\norigin: [10, 0, {pi / 2}]\n')
    mask = StopMask.load(path, map_yaml)
    assert mask is not None

    assert mask.shade_at(9.25, 0.25) == 10  # The first raster byte resembles white space.
    assert mask.shade_at(9.25, 1.25) == 64
    assert mask.shade_at(9.25, 2.25) == mask.shade_at(9.75, 1.75) == 10
    assert mask.shade_at(9.75, 0.25) == 255
    assert mask.shade_at(10.25, 0.25) is None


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
        self.odom_stamp_offset = Duration()
        self.tf_stamp_offset = Duration()
        self._elapsed_ticks = 0
        self.node.create_timer(0.025, self._tick)

    def _record(self, msg: Twist) -> None:
        self.output.append((msg.linear.x, msg.angular.z))

    def _tick(self) -> None:
        now = self.node.get_clock().now()
        tf = TransformStamped()
        tf.header.stamp = (now - self.tf_stamp_offset).to_msg()
        tf.header.frame_id, tf.child_frame_id = 'map', 'odom'
        tf.transform.translation.x, tf.transform.rotation.w = 10.0, 1.0
        if self.tf_enabled:
            self._tf.sendTransform(tf)
        if self.odom_enabled:
            odom = Odometry()
            odom.header.stamp = (now - self.odom_stamp_offset).to_msg()
            odom.header.frame_id = 'odom'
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

    def expect_velocity_for_ticks(self, expected: tuple[float, float], count: int) -> None:
        self.output.clear()
        self.ticks(count)
        assert set(self.output) == {expected}


@pytest.fixture
def bus(mask_files: tuple[Path, Path], request: pytest.FixtureRequest) -> Iterator[GateBus]:
    mask, map_yaml = mask_files
    mode = getattr(request, 'param', None)
    extra = ['-p', 'max_stop_step:=5'] if mode == 'bounded' else []
    if mode == 'blank':
        mask = Path(get_package_share_directory('daifuku_maps')) / 'maps/stop_zones_blank.pgm'
        map_yaml = map_yaml.with_name('not-loaded.yaml')
    elif mode in ('ordered', 'bounded'):
        header = b'P5\n10 2\n255\n'
        (map_yaml.parent / 'map.pgm').write_bytes(header + bytes([255] * 20))
        if mode == 'bounded':
            row = [0, 5, 11, 10, 16, 15, 20, 254, 255, 30]
        else:
            row = [0, 1, 3, 2, 3, 255, 4, 1, 254, 5]
        mask.write_bytes(header + bytes(row + [255] * 10))
    gate_script = Path(__file__).resolve().parents[1] / 'src/stop_zone_gate.py'
    rclpy.init(args=['--ros-args', '-p', f'mask:={mask}', '-p', f'map_yaml:={map_yaml}', *extra])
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


@pytest.mark.parametrize('bus', ['ordered'], indirect=True)
def test_stop_counter_jumps_to_detected_number_plus_one(bus: GateBus) -> None:
    bus.position = 5.5  # White background.
    bus.expect_velocity((0.4, 0.3))
    bus.resume()  # A press outside a stop must not pre-authorize the next number.
    bus.position = 0.5  # 0 is background too.
    bus.expect_velocity_for_ticks((0.4, 0.3), 6)

    bus.position = 1.5  # 1 -> next minimum 2.
    bus.expect_velocity((0.0, 0.0))
    bus.resume()
    bus.expect_velocity((0.4, 0.3))
    bus.position = 7.5  # Another 1 is already below the counter.
    bus.expect_velocity_for_ticks((0.4, 0.3), 6)

    bus.position = 2.5  # 3 -> next minimum 4, even though 2 was never visited.
    bus.expect_velocity((0.0, 0.0))
    bus.resume()
    bus.expect_velocity((0.4, 0.3))
    for position in (3.5, 4.5, 1.5):  # Unvisited 2, another 3, then the original 1.
        bus.position = position
        bus.expect_velocity_for_ticks((0.4, 0.3), 6)
    bus.position = 6.5  # Exact next minimum, 4.
    bus.expect_velocity((0.0, 0.0))
    bus.resume()
    bus.expect_velocity((0.4, 0.3))
    bus.position = 8.5  # Highest stop number, 254.
    bus.expect_velocity((0.0, 0.0))
    bus.resume()
    bus.expect_velocity((0.4, 0.3))
    for position in (9.5, 5.5):  # 5 and white still pass with a minimum of 255.
        bus.position = position
        bus.expect_velocity_for_ticks((0.4, 0.3), 6)


@pytest.mark.parametrize('bus', ['ordered'], indirect=True)
def test_braking_into_higher_number_does_not_consume_it_before_resume(bus: GateBus) -> None:
    bus.position = 1.5
    bus.expect_velocity((0.0, 0.0))
    bus.position = 2.5
    bus.ticks(6)
    bus.resume()
    bus.expect_velocity_for_ticks((0.0, 0.0), 6)

    bus.resume()
    bus.expect_velocity((0.4, 0.3))


@pytest.mark.parametrize('bus', ['bounded'], indirect=True)
def test_stop_counter_ignores_jumps_without_advancing(bus: GateBus) -> None:
    bus.position = 0.5  # Shade 0 never stops.
    bus.expect_velocity((0.4, 0.3))
    for stop, out_of_window in ((1.5, 2.5), (3.5, 4.5), (5.5, 7.5), (6.5, 9.5)):
        bus.position = stop  # 5, 10, 15, 20: an increment of exactly five is accepted.
        bus.expect_velocity((0.0, 0.0))
        bus.resume()
        bus.expect_velocity((0.4, 0.3))
        bus.position = out_of_window
        bus.expect_velocity_for_ticks((0.4, 0.3), 6)


@pytest.mark.parametrize('bus', ['bounded'], indirect=True)
def test_first_positive_stop_is_not_bounded_by_the_step(bus: GateBus) -> None:
    bus.position = 8.5  # White; no earlier positive number has been seen.
    bus.expect_velocity((0.4, 0.3))
    bus.position = 9.5  # First stop is 30, even with a configured step of 5.
    bus.expect_velocity((0.0, 0.0))
    bus.resume()
    bus.expect_velocity((0.4, 0.3))


def test_outside_mask_passes_velocity_without_resume(bus: GateBus) -> None:
    bus.position = 5.5
    bus.expect_velocity((0.4, 0.3))

    bus.position = 3.5
    bus.expect_velocity_for_ticks((0.4, 0.3), 6)


def test_nonfinite_position_holds_through_recovery_until_resume(bus: GateBus) -> None:
    bus.expect_velocity((0.4, 0.3))
    bus.position = float('nan')
    bus.expect_velocity((0.0, 0.0))

    bus.position = 5.5  # A valid position outside the mask cannot clear the hold.
    bus.expect_velocity_for_ticks((0.0, 0.0), 6)
    bus.resume()
    bus.expect_velocity((0.4, 0.3))


@pytest.mark.parametrize('exit_position', [3.5, 5.5], ids=['background', 'outside-mask'])
def test_stop_stays_held_when_leaving_zone_before_resume(
    bus: GateBus, exit_position: float,
) -> None:
    bus.expect_velocity((0.4, 0.3))
    bus.position = 0.5
    bus.expect_velocity((0.0, 0.0))
    bus.position = exit_position  # The robot left the zone while braking.
    bus.expect_velocity_for_ticks((0.0, 0.0), 6)
    bus.resume()
    bus.expect_velocity((0.4, 0.3))

    bus.position = 0.5
    bus.expect_velocity_for_ticks((0.4, 0.3), 6)


@pytest.mark.parametrize(('input_name', 'age_seconds'), [('odom', 0.5), ('tf', 29.5)])
def test_pose_input_loss_holds_through_recovery_until_new_resume(
    bus: GateBus, input_name: str, age_seconds: float,
) -> None:
    setattr(bus, f'{input_name}_stamp_offset', Duration(seconds=age_seconds))
    bus.expect_velocity((0.4, 0.3))
    setattr(bus, f'{input_name}_enabled', False)
    bus.expect_velocity((0.0, 0.0))
    bus.resume()  # Invalid pose: do not consume this as a future acknowledgement.
    bus.ticks(3)
    setattr(bus, f'{input_name}_enabled', True)
    bus.expect_velocity_for_ticks((0.0, 0.0), 12)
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
