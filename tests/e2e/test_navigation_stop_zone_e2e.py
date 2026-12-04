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
"""地図上の停止ゾーンで機体が止まり、再開で同じゴールへ進む."""

import os
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
import launch_testing
from nav_msgs.msg import Odometry
import numpy as np
import pytest
from std_msgs.msg import Empty
import yaml

import test_navigation_e2e as suite
from world import read_map, write_map

ZONE_X = (1.5, 2.5)
TARGET = (3.4, 0.5)
REPRODUCE_EMCL2 = os.getenv('E2E_STOP_ZONE_EMCL2') == '1'


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='synthetic stop mask')
def generate_test_description() -> LaunchDescription:
    TestStopZone.map_yaml, mask = stop_zone_map()
    arguments = {'stop_zone_mask': str(mask)}
    if not REPRODUCE_EMCL2:
        # Use scan-time odometry with zero motion noise to isolate the stop gate.
        # The legacy emcl2 test can still be replayed with E2E_STOP_ZONE_EMCL2.
        config = Path(get_package_share_directory('daifuku_config'))
        amcl = yaml.safe_load((config / 'localization/amcl.yaml').read_text())
        params = amcl['amcl']['ros__parameters']
        params.update(alpha1=0.0, alpha2=0.0, alpha3=0.0, alpha4=0.0,
                      recovery_alpha_fast=0.0, recovery_alpha_slow=0.0)
        fixture = mask.with_name('amcl.yaml')
        fixture.write_text(yaml.safe_dump(amcl))
        arguments.update(localization='amcl', amcl_params_file=str(fixture))
    return suite.navigation_stack(TestStopZone.map_yaml, arguments)


def stop_zone_map() -> tuple[Path, Path]:
    map_yaml = write_map(Path(tempfile.mkdtemp(prefix='daifuku_stop_zone_')))
    grid = read_map(map_yaml)
    height, width = grid.occupied.shape
    pixels = np.full((height, width), 255, dtype=np.uint8)
    first, last = (round((x - grid.origin[0]) / grid.resolution) for x in ZONE_X)
    pixels[:, first:last] = 1
    mask = map_yaml.with_name('stop_zone.pgm')
    mask.write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels.tobytes())
    return map_yaml, mask


class TestStopZone(suite.NavigationProbe):

    def assert_inside_zone(self, truth: Odometry) -> None:
        x = truth.pose.pose.position.x
        self.assertTrue(ZONE_X[0] <= x < ZONE_X[1], f'true center x={x:.3f} outside {ZONE_X}')

    def test_00_stop_hold_rejects_early_stop_and_frozen_ground_truth(self) -> None:
        self.spin_until(lambda: self.truth is not None, 30, 'initial ground truth')
        with self.assertRaisesRegex(AssertionError, 'outside'):
            self.assert_stays_stopped('before entering the zone', self.assert_inside_zone)

        self.inject(fault_truth_drop=True)
        with self.assertRaisesRegex(AssertionError, 'fresh ground truth during stop'):
            self.assert_stays_stopped('with the last zero sample cached')

    def test_e2e07_stops_in_zone_and_resumes_same_goal(self) -> None:
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60))
        if REPRODUCE_EMCL2:
            self.seed_localization()
        else:
            self.seed_localization(variances=(0.0, 0.0))
        commands: list[Twist] = []
        last_forward: tuple[float, float] | None = None
        gate_zero_x: float | None = None
        stops: list[Empty] = []

        def observe_gate(cmd: Twist) -> None:
            nonlocal last_forward, gate_zero_x
            commands.append(cmd)
            if self.truth is None:
                return
            x = self.truth.pose.pose.position.x
            if cmd.linear.x > 0.05:
                last_forward = (x, self.truth.twist.twist.linear.x)
                gate_zero_x = None
            elif cmd == Twist() and last_forward is not None and gate_zero_x is None:
                gate_zero_x = x

        self.node.create_subscription(Twist, 'cmd_vel_gated', observe_gate, 10)
        self.node.create_subscription(Empty, 'stop_zone/stopped', stops.append, 10)
        resume = self.node.create_publisher(Empty, 'waypoint/resume', 10)
        self.spin_until(
            lambda: resume.get_subscription_count() >= 2
            and self.node.count_publishers('stop_zone/stopped') == 1,
            10, 'stop-zone gate discovery',
        )

        handle = self.start_driving(TARGET)
        result = handle.get_result_async()
        self.spin_until(lambda: bool(stops), 60, 'stop-zone standstill notification')

        commands.clear()
        try:
            self.assert_stays_stopped('in stop zone before resume', self.assert_inside_zone)
        except AssertionError as error:
            raise AssertionError(
                f'{error}; last forward (x, actual m/s)={last_forward}; '
                f'first gate zero x={gate_zero_x}',
            ) from error
        self.assertTrue(commands, 'no gated commands while holding')
        self.assertTrue(all(cmd == Twist() for cmd in commands), 'gate sent nonzero velocity')
        self.assertFalse(result.done(), 'the goal ended before the zone was acknowledged')

        resume.publish(Empty())
        self.assert_arrives(handle, TARGET, timeout=60)


@launch_testing.post_shutdown_test()
class TestStopZoneExit(suite.TestProcessesExit):
    """走行中や終了時にプロセスが異常終了していないことを確かめる."""
