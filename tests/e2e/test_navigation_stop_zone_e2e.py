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

from math import ceil
from pathlib import Path
import tempfile

from geometry_msgs.msg import Twist
from launch import LaunchDescription
import launch_testing
from nav_msgs.msg import Odometry
import numpy as np
import pytest
from std_msgs.msg import Empty

import test_navigation_e2e as suite
from world import read_map, write_map

ZONE_X = (1.5, 2.5)
TARGET = (3.4, 0.5)


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='synthetic stop mask')
def generate_test_description() -> LaunchDescription:
    workdir = Path(tempfile.mkdtemp(prefix='daifuku_stop_zone_'))
    map_yaml = write_map(workdir)
    TestStopZone.map_yaml = map_yaml
    grid = read_map(map_yaml)
    height, width = grid.occupied.shape
    pixels = np.full((height, width), 255, dtype=np.uint8)
    first, last = (round((x - grid.origin[0]) / grid.resolution) for x in ZONE_X)
    # ゲートは推定位置で反応し、合否は真値で判定する。停止を許す範囲は
    # 変えず、テスト用マスクを自己位置誤差の分だけ内側に塗る。
    inset = ceil(suite.LOCALIZATION_TOLERANCE_M / grid.resolution)
    pixels[:, first + inset:last - inset] = 1
    mask = workdir / 'stop_zone.pgm'
    mask.write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels.tobytes())
    return suite.navigation_stack(map_yaml, {'stop_zone_mask': str(mask)})


class TestStopZone(suite.NavigationProbe):

    def test_e2e07_stops_in_zone_and_resumes_same_goal(self) -> None:
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60))
        self.seed_localization()
        commands: list[Twist] = []
        stops: list[Empty] = []
        self.node.create_subscription(Twist, 'cmd_vel_gated', commands.append, 10)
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

        def assert_inside_zone(truth: Odometry) -> None:
            x = truth.pose.pose.position.x
            self.assertTrue(ZONE_X[0] <= x < ZONE_X[1], f'true center x={x:.3f} outside zone')

        commands.clear()
        self.assert_stays_stopped('in stop zone before resume', assert_inside_zone)
        self.assertTrue(commands, 'no gated commands while holding')
        self.assertTrue(all(cmd == Twist() for cmd in commands), 'gate sent nonzero velocity')
        self.assertFalse(result.done(), 'the goal ended before the zone was acknowledged')

        resume.publish(Empty())
        self.assert_arrives(handle, TARGET, timeout=60)


@launch_testing.post_shutdown_test()
class TestStopZoneExit(suite.TestProcessesExit):
    """走行中や終了時にプロセスが異常終了していないことを確かめる."""
