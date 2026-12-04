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
"""地図に無い円柱を LiDAR だけで検出し、回避して到着する."""

import math
from pathlib import Path
import tempfile

from launch import LaunchDescription
import launch_testing
from nav_msgs.msg import Odometry
import pytest

import test_navigation_e2e as suite
from world import FOOTPRINT, write_map

OBSTACLE = (1.8, 0.5, 0.16)
TARGET = (3.35, 0.5)
MIN_CLEARANCE_M = 0.2


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='synthetic LiDAR obstacle')
def generate_test_description() -> LaunchDescription:
    TestObstacleAvoidance.map_yaml = write_map(Path(tempfile.mkdtemp(prefix='daifuku_obstacle_')))
    return suite.navigation_stack(TestObstacleAvoidance.map_yaml)


class ObstacleProbe(suite.NavigationProbe):

    obstacle = OBSTACLE
    minimum_clearance: float
    minimum_clearance_pose: tuple[float, float, float, float, float] | None

    @classmethod
    def _on_truth(cls, msg: Odometry) -> None:
        super()._on_truth(msg)
        pose = msg.pose.pose
        yaw = suite.yaw_of(pose.orientation)
        ox, oy, radius = cls.obstacle
        dx, dy = ox - pose.position.x, oy - pose.position.y
        u = dx * math.cos(yaw) + dy * math.sin(yaw)
        v = -dx * math.sin(yaw) + dy * math.cos(yaw)
        x0, x1, y0, y1 = FOOTPRINT
        clearance = math.hypot(max(x0 - u, 0.0, u - x1),
                               max(y0 - v, 0.0, v - y1)) - radius
        if clearance < cls.minimum_clearance:
            cls.minimum_clearance = clearance
            twist = msg.twist.twist
            cls.minimum_clearance_pose = (
                pose.position.x, pose.position.y, yaw, twist.linear.x, twist.angular.z,
            )

    def assert_avoids_circle(self, target: tuple[float, float]) -> None:
        type(self).minimum_clearance = math.inf
        type(self).minimum_clearance_pose = None
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60))
        self.seed_localization()
        self.inject(scan_obstacle=list(self.obstacle))
        handle = self.start_driving(target)
        self.assert_arrives(handle, target, timeout=120)
        self.assertGreaterEqual(
            self.minimum_clearance, MIN_CLEARANCE_M,
            f'circle={self.obstacle}; closest (x, y, yaw, linear, angular)='
            f'{self.minimum_clearance_pose}',
        )


class TestObstacleAvoidance(ObstacleProbe):

    def test_e2e06_avoids_scan_only_obstacle(self) -> None:
        self.assert_avoids_circle(TARGET)


@launch_testing.post_shutdown_test()
class TestObstacleExit(suite.TestProcessesExit):
    """走行中や終了時にプロセスが異常終了していないことを確かめる."""
