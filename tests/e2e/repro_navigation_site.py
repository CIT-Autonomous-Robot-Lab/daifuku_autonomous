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
"""固定サイトの公開入口で代表区間の停滞を切り分ける."""

import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import pytest
from rclpy.qos import DurabilityPolicy, QoSProfile
import yaml

import test_navigation_e2e as suite
from world import footprint_hits, Grid, read_map

SITE = os.environ.get('E2E_SITE')


@pytest.mark.launch_test
@pytest.mark.skipif(not SITE or suite.GAZEBO, reason='requires an explicitly selected fixed site')
def generate_test_description() -> LaunchDescription:
    assert SITE in ('tsudanuma', 'tsukuba2026'), f'unknown E2E_SITE={SITE!r}'
    cls = TestSiteNavigation
    config = Path(get_package_share_directory('daifuku_config'))
    assets = Path(get_package_share_directory('daifuku_maps'))
    metadata = yaml.safe_load((config / 'sites' / SITE / 'overrides.yaml').read_text())
    maps = metadata['site']['map']
    cls.map_yaml = assets / 'maps' / maps['navigation']
    loc_yaml = assets / 'maps' / maps['localization']
    # Pin the route version so fixture selection does not silently change when a YAML is added.
    version = '1.2' if SITE == 'tsudanuma' else '1.1'
    route = assets / 'waypoints' / f'waypoints_{SITE}_v{version}.yaml'
    waypoints = yaml.safe_load(route.read_text())['waypoints']
    index = 31 if SITE == 'tsudanuma' else 0
    goal, orientation = waypoints[index]['position'], waypoints[index]['orientation']
    cls.target = (goal['x'], goal['y'])
    cls.target_yaw = 2 * math.atan2(orientation['z'], orientation['w'])
    if index > 0:
        previous = waypoints[index - 1]
        position, orientation = previous['position'], previous['orientation']
        cls.start = (position['x'], position['y'], 2 * math.atan2(
            orientation['z'], orientation['w'],
        ))
    else:
        # route-check's lead-in to the real waypoint_0, not a change to the route.
        x, y = -62.88272, 80.36831
        cls.start = (x, y, math.atan2(goal['y'] - y, goal['x'] - x))
    cls.physical_grid = read_map(loc_yaml)
    entry = Path(get_package_share_directory('daifuku_bringup')) / 'launch'
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(entry / f'navigation.{SITE}.launch.py')),
        launch_arguments={
            'lidar': '2d', 'localization': 'emcl2', 'scan_filter_enabled': 'false',
            'use_system_monitor': 'false',
        }.items(),
    )
    return LaunchDescription([
        *suite.fake_robot_nodes(str(loc_yaml), cls.start),
        suite.velocity_mux(), navigation, launch_testing.actions.ReadyToTest(),
    ])


class TestSiteNavigation(suite.NavigationProbe):
    start: tuple[float, float, float]
    target: tuple[float, float]
    target_yaw: float
    physical_grid: Grid
    physical_collision: tuple[float, float, float] | None = None

    @classmethod
    def _on_truth(cls, msg: Odometry) -> None:
        super()._on_truth(msg)
        pose = msg.pose.pose
        x, y, yaw = pose.position.x, pose.position.y, suite.yaw_of(pose.orientation)
        if cls.physical_collision is None and footprint_hits(cls.physical_grid, x, y, yaw):
            cls.physical_collision = (x, y, yaw)

    def assert_map_geometry(self, msg: OccupancyGrid, grid: Grid) -> None:
        self.assertEqual((msg.info.height, msg.info.width), grid.occupied.shape)
        self.assertAlmostEqual(msg.info.resolution, grid.resolution)
        self.assertAlmostEqual(msg.info.origin.position.x, grid.origin[0])
        self.assertAlmostEqual(msg.info.origin.position.y, grid.origin[1])

    def test_fixed_site_publishes_both_maps_and_drives_selected_segment(self) -> None:
        localization_maps: list[OccupancyGrid] = []
        self.node.create_subscription(
            OccupancyGrid, 'map_loc', localization_maps.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.spin_until(lambda: bool(self.maps and localization_maps), 90, 'both site maps')
        self.assert_map_geometry(self.maps[-1], self.grid)
        self.assert_map_geometry(localization_maps[-1], self.physical_grid)
        # Distinguish assets even when the two maps have identical dimensions and origin.
        if self.grid.occupied.shape == self.physical_grid.occupied.shape:
            planning = np.asarray(self.maps[-1].data)
            localization = np.asarray(localization_maps[-1].data)
            self.assertTrue(np.any(planning != localization), '/map and /map_loc are identical')
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=90), 'site navigate_to_pose')
        self.seed_localization(self.start)
        handle = self.start_driving(self.target, yaw=self.target_yaw)
        self.assert_arrives(handle, self.target, timeout=120)
        self.assertIsNone(self.physical_collision, 'footprint overlapped the localization map')


@launch_testing.post_shutdown_test()
class TestSiteExit(suite.TestProcessesExit):
    """固定サイトを終了したときも異常終了を検出する."""
