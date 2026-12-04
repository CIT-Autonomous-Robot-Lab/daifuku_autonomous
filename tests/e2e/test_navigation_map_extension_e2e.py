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
"""計画地図だけが占有扱いする拡張帯から出る。拡張帯をゴールにはしない."""

from pathlib import Path
import tempfile

from action_msgs.msg import GoalStatus
from launch import LaunchDescription
import launch_testing
import numpy as np
import pytest

import test_navigation_e2e as suite
from world import read_map, START, write_map

EXTENSION_EDGE_X = 0.95


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='synthetic planning map and scan geometry differ')
def generate_test_description() -> LaunchDescription:
    TestMapExtension.map_yaml, stack = extension_stack()
    return stack


def extension_stack() -> tuple[Path, LaunchDescription]:
    """Return the physical map and a navigation stack using the modified planning map."""
    workdir = Path(tempfile.mkdtemp(prefix='daifuku_extension_'))
    physical_map = write_map(workdir)
    grid = read_map(physical_map)
    pixels = np.where(grid.occupied[::-1], 0, 254).astype(np.uint8)
    height, width = pixels.shape
    edge = round((EXTENSION_EDGE_X - grid.origin[0]) / grid.resolution)
    pixels[:, :edge] = 0
    (workdir / 'planning.pgm').write_bytes(
        f'P5\n{width} {height}\n255\n'.encode() + pixels.tobytes(),
    )
    planning_map = workdir / 'planning.yaml'
    planning_map.write_text(physical_map.read_text().replace('e2e_map.pgm', 'planning.pgm'))
    extra = workdir / 'extension.yaml'
    extra.write_text(
        'daifuku_navigation:\n  vi_planner:\n    ros__parameters:\n'
        '      map_penalty_radius: 0.0\n      map_extension_radius: 2.0\n'
        '      goal_retry_limit: 0\n',
    )
    return physical_map, suite.navigation_stack(physical_map, {
        'map': str(planning_map), 'extra_params_file': str(extra),
    })


class TestMapExtension(suite.NavigationProbe):

    def test_expanded_occupancy_cannot_be_a_goal(self) -> None:
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60))
        self.seed_localization()
        target_in_extension = (START[0], START[1] + 1.5)
        handle = self.wait_future(
            self.navigate.send_goal_async(self.goal(*target_in_extension)), 20, 'outside goal',
        )
        if handle.accepted:
            result = self.wait_future(handle.get_result_async(), 30, 'outside goal refused')
            self.assertEqual(result.status, GoalStatus.STATUS_ABORTED)
        self.assert_stays_stopped('with a goal in the extension')
        assert self.truth is not None
        self.assertLess(self.truth.pose.pose.position.x, EXTENSION_EDGE_X)


@launch_testing.post_shutdown_test()
class TestMapExtensionExit(suite.TestProcessesExit):
    """走行中と終了時の異常終了を検出する."""
