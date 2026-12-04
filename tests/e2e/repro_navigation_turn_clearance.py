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
"""回避時の0.20 m未達を切り分ける。READMEの個別コマンドで実行する."""

from pathlib import Path
import tempfile

from launch import LaunchDescription
import launch_testing
import pytest

import test_navigation_e2e as suite
import test_navigation_obstacle_e2e as obstacle_suite
from world import START, write_map


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='synthetic LiDAR obstacle')
def generate_test_description() -> LaunchDescription:
    TestTurnClearance.map_yaml = write_map(Path(tempfile.mkdtemp(prefix='daifuku_turn_')))
    return suite.navigation_stack(TestTurnClearance.map_yaml)


class TestTurnClearance(obstacle_suite.ObstacleProbe):
    # 横からは 0.317 m 離れている。定位置で90度左旋回すると後端が 0.140 m まで近づく。
    obstacle = (START[0], START[1] - 0.56, 0.09)

    def test_e2e06_turn_keeps_full_footprint_clear(self) -> None:
        self.assert_avoids_circle((START[0], START[1] + 2.0))


@launch_testing.post_shutdown_test()
class TestTurnExit(suite.TestProcessesExit):
    """走行と終了を通してプロセスの異常終了を検出する."""
