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
"""地図拡張帯から物理的に開いている自由領域へ発進しない症状を切り分ける."""

from launch import LaunchDescription
import launch_testing
import pytest

import test_navigation_e2e as suite
import test_navigation_map_extension_e2e as extension
from world import START


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='synthetic planning map and scan geometry differ')
def generate_test_description() -> LaunchDescription:
    TestExtensionExit.map_yaml, stack = extension.extension_stack()
    return stack


class TestExtensionExit(suite.NavigationProbe):

    def test_leaves_extended_occupancy_for_free_goal(self) -> None:
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60))
        self.seed_localization()
        target = (2.6, START[1])
        handle = self.start_driving(target)
        self.assert_arrives(handle, target, timeout=90)


@launch_testing.post_shutdown_test()
class TestExtensionProcessesExit(suite.TestProcessesExit):
    """復帰試験の終了時もプロセスが正常に終わる."""
