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
"""閉塞中の再発進を切り分ける。READMEの個別コマンドで実行する."""

import math
import os
from pathlib import Path
import tempfile

from launch import LaunchDescription
import launch_testing
from nav_msgs.msg import Odometry
import pytest
from std_srvs.srv import SetBool

import barrier
import test_navigation_e2e as suite
from world import FOOTPRINT, START, write_map

GAZEBO_BARRIER = suite.GAZEBO and os.environ.get('E2E_GAZEBO_BARRIER') == '1'


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO and not GAZEBO_BARRIER, reason='requires the barrier world')
def generate_test_description() -> LaunchDescription:
    if GAZEBO_BARRIER:
        TestBlockedNavigation.map_yaml = Path(os.environ['E2E_GAZEBO_WORK']) / 'e2e_map.yaml'
    else:
        work = Path(tempfile.mkdtemp(prefix='daifuku_blocked_'))
        TestBlockedNavigation.map_yaml = write_map(work, corridor=True)
    return suite.navigation_stack(TestBlockedNavigation.map_yaml)


class TestBlockedNavigation(suite.NavigationProbe):
    blocked: bool = False
    crossed_barrier: tuple[float, float, float] | None = None

    @classmethod
    def _on_truth(cls, msg: Odometry) -> None:
        super()._on_truth(msg)
        if not cls.blocked or cls.crossed_barrier is not None:
            return
        pose = msg.pose.pose
        yaw = suite.yaw_of(pose.orientation)
        x0, x1, y0, y1 = FOOTPRINT
        front = max(u * math.cos(yaw) - v * math.sin(yaw) for u in (x0, x1) for v in (y0, y1))
        if pose.position.x + front >= barrier.FRONT_X:
            cls.crossed_barrier = (pose.position.x, pose.position.y, yaw)

    def test_reaches_the_same_goal_after_the_corridor_opens(self) -> None:
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60))
        self.seed_localization()
        if GAZEBO_BARRIER:
            motor = self.node.create_client(SetBool, 'motor_power')
            self.assertTrue(motor.wait_for_service(timeout_sec=10))
            reply = self.wait_future(motor.call_async(SetBool.Request(data=True)), 10, 'sim power')
            self.assertTrue(reply.success, reply.message)
        else:
            self.inject(fault_barrier=True)
        type(self).blocked = True

        target = (3.3, START[1])
        handle = self.start_driving(target)
        result = handle.get_result_async()
        # The approach itself can take longer than the generic 3 s braking window.
        self.spin_until(self.truth_stopped, 15, 'standing before the blocked corridor')
        self.assert_stays_stopped(
            'behind the barrier', duration=120.0 if GAZEBO_BARRIER else 3.0,
        )
        self.assertIsNone(self.crossed_barrier, 'footprint hit the closed barrier')
        self.assert_no_collision()
        self.assertFalse(result.done(), 'the blocked goal terminated instead of waiting')

        if GAZEBO_BARRIER:
            work = self.map_yaml.parent
            (work / 'barrier.open').touch()
            self.spin_until(
                lambda: (work / 'barrier.removed').exists(), 30, 'Gazebo removed barrier',
            )
        else:
            self.set_faults(fault_barrier=False)
        type(self).blocked = False
        self.assert_arrives(handle, target, timeout=120)


@launch_testing.post_shutdown_test()
class TestBlockedExit(suite.TestProcessesExit):
    """閉塞試験の終了時もプロセスが正常に終わる."""
