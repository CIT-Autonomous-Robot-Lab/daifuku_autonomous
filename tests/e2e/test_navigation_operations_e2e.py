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
"""公開トピックで操作する偽ロボット E2E."""

import math
from pathlib import Path
import tempfile

from action_msgs.msg import GoalStatus
from launch import LaunchDescription
import launch_testing
import launch_testing.asserts
from nav_msgs.msg import Path as Route
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, Int32, Int32MultiArray, String

import test_navigation_e2e as suite
from world import write_map

WAYPOINT_STOP = (2.0, 0.5)
WAYPOINT_FINISH = (3.5, 0.5)


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='fake robot operations E2E')
def generate_test_description() -> LaunchDescription:
    TestNavigationOperations.map_yaml = write_map(Path(tempfile.mkdtemp(prefix='daifuku_ops_')))
    return suite.navigation_stack(TestNavigationOperations.map_yaml)


class TestNavigationOperations(suite.NavigationProbe):

    def assert_near(self, target: tuple[float, float]) -> None:
        assert self.truth is not None
        p = self.truth.pose.pose.position
        self.assertLess(math.dist((p.x, p.y), target), suite.GOAL_TOLERANCE_M)

    def test_e2e05_waypoint_pause_and_resume(self) -> None:
        self.seed_localization()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        route_pub = self.node.create_publisher(Route, 'waypoint/route', latched)
        stops_pub = self.node.create_publisher(Int32MultiArray, 'waypoint/stops', latched)
        start = self.node.create_publisher(Empty, 'waypoint/start', 10)
        resume = self.node.create_publisher(Empty, 'waypoint/resume', 10)
        states: list[int] = []
        reports: list[String] = []
        ready = False

        def on_ready(msg: Bool) -> None:
            nonlocal ready
            ready = msg.data

        self.node.create_subscription(Int32, 'waypoint/next', lambda msg: states.append(
            msg.data,
        ), latched)
        self.node.create_subscription(String, 'waypoint/status', reports.append, latched)
        self.node.create_subscription(Bool, 'waypoint/ready', on_ready, latched)
        self.spin_until(
            lambda: bool(reports) and all(
                publisher.get_subscription_count() > 0
                for publisher in (route_pub, stops_pub, start, resume)
            ),
            10, 'waypoint runner discovery',
        )
        stops_pub.publish(Int32MultiArray(data=[0]))
        route = Route()
        route.header.frame_id = 'map'
        route.poses = [self.goal(*point).pose for point in (WAYPOINT_STOP, WAYPOINT_FINISH)]
        reports.clear()
        route_pub.publish(route)
        self.spin_until(
            lambda: any(msg.data == 'Route received: 2 waypoint(s)' for msg in reports),
            10, 'waypoint route accepted',
        )

        self.spin_until(lambda: ready, 60, 'waypoint runner action readiness')
        start.publish(Empty())
        self.spin_until(lambda: bool(states) and states[-1] == 1, 60, 'next waypoint on hold')
        self.assert_stays_stopped('at waypoint stop')
        self.assert_near(WAYPOINT_STOP)

        states.clear()
        resume.publish(Empty())
        self.spin_until(
            lambda: -1 in states and states[-1] == 0, 60, 'resumed segment completed',
        )
        self.assert_stays_stopped('after resumed route')
        self.assert_near(WAYPOINT_FINISH)
        self.assert_no_collision()

    def test_e2e05a_reconnected_panel_stops_a_single_goal(self) -> None:
        self.spin_until(lambda: self.truth is not None, 30, 'ground truth')
        if not self.localized():
            self.seed_localization()
        handle = self.start_driving(suite.CANCEL_GOAL)
        panel = rclpy.create_node('e2e_reconnected_cancel_panel')
        self.addCleanup(panel.destroy_node)
        cancel = panel.create_publisher(Empty, 'waypoint/cancel', 10)
        self.spin_until(lambda: cancel.get_subscription_count() > 0, 10, 'cancel subscriber')

        cancel.publish(Empty())

        result = self.wait_future(handle.get_result_async(), 10, 'cancel result')
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
        self.spin_until(
            lambda: self.last_command is not None
            and abs(self.last_command.linear.x) + abs(self.last_command.angular.z) == 0.0,
            3, 'zero velocity after cancel',
        )
        self.assert_stays_stopped('after cancel from the reconnected panel')
        self.assert_no_collision()


@launch_testing.post_shutdown_test()
class TestOperationsExit(suite.TestProcessesExit):
    """異常終了を従来のナビゲーション E2E と同じ条件で検出する."""
