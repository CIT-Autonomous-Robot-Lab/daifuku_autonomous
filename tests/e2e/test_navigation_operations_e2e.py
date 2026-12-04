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

from launch import LaunchDescription
import launch_testing
import launch_testing.asserts
from nav_msgs.msg import Path as Route
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, Empty, Int32, Int32MultiArray, String

import test_navigation_e2e as suite
from world import START, write_map

WAYPOINT_STOP = (2.0, 0.5)
WAYPOINT_FINISH = (3.5, 0.5)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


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

    def start_from_panel(
        self, destination: tuple[float, float], states: list[int],
    ) -> None:
        """順路を開始してからパネル役のROSノードごと切断する."""
        panel = rclpy.create_node('e2e_waypoint_panel')
        reports: list[String] = []
        report_subscription = self.node.create_subscription(
            String, 'waypoint/status', reports.append, LATCHED,
        )
        try:
            route_pub = panel.create_publisher(Route, 'waypoint/route', LATCHED)
            stops_pub = panel.create_publisher(Int32MultiArray, 'waypoint/stops', LATCHED)
            start = panel.create_publisher(Empty, 'waypoint/start', 10)
            self.spin_until(
                lambda: all(
                    publisher.get_subscription_count() > 0
                    for publisher in (route_pub, stops_pub, start)
                ),
                10, 'panel publishers discovered',
            )
            stops_pub.publish(Int32MultiArray(data=[0]))
            route = Route()
            route.header.frame_id = 'map'
            route.poses = [self.goal(*point).pose for point in (WAYPOINT_STOP, destination)]
            reports.clear()
            route_pub.publish(route)
            self.spin_until(
                lambda: any(msg.data == 'Route received: 2 waypoint(s)' for msg in reports),
                10, 'waypoint route accepted',
            )
            states.clear()
            start.publish(Empty())
            self.spin_until(lambda: -1 in states, 10, 'runner started the first segment')
        finally:
            panel.destroy_node()
            self.node.destroy_subscription(report_subscription)
        self.spin_until(
            lambda: self.node.count_publishers('waypoint/route') == 0,
            10, 'panel route publisher disconnected',
        )

    def assert_paused_at_stop(self, states: list[int]) -> None:
        self.spin_until(lambda: bool(states) and states[-1] == 1, 60, 'next waypoint on hold')
        self.assert_stays_stopped('at waypoint stop')
        self.assert_near(WAYPOINT_STOP)

    def test_e2e05_b_resumes_disconnected_route_but_not_canceled_route(self) -> None:
        states: list[int] = []
        readiness: list[bool] = []
        resume_requests: list[Empty] = []
        self.node.create_subscription(
            Int32, 'waypoint/next', lambda msg: states.append(msg.data), LATCHED,
        )
        self.node.create_subscription(
            Bool, 'waypoint/ready', lambda msg: readiness.append(msg.data), LATCHED,
        )
        self.node.create_subscription(Empty, 'waypoint/resume', resume_requests.append, 10)
        self.spin_until(
            lambda: bool(readiness) and readiness[-1]
            and self.joy.get_subscription_count() > 0
            and self.node.count_publishers('waypoint/resume') == 1,
            60, 'runner ready and joystick connected',
        )
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        timer = self.node.create_timer(0.05, lambda: self.joy.publish(joy))
        self.addCleanup(self.node.destroy_timer, timer)
        self.seed_localization()

        self.start_from_panel(WAYPOINT_FINISH, states)
        self.assert_paused_at_stop(states)
        states.clear()
        joy.buttons[1] = 1  # B
        self.spin_until(lambda: bool(resume_requests), 5, 'B reached the resume topic')
        joy.buttons[1] = 0
        self.spin_until(
            lambda: -1 in states and states[-1] == 0, 60, 'B-resumed segment completed',
        )
        self.assert_stays_stopped('after resumed route')
        self.assert_near(WAYPOINT_FINISH)

        self.start_from_panel(START[:2], states)
        self.assert_paused_at_stop(states)
        cancel = self.node.create_publisher(Empty, 'waypoint/cancel', 10)
        self.spin_until(lambda: cancel.get_subscription_count() > 0, 10, 'cancel connected')
        states.clear()
        cancel.publish(Empty())
        self.spin_until(lambda: bool(states) and states[-1] == 0, 10, 'paused route canceled')
        resume_requests.clear()
        states.clear()
        joy.buttons[1] = 1
        self.spin_until(lambda: bool(resume_requests), 5, 'B still reaches the resume topic')
        joy.buttons[1] = 0
        self.assert_stays_stopped('after B on canceled route')
        self.assertNotIn(-1, states, 'B started a canceled route')
        self.assert_near(WAYPOINT_STOP)
        self.assert_no_collision()


@launch_testing.post_shutdown_test()
class TestOperationsExit(suite.TestProcessesExit):
    """異常終了を従来のナビゲーション E2E と同じ条件で検出する."""
