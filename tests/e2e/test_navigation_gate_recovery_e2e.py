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
"""位置を失った停止ゲートは、位置が戻っただけでは走行を再開しない."""

from geometry_msgs.msg import Twist
from launch import LaunchDescription
import launch_testing
from nav_msgs.msg import Odometry
import pytest
from sensor_msgs.msg import Joy

import test_navigation_e2e as suite
import test_navigation_stop_zone_e2e as zone


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='fake robot odometry fault')
def generate_test_description() -> LaunchDescription:
    TestGateRecovery.map_yaml, mask = zone.stop_zone_map()
    return suite.navigation_stack(TestGateRecovery.map_yaml, {'stop_zone_mask': str(mask)})


class TestGateRecovery(suite.NavigationProbe):

    def test_position_loss_requires_b_after_odometry_returns(self) -> None:
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60), 'navigate_to_pose server')
        nav_commands: list[Twist] = []
        mux_commands: list[Twist] = []
        self.node.create_subscription(Twist, 'cmd_vel_nav', nav_commands.append, 10)
        self.node.create_subscription(Twist, 'cmd_vel_mux', mux_commands.append, 10)
        self.spin_until(
            lambda: self.joy.get_subscription_count() > 0
            and self.node.count_subscribers('waypoint/resume') == 2,
            15, 'joystick and gate connected',
        )
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        timer = self.node.create_timer(0.05, lambda: self.joy.publish(joy))
        self.addCleanup(self.node.destroy_timer, timer)
        self.seed_localization()

        # The route stays on the background of the mask, not in the painted stop zone.
        target = (0.5, 2.8)
        handle = self.start_driving(target)
        result = handle.get_result_async()
        self.inject(fault_odom_drop=True)
        self.assert_stops('after odometry loss with the mask active')
        self.assert_stays_stopped('while odometry is missing')

        nav_commands.clear()
        self.set_faults(fault_odom_drop=False)
        self.spin_until(
            lambda: any(cmd != Twist() for cmd in nav_commands),
            15, 'nonzero planner output after odometry returned',
        )
        mux_commands.clear()

        def assert_outside_zone(truth: Odometry) -> None:
            self.assertLess(truth.pose.pose.position.x, zone.ZONE_X[0])

        self.assert_stays_stopped('before B after recovery', assert_outside_zone)
        self.assertTrue(mux_commands, 'no mux commands to verify gate output')
        self.assertTrue(all(cmd == Twist() for cmd in mux_commands))
        self.assertFalse(result.done(), 'original navigation goal terminated during the hold')

        joy.buttons[1] = 1
        self.spin_until(lambda: self.truth_speed() > 0.05, 10, 'motion after B')
        joy.buttons[1] = 0
        self.assert_arrives(handle, target, timeout=60)


@launch_testing.post_shutdown_test()
class TestGateRecoveryExit(suite.TestProcessesExit):
    """走行中と終了時の異常終了を検出する."""
