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
"""走行中の手動介入でゴールを取り消さず、解除後に同じゴールへ向かう."""

from pathlib import Path
import tempfile
import time

from geometry_msgs.msg import Twist
from launch import LaunchDescription
import launch_testing
import pytest
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool

import test_navigation_e2e as suite
from world import write_map


@pytest.mark.launch_test
@pytest.mark.skipif(suite.GAZEBO, reason='fake robot scan fault')
def generate_test_description() -> LaunchDescription:
    TestTeleopHandoff.map_yaml = write_map(Path(tempfile.mkdtemp(prefix='daifuku_handoff_')))
    return suite.navigation_stack(TestTeleopHandoff.map_yaml)


class TestTeleopHandoff(suite.NavigationProbe):

    def test_manual_override_keeps_goal_and_releases_only_with_valid_navigation(self) -> None:
        modes: list[bool] = []
        smoother_commands: list[Twist] = []
        teleop_at = 0.0

        def observe_teleop(_: Twist) -> None:
            nonlocal teleop_at
            teleop_at = time.monotonic()

        self.node.create_subscription(
            Bool, 'joy_teleop/enabled', lambda msg: modes.append(msg.data),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.node.create_subscription(Twist, 'cmd_vel_smooth', smoother_commands.append, 10)
        self.node.create_subscription(Twist, 'cmd_vel_teleop', observe_teleop, 10)
        self.spin_until(
            lambda: bool(modes) and not modes[-1] and self.joy.get_subscription_count() > 0,
            15, 'teleop initially disabled and joystick connected',
        )
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        timer = self.node.create_timer(0.05, lambda: self.joy.publish(joy))
        self.addCleanup(self.node.destroy_timer, timer)
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60))
        self.seed_localization()

        def set_mode(enabled: bool) -> None:
            joy.buttons[6] = 1  # START long press
            self.spin_until(lambda: modes[-1] == enabled, 5, f'teleop enabled={enabled}')
            joy.buttons[6] = 0

        target = suite.GOAL
        handle = self.start_driving(target)
        result = handle.get_result_async()
        set_mode(True)
        smoother_commands.clear()
        self.assert_stays_stopped('with neutral manual input taking priority')
        self.assertTrue(any(cmd != Twist() for cmd in smoother_commands),
                        'autonomous commands were not competing for the mux')
        self.assertEqual(self.last_command, Twist())
        self.assertFalse(result.done(), 'manual override ended the navigation goal')

        set_mode(False)
        self.spin_until(lambda: self.truth_speed() > 0.05, 10, 'autonomy after manual release')

        set_mode(True)
        self.inject(fault_scan_drop=True)
        self.assert_stays_stopped('before releasing manual input without scans')
        set_mode(False)
        self.spin_until(
            lambda: time.monotonic() - teleop_at > 0.5,
            10, 'manual commands and mux priority expired',
        )
        self.assert_stays_stopped('after manual release without scans')
        self.assertFalse(result.done(), 'temporary scan loss ended the navigation goal')

        self.set_faults(fault_scan_drop=False)
        self.assert_arrives(handle, target, timeout=120)


@launch_testing.post_shutdown_test()
class TestTeleopHandoffExit(suite.TestProcessesExit):
    """走行中と終了時の異常終了を検出する."""
