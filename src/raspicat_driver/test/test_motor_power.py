# Copyright 2026 Keita Sekiguchi / nop
#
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

"""モータ電源を切れなかったときの SetBool 応答を、GPIO を触らずに確認する."""

from importlib import import_module
from importlib.util import find_spec
import math
import sys
from types import ModuleType

from geometry_msgs.msg import Twist
import pytest
import rclpy
from std_msgs.msg import Bool
from std_srvs.srv import SetBool


@pytest.fixture
def driver_module(monkeypatch: pytest.MonkeyPatch) -> ModuleType:
    monkeypatch.setenv('ROS_DOMAIN_ID', '77')
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    if find_spec('raspimouse_msgs') is None:
        # 構成テスト用の ROS CI には外部パッケージがなく、ここでは周辺 I/O を起動しない。
        messages = ModuleType('raspimouse_msgs.msg')
        messages.Leds = messages.Switches = Bool
        monkeypatch.setitem(sys.modules, 'raspimouse_msgs.msg', messages)
    return import_module('raspicat_driver.node')


class MotorEnable:

    def __init__(self, fail: bool) -> None:
        self.fail = fail
        self.enabled = True

    def set_value(self, index: int, level: int) -> None:
        if self.fail:
            raise OSError('GPIO write failed')
        self.enabled = bool(level)


class WheelClock:

    def __init__(self) -> None:
        self.frequency = 10.0

    def stop(self) -> None:
        self.frequency = 0.0

    def set_frequency(self, frequency: float) -> None:
        self.frequency = frequency


@pytest.mark.parametrize('gpio_failure', [False, True])
def test_motor_off_service_reports_actual_gpio_result(
    driver_module: ModuleType, gpio_failure: bool,
) -> None:
    rclpy.init()
    node = driver_module.RaspicatDriver()
    gpio = MotorEnable(gpio_failure)
    node._hardware.gpio = gpio
    node._motor_power = True
    node._commanded = (0.4, 0.0)
    node._target_omega = [4.0, 4.0]
    try:
        response = node._on_motor_power(SetBool.Request(data=False), SetBool.Response())

        assert response.success is not gpio_failure
        assert gpio.enabled is gpio_failure
        assert node._motor_power is gpio_failure
        assert node._target_omega == [0.0, 0.0]
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(('linear', 'angular'), [(math.nan, 0.0), (0.1, math.inf)])
def test_nonfinite_velocity_stops_both_wheel_clocks(
    driver_module: ModuleType, linear: float, angular: float,
) -> None:
    rclpy.init()
    node = driver_module.RaspicatDriver()
    clocks = [WheelClock(), WheelClock()]
    node._hardware.clocks = clocks
    command = Twist()
    command.linear.x = linear
    command.angular.z = angular
    try:
        node._load_parameters()
        node._on_cmd_vel(command)

        assert [clock.frequency for clock in clocks] == [0.0, 0.0]
        assert node._commanded == (0.0, 0.0)
    finally:
        node.destroy_node()
        rclpy.shutdown()
