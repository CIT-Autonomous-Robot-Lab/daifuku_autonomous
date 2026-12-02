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

"""津田沼の蛇行コスト実験用の公開入口."""

import os
import sys

from launch import LaunchDescription

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from daifuku_bringup_launch.composition import generate_navigation  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    """場所を tsudanuma_exp に固定する."""
    return generate_navigation('tsudanuma_exp')
