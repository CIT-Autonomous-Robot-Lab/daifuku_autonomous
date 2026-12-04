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
"""偽スキャンとGazeboで共有する、閉塞通路の配置."""

from typing import Final

CENTER_X: Final = 2.1
CENTER_Y: Final = 0.5
THICKNESS_M: Final = 0.12
WIDTH_M: Final = 1.4
FRONT_X: Final = CENTER_X - THICKNESS_M / 2
