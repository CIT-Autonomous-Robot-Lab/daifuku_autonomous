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

from pathlib import Path
import runpy

import pytest


@pytest.mark.parametrize('first,second,expected', [
    ('TUNE_STOP_ZONE', 'TUNE_TELEOP_ON', [1568, 0, 1568, 0, 1397, 1976, 0]),
    ('TUNE_TELEOP_ON', 'TUNE_STOP_ZONE', [1397, 1976, 0, 1568, 0, 1568, 0]),
])
def test_overlapping_stop_and_mode_notifications_both_play(
    first: str, second: str, expected: list[int],
) -> None:
    source = Path(__file__).resolve().parents[1] / 'src/joy_buttons.py'
    audio = runpy.run_path(str(source))
    player = audio['TunePlayer']()
    player.start(audio[first], 0.0)
    player.start(audio[second], 0.005)

    notes = []
    for tick in range(1, 100):
        changed, frequency = player.update(tick / 100)
        if changed:
            notes.append(frequency)

    assert notes == expected
    assert not player.playing
