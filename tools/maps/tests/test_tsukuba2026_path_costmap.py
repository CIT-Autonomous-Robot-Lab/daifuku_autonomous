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

"""車道側地図と、経路線から作ったコスト地図の契約を検査する."""

from pathlib import Path
from typing import Final

import numpy as np
from PIL import Image
import yaml

MAPS: Final = (
    Path(__file__).resolve().parents[3] / 'src/daifuku_maps/maps/tsukuba2026'
)


def test_path_costmap_keeps_roadway_passability_and_steps_outside_zero_band() -> None:
    road = yaml.safe_load(
        (MAPS / 'tsukuba2026_navigation_roadway_side_only_030m.yaml').read_text(encoding='utf-8')
    )
    cost = yaml.safe_load(
        (MAPS / 'tsukuba2026_path_costmap_030m.yaml').read_text(encoding='utf-8')
    )
    assert (cost['origin'], cost['resolution']) == (road['origin'], road['resolution'])
    with Image.open(MAPS / road['image']) as occupancy, Image.open(MAPS / cost['image']) as image:
        assert image.mode == 'L' and image.size == occupancy.size
        pixels = np.asarray(image)
        free = (255 - np.asarray(occupancy)) / 255 < road['free_thresh']
        np.testing.assert_array_equal(pixels == 255, ~free)
        # 原図の直線部 (行 4806〜4811、列 1431〜1434) を横断する。
        assert pixels[801, 233:244].tolist() == [255, 42, 21, 6, 0, 0, 0, 6, 21, 42, 255]
        # 別の断面では中心から 7 セル先まで通行可能で、上限に達した後も確認できる。
        assert pixels[1023:1015:-1, 286].tolist() == [0, 0, 6, 21, 42, 60, 60, 60]
        assert pixels[free].max() == 60
