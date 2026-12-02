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

"""津田沼の占有地図と、配信されるコスト地図の契約を検査する."""

from pathlib import Path

import numpy as np
from PIL import Image
import yaml

ROOT = Path(__file__).resolve().parents[3] / 'src'


def test_experimental_costmap_keeps_walls_and_confines_gradient_to_wp2_wp3() -> None:
    maps = ROOT / 'daifuku_maps/maps'
    profile = ROOT / 'daifuku_config/sites/tsudanuma_exp/overrides.yaml'
    roles = yaml.safe_load(profile.read_text(encoding='utf-8'))['site']['map']
    occupancy = maps / roles['navigation']
    costmap = maps / roles['costmap']
    original = yaml.safe_load(occupancy.read_text(encoding='utf-8'))
    experiment = yaml.safe_load(costmap.read_text(encoding='utf-8'))
    assert (experiment['origin'], experiment['resolution']) == (
        original['origin'], original['resolution'],
    )
    with (Image.open(occupancy.parent / original['image']) as base,
          Image.open(costmap.parent / experiment['image']) as cost):
        assert cost.mode == 'L' and cost.size == base.size
        free = (255 - np.asarray(base)) / 255 < original['free_thresh']
        pixels = np.asarray(cost)
        np.testing.assert_array_equal(pixels == 255, ~free)
        assert (pixels[free].min(), pixels[free].max()) == (1, 254)
        rows, cols = np.nonzero((pixels > 1) & (pixels < 255))
        origin_x, origin_y, _ = experiment['origin']
        cell = experiment['resolution']
        x = origin_x + (cols + 0.5) * cell
        y = origin_y + (pixels.shape[0] - rows - 0.5) * cell
        assert np.all((81 < x) & (x < 100) & (-41 < y) & (y < 25))
