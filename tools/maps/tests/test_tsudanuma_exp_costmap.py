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


def test_experimental_costmap_keeps_walls_and_confines_gradient_to_wp1_wp2() -> None:
    maps = ROOT / 'daifuku_maps/maps'
    profile = ROOT / 'daifuku_config/sites/tsudanuma_exp/overrides.yaml'
    site = yaml.safe_load(profile.read_text(encoding='utf-8'))
    roles = site['site']['map']
    vi = site['daifuku_navigation']['vi_planner']['ros__parameters']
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
        effective_costs = pixels[free] * vi['costmap_multiplier']
        assert (effective_costs.min(), effective_costs.max()) == (0, 60)
        rows, cols = np.nonzero(free & (pixels != 1))
        origin_x, origin_y, _ = experiment['origin']
        cell = experiment['resolution']
        x = origin_x + (cols + 0.5) * cell
        y = origin_y + (pixels.shape[0] - rows - 0.5) * cell
        assert np.all((-3 < x) & (x < 64) & (-93 < y) & (y < -74))
        # 改変が区間全体にあり、一端だけの孤立した谷ではない。
        assert x.min() < 2 and x.max() > 59

        scale = vi['map_scale']
        height, width = pixels.shape
        blocks = pixels[::-1][:height // scale * scale, :width // scale * scale]
        coarse = blocks.reshape(height // scale, scale, width // scale, scale).max(axis=(1, 3))
        cx = origin_x + (np.arange(coarse.shape[1]) + 0.5) * cell * scale
        core = (1 < cx) & (cx < 60)
        assert (coarse[:, core] == 0).any(axis=0).all()
