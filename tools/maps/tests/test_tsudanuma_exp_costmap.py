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


def test_wp0_wp1_stop_zones_cover_the_narrow_corridor_at_both_map_resolutions() -> None:
    maps = ROOT / 'daifuku_maps/maps'
    profile = ROOT / 'daifuku_config/sites/tsudanuma_exp/overrides.yaml'
    roles = yaml.safe_load(profile.read_text(encoding='utf-8'))['site']['map']
    nav_yaml = maps / roles['navigation']
    nav = yaml.safe_load(nav_yaml.read_text(encoding='utf-8'))
    base_yaml = maps / 'tsudanuma/navigation/tsudanuma-challenge_nav_corridor.yaml'
    base = yaml.safe_load(base_yaml.read_text(encoding='utf-8'))
    with (Image.open(nav_yaml.with_name(nav['image'])) as image,
          Image.open(base_yaml.with_name(base['image'])) as original,
          Image.open(maps / roles['stop_zones']) as mask):
        pixels, before, stops = map(np.asarray, (image, original, mask))

    assert pixels.shape == stops.shape == before.shape
    assert nav | {'image': base['image']} == base
    ox, oy, _ = nav['origin']
    cell = nav['resolution']
    height, width = pixels.shape
    x = ox + (np.arange(width) + 0.5) * cell
    y = oy + (height - np.arange(height) - 0.5) * cell
    columns = (-43 < x) & (x < -21)
    rows = (-78 < y) & (y < -31)
    section = rows[:, None] & columns
    free = (255 - pixels) / 255 < nav['free_thresh']

    np.testing.assert_array_equal(pixels[~section], before[~section])
    assert np.all(pixels <= before)
    np.testing.assert_array_equal((free & section).sum(axis=1)[rows], 12)
    # VI pools 3×3 native cells from the bottom left using obstacle priority.
    pooled = (free & section)[::-1, :width // 3 * 3].reshape(
        height // 3, 3, width // 3, 3,
    ).all(axis=(1, 3))
    inner = rows[::-1].reshape(-1, 3).all(axis=1)
    np.testing.assert_array_equal(pooled[inner].sum(axis=1), 4)
    assert set(np.unique(stops)) == {1, 2, 3, 4, 5, 255}
    for shade, center_y in enumerate((-35.028, -44.628, -54.228, -63.828, -73.428), 1):
        zone = stops == shade
        expected_rows = np.abs(y - center_y) < 0.5
        assert expected_rows.sum() == 10
        np.testing.assert_array_equal(zone, free & section & expected_rows[:, None])
