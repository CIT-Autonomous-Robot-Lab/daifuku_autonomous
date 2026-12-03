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
# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy>=1.24", "pillow>=10.0", "pyyaml>=6.0"]
# ///
# Run: uv run tools/maps/tsudanuma_exp_costmap.py

"""津田沼の実験用計画地図・蛇行コスト地図・停止マスクを再生成する."""

from pathlib import Path
from typing import Final

import numpy as np
from PIL import Image
import yaml

from waypoint_yaml import load_waypoint_document

MAPS: Final = Path(__file__).resolve().parents[2] / 'src/daifuku_maps'
BASE_MAP: Final = MAPS / 'maps/tsudanuma/navigation/tsudanuma-challenge_nav_corridor.yaml'
COST_MAP: Final = MAPS / 'maps/tsudanuma_exp/navigation/serpentine.yaml'
NAV_MAP: Final = COST_MAP.with_name('narrow_corridor.yaml')
STOP_MASK: Final = COST_MAP.with_name('stop_zones.pgm')
ROUTE: Final = MAPS / 'waypoints/waypoints_tsudanuma_v1.2.yaml'
VI_CELL_M: Final = 0.30
NARROW_VI_CELLS: Final = 4
STOP_DEPTH_M: Final = 1.0


class MapGeometryError(ValueError):
    """元の計画地図と実験地図の座標が一致しない."""


def main() -> None:
    """元の壁を残し、3枚を同一の画素格子で出力する."""
    source = yaml.safe_load(BASE_MAP.read_text(encoding='utf-8'))
    output = yaml.safe_load(COST_MAP.read_text(encoding='utf-8'))
    navigation = yaml.safe_load(NAV_MAP.read_text(encoding='utf-8'))
    if (navigation | {'image': source['image']} != source
            or (source['resolution'], source['origin']) != (output['resolution'], output['origin'])):
        raise MapGeometryError('元の計画地図と実験地図の座標・占有判定を揃えてください')
    with Image.open(BASE_MAP.with_name(source['image'])) as image:
        pixels = np.array(image.convert('L'))
    occupied_probability = (255 - pixels) / 255.0
    free = occupied_probability < source['free_thresh']
    height, width = pixels.shape
    origin_x, origin_y, _ = source['origin']
    cell = source['resolution']
    x = origin_x + (np.arange(width) + 0.5) * cell
    y = origin_y + (height - np.arange(height) - 0.5)[:, None] * cell

    _, route = load_waypoint_document(ROUTE)
    (start_x, start_y, _), _ = route[0]
    (end_x, end_y, _), _ = route[1]
    scale = round(VI_CELL_M / cell)
    group_y = origin_y + ((height - 1 - np.arange(height)) // scale + 0.5) * VI_CELL_M
    center_x = start_x + (group_y - start_y) * (end_x - start_x) / (end_y - start_y)
    # VI の 3×3 ブロックの境界に壁を合わせ、縮小後も4セルの幅を残す。
    left = np.rint((center_x - origin_x) / VI_CELL_M - NARROW_VI_CELLS / 2)[:, None]
    columns = np.arange(width) // scale
    passage = (left <= columns) & (columns < left + NARROW_VI_CELLS)
    test_section = (-78 < y) & (y < -31) & (-43 < x) & (x < -21)
    new_walls = test_section & ~passage & free
    pixels[new_walls] = 0
    free[new_walls] = False
    Image.fromarray(pixels).save(NAV_MAP.with_name(navigation['image']))

    stops = np.full(pixels.shape, 255, dtype=np.uint8)
    for shade, center_y in enumerate(np.linspace(start_y, end_y, 7)[1:-1], 1):
        center_y = origin_y + round((center_y - origin_y) / cell) * cell
        zone = (np.abs(y - center_y) < STOP_DEPTH_M / 2) & test_section & passage & free
        stops[zone] = shade
    Image.fromarray(stops).save(STOP_MASK)

    (south_x, south_y, _), _ = route[2]
    (north_x, north_y, _), _ = route[3]
    baseline = south_x + (y - south_y) * (north_x - south_x) / (north_y - south_y)
    # 60 m の本区間で 10 周期。両端の 3 m では徐々にコストを戻す。
    phase = np.clip(y + 38.0, 0.0, 60.0)
    valley = baseline + 0.90 * np.sin(2.0 * np.pi * phase / 6.0)
    longitudinal = np.clip(np.minimum(y + 41.0, 25.0 - y) / 3.0, 0.0, 1.0)
    lateral = np.clip((8.5 - np.abs(x - baseline)) / 1.5, 0.0, 1.0)
    offset = np.maximum(np.abs(x - valley) - 0.35, 0.0)
    gradient = np.clip(offset / 1.9, 0.0, 1.0) ** 2
    costs = 1.0 + np.rint(253.0 * longitudinal * lateral * gradient)
    cost_pixels = np.where(free, costs, 255).astype(np.uint8)
    Image.fromarray(cost_pixels).save(COST_MAP.with_name(output['image']), optimize=True)


if __name__ == '__main__':
    main()
