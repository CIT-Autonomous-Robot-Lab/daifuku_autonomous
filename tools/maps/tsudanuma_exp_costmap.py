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

from math import hypot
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
MAP_SCALE: Final = 3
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
        pixels = np.array(image.convert('L'))[::-1]
    occupied_probability = (255 - pixels) / 255.0
    free = occupied_probability < source['free_thresh']
    height, width = pixels.shape
    origin_x, origin_y, _ = source['origin']
    cell = source['resolution']
    x = origin_x + (np.arange(width) + 0.5) * cell
    y = origin_y + (np.arange(height) + 0.5)[:, None] * cell

    _, route = load_waypoint_document(ROUTE)
    (start_x, start_y, _), _ = route[0]
    (end_x, end_y, _), _ = route[1]
    step = cell * MAP_SCALE
    group_y = origin_y + (np.arange(height) // MAP_SCALE + 0.5) * step
    center_x = start_x + (group_y - start_y) * (end_x - start_x) / (end_y - start_y)
    # VI の 3×3 ブロックの境界に壁を合わせ、縮小後も4セルの幅を残す。
    left = np.rint((center_x - origin_x) / step - NARROW_VI_CELLS / 2)[:, None]
    columns = np.arange(width) // MAP_SCALE
    passage = (left <= columns) & (columns < left + NARROW_VI_CELLS)
    test_section = (-78 < y) & (y < -31) & (-43 < x) & (x < -21)
    new_walls = test_section & ~passage & free
    pixels[new_walls] = 0
    free[new_walls] = False
    Image.fromarray(pixels[::-1]).save(NAV_MAP.with_name(navigation['image']))

    stops = np.full(pixels.shape, 255, dtype=np.uint8)
    for shade, center_y in enumerate(np.linspace(start_y, end_y, 7)[1:-1], 1):
        center_y = origin_y + round((center_y - origin_y) / cell) * cell
        zone = (np.abs(y - center_y) < STOP_DEPTH_M / 2) & test_section & passage & free
        stops[zone] = shade
    Image.fromarray(stops[::-1]).save(STOP_MASK)

    (start_x, start_y, _), _ = route[1]
    (end_x, end_y, _), _ = route[2]
    distance = hypot(end_x - start_x, end_y - start_y)
    ux, uy = (end_x - start_x) / distance, (end_y - start_y) / distance
    middle_x, middle_y = (start_x + end_x) / 2.0, (start_y + end_y) / 2.0
    along = (x - middle_x) * ux + (y - middle_y) * uy
    across = (y - middle_y) * ux - (x - middle_x) * uy
    # 60 m の本区間で 10 周期。両端の 3 m では徐々にコストを戻す。
    phase = np.clip(along + 30.0, 0.0, 60.0)
    valley = 0.90 * np.sin(2.0 * np.pi * phase / 6.0)
    blend = np.clip((33.0 - np.abs(along)) / 3.0, 0.0, 1.0)
    blend *= np.clip((8.5 - np.abs(across)) / 1.5, 0.0, 1.0)
    offset = np.maximum(np.abs(across - valley) - 0.35, 0.0)
    gradient = np.clip(offset / 1.20, 0.0, 1.0) ** 2
    costs = np.rint((1.0 - blend) + 20.0 * blend * gradient).astype(np.uint8)

    # VIP の 3×3 最大値集約後も、谷の中心セルを 0 に保つ。
    for col in range(width // MAP_SCALE):
        center_x = origin_x + (col + 0.5) * step
        progress = (center_x - middle_x) / ux
        if abs(progress) <= 30.0:
            shift = 0.90 * np.sin(2.0 * np.pi * (progress + 30.0) / 6.0)
            center_y = middle_y + uy * progress + shift / ux
            row = int((center_y - origin_y) / step)
            costs[row * MAP_SCALE:(row + 1) * MAP_SCALE,
                  col * MAP_SCALE:(col + 1) * MAP_SCALE] = 0

    cost_pixels = np.where(free, costs, 255)
    Image.fromarray(cost_pixels[::-1]).save(COST_MAP.with_name(output['image']), optimize=True)


if __name__ == '__main__':
    main()
