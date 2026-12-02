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

"""津田沼の既存回廊から蛇行コスト地図を再生成する."""

from pathlib import Path
from typing import Final

import numpy as np
from PIL import Image
import yaml

from waypoint_yaml import load_waypoint_document

MAPS: Final = Path(__file__).resolve().parents[2] / 'src/daifuku_maps'
BASE_MAP: Final = MAPS / 'maps/tsudanuma/navigation/tsudanuma-challenge_nav_corridor.yaml'
COST_MAP: Final = MAPS / 'maps/tsudanuma_exp/navigation/serpentine.yaml'
ROUTE: Final = MAPS / 'waypoints/waypoints_tsudanuma_v1.2.yaml'


class MapGeometryError(ValueError):
    """元の計画地図と実験地図の座標が一致しない."""


def main() -> None:
    """元の自由セルだけにコストを割り当て、座標と壁を保つ."""
    source = yaml.safe_load(BASE_MAP.read_text(encoding='utf-8'))
    output = yaml.safe_load(COST_MAP.read_text(encoding='utf-8'))
    if (source['resolution'], source['origin']) != (output['resolution'], output['origin']):
        raise MapGeometryError('元の計画地図と実験地図の解像度・原点を揃えてください')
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
    pixels = np.where(free, costs, 255).astype(np.uint8)
    Image.fromarray(pixels).save(COST_MAP.with_name(output['image']), optimize=True)


if __name__ == '__main__':
    main()
