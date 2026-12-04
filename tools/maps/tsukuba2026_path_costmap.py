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
# dependencies = ["numpy>=1.24", "pillow>=10", "pyyaml>=6", "scipy>=1.10", "scikit-image==0.26.0"]
# ///
# Run: uv run tools/maps/tsukuba2026_path_costmap.py

"""車道側の占有地図と、経路線に沿う 0.30 m のコスト地図を再生成する."""

from pathlib import Path
from typing import Final

import numpy as np
from numpy.typing import NDArray
from PIL import Image
from scipy.ndimage import distance_transform_edt
from skimage.morphology import skeletonize
import yaml

MAPS: Final = (
    Path(__file__).resolve().parents[2] / 'src/daifuku_maps/maps/tsukuba2026'
)
OCCUPANCY: Final = MAPS / 'tsukuba2026_navigation_roadway_side_only_030m.yaml'
COSTMAP: Final = MAPS / 'tsukuba2026_path_costmap_030m.yaml'
SCALE: Final = 6
LATERAL_COSTS: Final = (0, 0, 6, 21, 42, 60)


class MapGeometryError(ValueError):
    """原図・経路線・出力設定が同じ地図を表さない."""


def load_pgm(path: Path) -> NDArray[np.uint8]:
    """8 bit のグレースケール原図を読む."""
    with Image.open(path) as image:
        if image.mode != 'L':
            raise MapGeometryError(f'8 bit グレースケール画像が必要です: {path}')
        return np.array(image, dtype=np.uint8)


def main() -> None:
    """経路線の中心までの距離に応じて、自由セルだけにコストを付ける."""
    occupancy = yaml.safe_load(OCCUPANCY.read_text(encoding='utf-8'))
    costmap = yaml.safe_load(COSTMAP.read_text(encoding='utf-8'))
    if (occupancy['origin'], occupancy['resolution']) != (
        costmap['origin'], costmap['resolution'],
    ) or occupancy['resolution'] != 0.30:
        raise MapGeometryError('2 枚の出力の原点と解像度 (0.30 m) を揃えてください')
    source = load_pgm(MAPS / 'tsukuba2026_navigation_roadway_side_only_005m.pgm')
    ink = load_pgm(MAPS / 'tsukuba2026_path_centerline_005m.pgm') != 255
    height, width = source.shape
    if ink.shape != source.shape or height % SCALE or width % SCALE or not ink.any():
        raise MapGeometryError('原図と同寸で経路線のある画像が必要です')

    low = source.reshape(height // SCALE, SCALE, width // SCALE, SCALE).min(axis=(1, 3))
    free = (255 - low) / 255 < occupancy['free_thresh']
    ink_cells = ink.reshape(height // SCALE, SCALE, width // SCALE, SCALE).any(axis=(1, 3))
    if not free[ink_cells].all():
        raise MapGeometryError('0.30 m 地図で経路線が通行不可セルに重なっています')
    rows, cols = np.nonzero(ink)
    top, left = rows.min(), cols.min()
    cropped = ink[top:rows.max() + 1, left:cols.max() + 1]
    center_rows, center_cols = ((np.argwhere(skeletonize(cropped)) + [top, left]) // SCALE).T
    centerline = np.zeros(low.shape, dtype=np.bool_)
    centerline[center_rows, center_cols] = True
    distance = distance_transform_edt(~centerline)
    steps = np.minimum(distance[free], len(LATERAL_COSTS) - 1).astype(np.intp)
    costs = np.full(low.shape, 255, dtype=np.uint8)
    costs[free] = np.asarray(LATERAL_COSTS, dtype=np.uint8)[steps]

    Image.fromarray(low).save(OCCUPANCY.with_name(occupancy['image']))
    Image.fromarray(costs).save(COSTMAP.with_name(costmap['image']), optimize=True)


if __name__ == '__main__':
    main()
