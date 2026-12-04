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
"""E2E 用の小さな地図を作り、偽ロボットが同じ地図を読む."""

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image
import yaml

import barrier

RESOLUTION = 0.05
# 地図の左下。ロボットの初期位置 (START) を部屋の中に置くための値。
ORIGIN = (-1.0, -1.0)
SIZE_M = (12.0, 7.0)
START = (0.5, 0.5, 0.0)
# 機体の外形 (x_min, x_max, y_min, y_max) [m]。base_footprint 基準で x が前方。
# raspicat の URDF の衝突形状 (ボディ・駆動輪・後ろのキャスター車輪) を囲む長方形。
FOOTPRINT = (-0.33, 0.175, -0.153, 0.153)


@dataclass(frozen=True)
class Grid:
    """占有を True にした 2D 地図。行 0 が y 最小側."""

    occupied: np.ndarray
    resolution: float
    origin: tuple[float, float]


def _layout(*, corridor: bool = False) -> np.ndarray:
    width = round(SIZE_M[0] / RESOLUTION)
    height = round(SIZE_M[1] / RESOLUTION)
    occupied = np.zeros((height, width), dtype=bool)

    def box(x0: float, y0: float, x1: float, y1: float) -> None:
        i0, i1 = (round((v - ORIGIN[0]) / RESOLUTION) for v in (x0, x1))
        j0, j1 = (round((v - ORIGIN[1]) / RESOLUTION) for v in (y0, y1))
        occupied[j0:j1, i0:i1] = True

    wall = 0.2
    x_max, y_max = ORIGIN[0] + SIZE_M[0], ORIGIN[1] + SIZE_M[1]
    box(ORIGIN[0], ORIGIN[1], x_max, ORIGIN[1] + wall)
    box(ORIGIN[0], y_max - wall, x_max, y_max)
    box(ORIGIN[0], ORIGIN[1], ORIGIN[0] + wall, y_max)
    box(x_max - wall, ORIGIN[1], x_max, y_max)
    # 仕切り壁。ゴールへは上側の開口を回り込む必要がある。
    box(4.0, ORIGIN[1], 4.3, 3.5)
    # 対称性を崩して自己位置推定が一意に決まるようにする柱。
    box(1.5, 3.5, 2.0, 4.0)
    box(7.0, 0.0, 7.4, 0.6)
    box(9.0, 3.2, 9.6, 3.6)
    if corridor:
        lower = barrier.CENTER_Y - barrier.WIDTH_M / 2
        upper = barrier.CENTER_Y + barrier.WIDTH_M / 2
        box(ORIGIN[0], lower - wall, 4.3, lower)
        box(ORIGIN[0], upper, 4.3, upper + wall)
    return occupied


def write_map(directory: Path, *, corridor: bool = False) -> Path:
    """PGM と YAML を書き、YAML のパスを返す."""
    occupied = _layout(corridor=corridor)
    # PGM の行 0 は y 最大側なので上下を反転して書く。
    pixels = np.where(occupied[::-1], 0, 254).astype(np.uint8)
    pgm = directory / 'e2e_map.pgm'
    height, width = pixels.shape
    pgm.write_bytes(f'P5\n{width} {height}\n255\n'.encode() + pixels.tobytes())
    yaml = directory / 'e2e_map.yaml'
    yaml.write_text(
        f'image: {pgm.name}\nmode: trinary\nresolution: {RESOLUTION}\n'
        f'origin: [{ORIGIN[0]}, {ORIGIN[1]}, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.25\n'
    )
    return yaml


def read_map(yaml_path: Path) -> Grid:
    """合成地図と固定サイトの軸平行な地図を読む."""
    fields = yaml.safe_load(yaml_path.read_text())
    resolution = float(fields['resolution'])
    origin = [float(v) for v in fields['origin']]
    if origin[2] != 0.0:
        raise ValueError(f'{yaml_path}: raycast only supports an axis-aligned map')
    with Image.open(yaml_path.parent / fields['image']) as image:
        pixels = np.asarray(image.convert('L'))[::-1]
    occupied = (pixels if fields['negate'] else 255 - pixels) > (
        255.0 * float(fields['occupied_thresh'])
    )
    return Grid(occupied=occupied, resolution=resolution, origin=(origin[0], origin[1]))


def footprint_hits(grid: Grid, x: float, y: float, yaw: float) -> bool:
    """機体の外形が占有セルか地図の外に掛かっていれば True."""
    x0, x1, y0, y1 = FOOTPRINT
    step = grid.resolution * 0.5
    u, v = np.meshgrid(np.arange(x0, x1 + step, step), np.arange(y0, y1 + step, step))
    c, s = np.cos(yaw), np.sin(yaw)
    i = np.floor((x + c * u - s * v - grid.origin[0]) / grid.resolution).astype(int)
    j = np.floor((y + s * u + c * v - grid.origin[1]) / grid.resolution).astype(int)
    height, width = grid.occupied.shape
    inside = (i >= 0) & (i < width) & (j >= 0) & (j < height)
    return not inside.all() or bool(grid.occupied[j, i].any())


def raycast(grid: Grid, x: float, y: float, angles: np.ndarray, max_range: float) -> np.ndarray:
    """各角度で最初に当たる占有セルまでの距離。当たらなければ inf."""
    steps = np.arange(0.0, max_range, grid.resolution * 0.5)
    xs = x + np.cos(angles)[:, None] * steps[None, :]
    ys = y + np.sin(angles)[:, None] * steps[None, :]
    i = np.floor((xs - grid.origin[0]) / grid.resolution).astype(int)
    j = np.floor((ys - grid.origin[1]) / grid.resolution).astype(int)
    height, width = grid.occupied.shape
    inside = (i >= 0) & (i < width) & (j >= 0) & (j < height)
    hit = np.zeros_like(inside)
    hit[inside] = grid.occupied[j[inside], i[inside]]
    # 地図の外も壁として扱い、光線が無限に伸びないようにする。
    hit |= ~inside
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
    return np.where(first >= 0, steps[np.maximum(first, 0)], np.inf)
