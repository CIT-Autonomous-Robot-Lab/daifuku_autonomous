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
"""Read the stop mask in the planning map's pixel grid."""

from collections.abc import Mapping
from dataclasses import dataclass
from math import cos, floor, isfinite, sin
from pathlib import Path
import re
from typing import BinaryIO, Final, NewType

import yaml


ZoneId = NewType('ZoneId', int)
BACKGROUND: Final = ZoneId(0)
_GAP: Final = rb'(?:\s|#[^\n]*\n)+'
_PGM_HEADER: Final = re.compile(
    rb'(P[25])' + _GAP + rb'([0-9]+)' + _GAP + rb'([0-9]+)' + _GAP
    + rb'([0-9]+)(?:\r\n|\s)',
)
_PAINT: Final = re.compile(rb'[^\xff]+')


class StopMaskError(ValueError):
    """The mask or its reference map is invalid."""


def _pgm_header(stream: BinaryIO, path: Path) -> tuple[bytes, int, int, int]:
    header = _PGM_HEADER.match(stream.read(8192))
    if header is None:
        raise StopMaskError(f'{path}: expected a P2 or P5 PGM header')
    mode, *fields = header.groups()
    width, height, maxval = map(int, fields)
    if width <= 0 or height <= 0 or not 1 <= maxval <= 65535:
        raise StopMaskError(f'{path}: invalid PGM dimensions or maxval')
    stream.seek(header.end())
    return mode, width, height, maxval


def _label(pixels: bytes, width: int) -> dict[int, ZoneId]:
    labels: dict[int, ZoneId] = {}
    next_id = 0
    for run in _PAINT.finditer(pixels):
        for seed in range(run.start(), run.end()):
            if seed in labels:
                continue
            next_id += 1
            zone = ZoneId(next_id)
            shade = pixels[seed]
            labels[seed] = zone
            pending = [seed]
            while pending:
                index = pending.pop()
                col = index % width
                neighbors = (index - width, index + width,
                             index - 1 if col > 0 else -1,
                             index + 1 if col + 1 < width else -1)
                for neighbor in neighbors:
                    if (0 <= neighbor < len(pixels) and pixels[neighbor] == shade
                            and neighbor not in labels):
                        labels[neighbor] = zone
                        pending.append(neighbor)
    return labels


@dataclass(frozen=True, slots=True)
class StopMask:
    """A separate 8-bit mask aligned to the native planning map grid."""

    width: int
    height: int
    resolution: float
    origin: tuple[float, float, float]
    labels: Mapping[int, ZoneId]

    @classmethod
    def load(cls, mask: Path, map_yaml: Path) -> 'StopMask | None':
        """Align a painted mask to the planning PGM; all-white needs no grid."""
        with mask.open('rb') as stream:
            mode, width, height, maxval = _pgm_header(stream, mask)
            if maxval != 255:
                raise StopMaskError(f'{mask}: stop masks require maxval 255')
            pixels = stream.read()
        if mode == b'P2':
            try:
                pixels = bytes(map(int, re.sub(rb'#[^\r\n]*', b'', pixels).split()))
            except ValueError as exc:
                raise StopMaskError(f'{mask}: invalid grayscale pixel') from exc
        if len(pixels) != width * height:
            raise StopMaskError(f'{mask}: PGM pixel count does not match its header')
        if pixels.count(255) == len(pixels):
            return None
        try:
            with map_yaml.open(encoding='utf-8') as stream:
                metadata = yaml.safe_load(stream)
            image = map_yaml.parent / metadata['image']
            resolution = float(metadata['resolution'])
            x, y, yaw = map(float, metadata['origin'])
        except (KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
            raise StopMaskError(f'{map_yaml}: invalid image, resolution or origin') from exc
        if not all(map(isfinite, (resolution, x, y, yaw))) or resolution <= 0:
            raise StopMaskError(f'{map_yaml}: origin and positive resolution must be finite')
        with image.open('rb') as stream:
            _, expected_width, expected_height, _ = _pgm_header(stream, image)
        if (width, height) != (expected_width, expected_height):
            raise StopMaskError(f'{mask}: expected {expected_width}×{expected_height}')
        return cls(width, height, resolution, (x, y, yaw), _label(pixels, width))

    def zone_at(self, x: float, y: float) -> ZoneId | None:
        """Return a component, background (0), or None for an invalid position."""
        ox, oy, yaw = self.origin
        dx, dy = x - ox, y - oy
        u = (cos(yaw) * dx + sin(yaw) * dy) / self.resolution
        v = (-sin(yaw) * dx + cos(yaw) * dy) / self.resolution
        if not (0 <= u < self.width and 0 <= v < self.height):
            return None
        index = (self.height - 1 - floor(v)) * self.width + floor(u)
        return self.labels.get(index, BACKGROUND)
