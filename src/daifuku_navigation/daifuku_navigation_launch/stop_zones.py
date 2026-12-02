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

from dataclasses import dataclass
from math import cos, floor, isfinite, sin
from pathlib import Path
import re
from typing import BinaryIO, Final

import yaml


FIRST_STOP_SHADE: Final = 1
BACKGROUND_SHADE: Final = 255
_GAP: Final = rb'(?:\s|#[^\n]*\n)+'
_PGM_HEADER: Final = re.compile(
    rb'(P[25])' + _GAP + rb'([0-9]+)' + _GAP + rb'([0-9]+)' + _GAP
    + rb'([0-9]+)(?:\r\n|\s)',
)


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


@dataclass(frozen=True, slots=True)
class StopMask:
    """A separate 8-bit mask aligned to the native planning map grid."""

    width: int
    height: int
    resolution: float
    origin: tuple[float, float, float]
    pixels: bytes

    @classmethod
    def load(cls, mask: Path, map_yaml: Path) -> 'StopMask | None':
        """Align a numbered mask to the planning PGM; background needs no grid."""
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
        if pixels.count(0) + pixels.count(BACKGROUND_SHADE) == len(pixels):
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
        return cls(width, height, resolution, (x, y, yaw), pixels)

    def shade_at(self, x: float, y: float) -> int | None:
        """Return the unchanged PGM value, or None for an invalid position."""
        ox, oy, yaw = self.origin
        dx, dy = x - ox, y - oy
        u = (cos(yaw) * dx + sin(yaw) * dy) / self.resolution
        v = (-sin(yaw) * dx + cos(yaw) * dy) / self.resolution
        if not (0 <= u < self.width and 0 <= v < self.height):
            return None
        index = (self.height - 1 - floor(v)) * self.width + floor(u)
        return self.pixels[index]
