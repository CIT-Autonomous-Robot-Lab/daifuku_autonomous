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
"""コスト地図の読込で座標と 0–255 の生の値を保持する."""

from pathlib import Path
import runpy

from PIL import Image
import pytest

load_costmap = runpy.run_path(
    str(Path(__file__).resolve().parents[1] / 'src' / 'static_costmap.py'),
)['load_costmap']


@pytest.mark.parametrize('image_format', ['P2', 'P5', 'PNG'])
def test_costmap_preserves_raw_bytes_in_map_row_order(
    tmp_path: Path, image_format: str,
) -> None:
    images = tmp_path / 'images'
    images.mkdir()
    if image_format == 'PNG':
        image = images / 'costs.png'
        Image.frombytes('L', (3, 2), bytes((10, 254, 255, 0, 200, 1))).save(image)
    elif image_format == 'P5':
        image = images / 'costs.pgm'
        image.write_bytes(b'P5\n# comment\n3 2\n255\n' + bytes((10, 254, 255, 0, 200, 1)))
    else:
        image = images / 'costs.pgm'
        image.write_bytes(b'P2\n3 2\n255\n10 254 255\n0 200 1\n')
    metadata = tmp_path / 'costs.yaml'
    metadata.write_text(f'image: images/{image.name}\nresolution: 0.25\norigin: [-3, 4, 0]\n')

    grid = load_costmap(metadata)

    assert (grid.width, grid.height, grid.resolution, grid.origin) == (3, 2, 0.25, (-3, 4, 0))
    assert grid.cells == bytes((0, 200, 1, 10, 254, 255))


@pytest.mark.parametrize('mode', ['1', 'I;16', 'LA', 'P', 'RGB'])
def test_costmap_rejects_png_without_one_unsigned_eight_bit_gray_channel(
    tmp_path: Path, mode: str,
) -> None:
    Image.new(mode, (2, 1)).save(tmp_path / 'image.png')
    metadata = tmp_path / 'costs.yaml'
    metadata.write_text('image: image.png\nresolution: 0.25\norigin: [0, 0, 0]\n')

    with pytest.raises(RuntimeError, match='8 bit'):
        load_costmap(metadata)


@pytest.mark.parametrize('contents,error', [
    (b'P5\n1 1\n127\n\x7f', 'maxval 255'),
    (b'P5\n1 1\n65535\n\x01\x00', 'maxval 255'),
    (b'P2\n1 1\n255\n256', '0–255'),
    (b'P5\n2 1\n255\n\x01', '画素数'),
])
def test_costmap_rejects_pgm_requiring_conversion_or_with_invalid_pixels(
    tmp_path: Path, contents: bytes, error: str,
) -> None:
    (tmp_path / 'image.pgm').write_bytes(contents)
    metadata = tmp_path / 'costs.yaml'
    metadata.write_text('image: image.pgm\nresolution: 0.25\norigin: [0, 0, 0]\n')

    with pytest.raises(RuntimeError, match=error):
        load_costmap(metadata)


@pytest.mark.parametrize('resolution,origin,error', [
    ('0', '[0, 0, 0]', 'resolution'),
    ('.inf', '[0, 0, 0]', 'resolution'),
    ('0.25', '[0, .nan, 0]', 'origin'),
    ('0.25', '[0, 0]', 'origin'),
])
def test_costmap_rejects_invalid_geometry(
    tmp_path: Path, resolution: str, origin: str, error: str,
) -> None:
    (tmp_path / 'image.pgm').write_bytes(b'P5\n1 1\n255\n\x01')
    metadata = tmp_path / 'costs.yaml'
    metadata.write_text(f'image: image.pgm\nresolution: {resolution}\norigin: {origin}\n')

    with pytest.raises(RuntimeError, match=error):
        load_costmap(metadata)
