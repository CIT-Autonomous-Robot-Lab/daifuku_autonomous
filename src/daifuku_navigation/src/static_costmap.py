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
"""静的な符号なし 8 bit コスト地図を VI へ配信する."""

from array import array
from dataclasses import dataclass
import math
from pathlib import Path
import re
from typing import Final

from daifuku_config.overlay import load
from PIL import Image
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

_PGM_TOKENS: Final = re.compile(rb'#[^\r\n]*|[^\s#]+')


class CostmapFormatError(RuntimeError):
    """地図の入力形式が契約に合わない."""


@dataclass(frozen=True, slots=True)
class StaticCostmap:
    """地図の座標と y 昇順のセル値."""

    width: int
    height: int
    resolution: float
    origin: tuple[float, float, float]
    cells: bytes


def _pgm(path: Path) -> tuple[int, int, bytes]:
    content = path.read_bytes()
    tokens = (token for token in _PGM_TOKENS.finditer(content)
              if not token.group().startswith(b'#'))
    header = [token for _, token in zip(range(4), tokens)]
    if (len(header) != 4 or header[0].start() != 0
            or header[0].group() not in (b'P2', b'P5')
            or not all(token.group().isdigit() for token in header[1:])):
        raise CostmapFormatError(f'{path}: PGM ヘッダが不正です')
    width, height, maxval = (int(token.group()) for token in header[1:])
    if width <= 0 or height <= 0 or maxval != 255:
        raise CostmapFormatError(f'{path}: PGM は正の幅・高さと maxval 255 が必要です')
    if header[0].group() == b'P5':
        boundary = header[-1].end()
        if not content[boundary:boundary + 1].isspace():
            raise CostmapFormatError(f'{path}: PGM のヘッダと画素の区切りがありません')
        # 先頭画素も空白相当の値になり得るため、区切りを 1 byte だけ消費する。
        cells = content[boundary + 1:]
    else:
        samples = bytearray()
        for token in tokens:
            sample = token.group()
            if not sample.isdigit() or int(sample) > 255:
                raise CostmapFormatError(f'{path}: PGM の画素値は 0–255 が必要です')
            samples.append(int(sample))
        cells = bytes(samples)
    if len(cells) != width * height:
        raise CostmapFormatError(f'{path}: PGM の画素数と幅・高さが一致しません')
    return width, height, cells


def _png(path: Path) -> tuple[int, int, bytes]:
    with path.open('rb') as stream:
        header = stream.read(26)
        # Pillow の L モードだけでは 2/4 bit PNG の 8 bit 展開を見分けられない。
        if header[12:16] != b'IHDR' or header[24:26] != b'\x08\x00':
            raise CostmapFormatError(f'{path}: PNG は符号なし 8 bit グレースケールが必要です')
        stream.seek(0)
        with Image.open(stream, formats=('PNG',)) as image:
            if image.mode != 'L' or 'transparency' in image.info or image.is_animated:
                raise CostmapFormatError(f'{path}: PNG は透過・アニメーションなしの 1 枚が必要です')
            return image.width, image.height, image.tobytes()


def load_costmap(path: Path) -> StaticCostmap:
    """YAML の座標と画像の生の値を読み、画像の行だけを反転する."""
    body = load(path)
    if body.keys() != {'image', 'resolution', 'origin'}:
        raise CostmapFormatError(f'{path}: image / resolution / origin の 3 キーが必要です')
    image, resolution, origin = body['image'], body['resolution'], body['origin']
    if not isinstance(image, str) or not image.strip():
        raise CostmapFormatError(f'{path}: image には画像のパスを書いてください')
    if (type(resolution) not in (int, float)
            or not 0 < resolution <= 3.4028234663852886e38
            or resolution < 1.401298464324817e-45):
        raise CostmapFormatError(f'{path}: resolution は float32 の正の値が必要です')
    if (not isinstance(origin, list) or len(origin) != 3
            or not all(type(value) in (int, float) and math.isfinite(value)
                       for value in origin)):
        raise CostmapFormatError(f'{path}: origin は有限の数値 [x, y, yaw] が必要です')
    image_path = path.parent / image
    if image_path.suffix.lower() == '.pgm':
        width, height, pixels = _pgm(image_path)
    elif image_path.suffix.lower() == '.png':
        width, height, pixels = _png(image_path)
    else:
        raise CostmapFormatError(f'{image_path}: 画像は PGM または PNG が必要です')
    cells = b''.join(pixels[start:start + width]
                     for start in range((height - 1) * width, -1, -width))
    x, y, yaw = origin
    return StaticCostmap(width, height, float(resolution), (float(x), float(y), float(yaw)), cells)


def main() -> None:
    """起動時に一度配信し、後から参加する購読者のために保持する."""
    from vi_costmap_msgs.msg import Costmap

    rclpy.init()
    node = Node('static_costmap')
    try:
        yaml_path = node.declare_parameter('yaml_filename', '').get_parameter_value().string_value
        if not yaml_path:
            raise CostmapFormatError('yaml_filename にコスト地図の YAML が必要です')
        grid = load_costmap(Path(yaml_path))
        msg = Costmap()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = grid.resolution
        msg.info.width = grid.width
        msg.info.height = grid.height
        x, y, yaw = grid.origin
        msg.info.origin.position.x = x
        msg.info.origin.position.y = y
        msg.info.origin.orientation.z = math.sin(yaw / 2)
        msg.info.origin.orientation.w = math.cos(yaw / 2)
        msg.data = array('B', grid.cells)
        publisher = node.create_publisher(Costmap, 'vi_costmap', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        ))
        publisher.publish(msg)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        return
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
