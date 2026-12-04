# Copyright 2026 Keita Sekiguchi / nop
# SPDX-License-Identifier: Apache-2.0
"""Generate and run a Gazebo world in the native 2026 occupancy-map frame."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
from typing import BinaryIO
import xml.etree.ElementTree as ET

from .vtc.runtime import REPO, SIMULATOR

MAP = REPO / "src/daifuku_maps/maps/tsukuba2026/tsukuba2026_navigation_030m.yaml"
WORLD_NAME = "tsukuba2026"
WALL_HEIGHT = 2.0
DEFAULT_OUTPUT = SIMULATOR / "runs" / "tsukuba2026-world"
IMAGE = "usim-gazebo:local"


class WorldError(ValueError):
    """The occupancy input or existing generated output is unsuitable."""


@dataclass(frozen=True, slots=True)
class Grid:
    resolution: float
    origin: tuple[float, float]
    width: int
    height: int
    occupied: bytes


def load_grid(map_path: Path) -> tuple[Grid, str]:
    """Apply the published trinary occupied threshold; unknown is not a wall."""
    from PIL import Image
    import yaml

    metadata = map_path.read_bytes()
    spec = yaml.safe_load(metadata)
    x, y, yaw = (float(part) for part in spec["origin"])
    resolution = float(spec["resolution"])
    if not math.isfinite(resolution) or resolution <= 0 or yaw or not all(map(math.isfinite, (x, y))):
        raise WorldError("expected a finite, axis-aligned occupancy map")
    image_path = map_path.with_name(spec["image"])
    image_bytes = image_path.read_bytes()
    source = hashlib.sha256(metadata + b"\0" + image_bytes).hexdigest()
    with Image.open(image_path) as image:
        width, height = image.size
        negate, threshold = bool(spec["negate"]), float(spec["occupied_thresh"])
        table = bytes(
            int((pixel if negate else 255 - pixel) / 255 > threshold) for pixel in range(256)
        )
        cells = image.convert("L").tobytes().translate(table)
    return Grid(resolution, (x, y), width, height, cells), source


def rectangles(grid: Grid) -> list[tuple[int, int, int, int]]:
    """Combine identical occupied runs on adjacent rows without adding cells."""
    active: dict[tuple[int, int], int] = {}
    result: list[tuple[int, int, int, int]] = []
    for row in range(grid.height + 1):
        pixels = grid.occupied[row * grid.width : (row + 1) * grid.width]
        runs: dict[tuple[int, int], int] = {}
        left = pixels.find(b"\1")
        while left != -1:
            right = pixels.find(b"\0", left + 1)
            if right == -1:
                right = grid.width
            span = (left, right)
            runs[span] = active.pop(span, row)
            left = pixels.find(b"\1", right)
        result.extend((start, row, left, right) for (left, right), start in active.items())
        active = runs
    return result


def write_mesh(
    stream: BinaryIO, grid: Grid, occupied: list[tuple[int, int, int, int]],
) -> None:
    """Write closed metre-scale obstacle boxes into one low-overhead OBJ."""
    for index, (top, bottom, left, right) in enumerate(occupied):
        x0, x1 = (grid.origin[0] + col * grid.resolution for col in (left, right))
        y0, y1 = (grid.origin[1] + (grid.height - row) * grid.resolution for row in (bottom, top))
        corners = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
        vertices = "".join(f"v {x:.6f} {y:.6f} {z:.6f}\n" for z in (0.0, WALL_HEIGHT) for x, y in corners)
        base = index * 8 + 1
        quads = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))
        faces = "".join(
            f"f {base + a} {base + b} {base + c}\nf {base + a} {base + c} {base + d}\n"
            for a, b, c, d in quads
        )
        stream.write((vertices + faces).encode("ascii"))


def build_sdf(grid: Grid, walls: bool) -> ET.ElementTree:
    """Use the map bounds for the floor and identical geometry for rays and contact."""
    sdf = ET.Element("sdf", version="1.6")
    world = ET.SubElement(sdf, "world", name=WORLD_NAME)
    ET.SubElement(world, "gravity").text = "0 0 -9.81"
    light = ET.SubElement(world, "light", name="sun", type="directional")
    ET.SubElement(light, "diffuse").text = "0.9 0.9 0.9 1"
    ET.SubElement(light, "direction").text = "-0.4 0.2 -1"
    camera = ET.SubElement(ET.SubElement(world, "gui"), "camera", name="overview")
    dx, dy = grid.width * grid.resolution, grid.height * grid.resolution
    x, y = grid.origin[0] + dx / 2, grid.origin[1] + dy / 2
    ET.SubElement(camera, "pose").text = f"{x} {y - 320} 420 0 0.85 1.570796"
    for name, color in (("floor", "0.36 0.39 0.38 1"), ("walls", "0.68 0.72 0.75 1")):
        is_floor = name == "floor"
        if not is_floor and not walls:
            continue
        model = ET.SubElement(world, "model", name=name)
        ET.SubElement(model, "static").text = "true"
        link = ET.SubElement(model, "link", name="geometry")
        for role in ("visual", "collision"):
            shape = ET.SubElement(link, role, name=role)
            geometry = ET.SubElement(shape, "geometry")
            if is_floor:
                ET.SubElement(shape, "pose").text = f"{x} {y} -0.05 0 0 0"
                ET.SubElement(ET.SubElement(geometry, "box"), "size").text = f"{dx} {dy} 0.1"
            else:
                ET.SubElement(ET.SubElement(geometry, "mesh"), "uri").text = "walls.obj"
            if role == "visual":
                material = ET.SubElement(shape, "material")
                ET.SubElement(material, "ambient").text = color
                ET.SubElement(material, "diffuse").text = color
    ET.indent(sdf)
    return ET.ElementTree(sdf)


def prepare_world(map_path: Path, output: Path) -> Path:
    """Keep generated files out of git; never overwrite an existing different world."""
    if not map_path.is_file():
        raise WorldError(f"map not found: {map_path}")
    grid, source = load_grid(map_path)
    sdf = output / "world.sdf"
    manifest = output / "manifest.json"
    if output.exists():
        if sdf.is_file() and manifest.is_file():
            recorded = json.loads(manifest.read_text(encoding="utf-8"))
            if recorded["source_sha256"] == source and (
                not recorded["wall_rectangles"] or (output / "walls.obj").is_file()
            ):
                return sdf
        raise WorldError(f"{output} already exists; choose a fresh --world-dir")
    occupied = rectangles(grid)
    output.mkdir(parents=True)
    if occupied:
        with (output / "walls.obj").open("wb") as stream:
            write_mesh(stream, grid, occupied)
    build_sdf(grid, bool(occupied)).write(sdf, encoding="utf-8", xml_declaration=True)
    manifest.write_text(json.dumps({
        "source": map_path.name, "source_sha256": source, "frame": "map",
        "origin": grid.origin, "resolution_m": grid.resolution,
        "width": grid.width, "height": grid.height, "unknown_as_wall": False,
        "wall_height_m": WALL_HEIGHT, "wall_rectangles": len(occupied),
    }, indent=2) + "\n", encoding="utf-8")
    return sdf


def launch(world: Path, headless: bool) -> int:
    """Use an isolated Docker Gazebo instance without access to robot ROS traffic."""
    command = ["docker", "run", "--rm", "--network", "none"]
    if not headless:
        if not os.environ.get("DISPLAY"):
            raise WorldError("Gazebo GUI requires DISPLAY; use --headless")
        command += ["-e", "DISPLAY", "--mount", "type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix,readonly"]
        authority = xauthority_file()
        if authority.is_file():
            command += [
                "-e", "XAUTHORITY=/tmp/gazebo.xauth",
                "-e", f"XAUTHLOCALHOSTNAME={socket.gethostname()}", "--mount",
                f"type=bind,source={authority.resolve()},target=/tmp/gazebo.xauth,readonly",
            ]
    command += [
        "--mount", f"type=bind,source={world.parent.resolve()},target=/world,readonly",
        "--workdir", "/world", "-e", "GAZEBO_RESOURCE_PATH=/world:/usr/share/gazebo-11",
        "-e", "GAZEBO_MODEL_DATABASE_URI=", IMAGE,
        "gzserver" if headless else "gazebo", "--verbose", world.name,
    ]
    return subprocess.run(command, check=False).returncode


def xauthority_file() -> Path:
    """Use the XWayland session's cookie when the caller is outside its shell."""
    if authority := os.environ.get("XAUTHORITY"):
        return Path(authority)
    default = Path.home() / ".Xauthority"
    if not default.is_file() and sys.platform == "linux":
        try:
            environment = subprocess.run(
                ["systemctl", "--user", "show-environment"],
                capture_output=True, text=True, check=False, timeout=3,
            )
        except (OSError, subprocess.TimeoutExpired):
            return default
        settings = dict(line.split("=", 1) for line in environment.stdout.splitlines() if "=" in line)
        if settings.get("DISPLAY") == os.environ.get("DISPLAY") and (authority := settings.get("XAUTHORITY")):
            return Path(authority)
    return default


def configure_parser(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--world-dir", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--prepare-only", action="store_true", help="generate the world without starting Gazebo")
    parser.add_argument("--headless", action="store_true", help="run only the Gazebo physics server")

    def dispatch(options: argparse.Namespace) -> int:
        try:
            world = prepare_world(MAP, options.world_dir)
            print(world, flush=True)
            return 0 if options.prepare_only else launch(world, options.headless)
        except (OSError, ValueError) as error:
            print(f"{WORLD_NAME}: {error}", file=sys.stderr)
            return 2
        except KeyboardInterrupt:
            return 130

    parser.set_defaults(handler=dispatch)
