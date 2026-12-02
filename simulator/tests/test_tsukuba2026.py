# Copyright 2026 Keita Sekiguchi / nop
# SPDX-License-Identifier: Apache-2.0
"""Test the 2026 CLI's occupancy-to-collision contract."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from PIL import Image

from daifuku_sim import tsukuba2026
from daifuku_sim.cli import main


def test_prepare_only_keeps_ros_origin_and_world_y_for_occupied_cells(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    # Given: one obstacle in the top row and an unknown cell in the bottom row.
    image = Image.frombytes("L", (3, 2), bytes((254, 0, 254, 205, 254, 254)))
    image.save(tmp_path / "map.pgm")
    source = tmp_path / "map.yaml"
    source.write_text(
        "image: map.pgm\nresolution: 0.5\norigin: [-4.0, 7.0, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\n",
        encoding="utf-8",
    )
    monkeypatch.setattr(tsukuba2026, "MAP", source)
    output = tmp_path / "world"
    # When: the public command generates the artifact without starting Gazebo.
    assert main(["tsukuba2026", "--prepare-only", "--world-dir", str(output)]) == 0
    # Then: both Gazebo shapes use the same wall mesh, covering precisely the one occupied cell.
    world = ET.parse(output / "world.sdf")
    assert [node.text for node in world.findall(".//mesh/uri")] == ["walls.obj", "walls.obj"]
    vertices = {
        tuple(map(float, line.split()[1:]))
        for line in (output / "walls.obj").read_text(encoding="utf-8").splitlines()
        if line.startswith("v ")
    }
    assert vertices == {(x, y, z) for x in (-3.5, -3.0) for y in (7.5, 8.0) for z in (0.0, 2.0)}
