# Copyright 2026 Keita Sekiguchi / nop
#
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

"""縮小地図の画素・座標と、VIの格子上の到着条件を検査する。"""

import hashlib
import math
from pathlib import Path

import numpy as np
import pytest
import yaml


ROOT = Path(__file__).resolve().parents[3]
MAPS = ROOT / "src/daifuku_maps/maps/tsukuba2026"


@pytest.mark.parametrize("name,digest", [
    ("tsukuba2026_localization_020m.pgm", "ec4b21ec16ccf6cd7474f73f77ef7962b6e7a2b36183b06b8b2f69dd359b01d6"),
    ("tsukuba2026_navigation_020m.pgm", "5ec373a9fd52375f82fa503950546b4f2a1b7c2590a48bb5c7c71cbe6dc62e8f"),
    ("tsukuba2026_navigation_030m.pgm", "911fc605639cda25b4c8ef873349db6d1960ee27512d707c6f2109f4f7bb7197"),
    ("tsukuba2026_navigation_roadway_side_only_015m.pgm",
     "a26f47686de2e51744c703aa7dbe10ca677b1eec1528dd9fb2fc7faf4b06e74d"),
    ("tsukuba2026_navigation_roadway_side_only_015m_v1.1.pgm",
     "96abd2bdff8ca86325f7cbb0f6a477eb62f670d2a74b2f32ea3e493b43feb6d6"),
    ("tsukuba2026_navigation_roadway_side_only_015m_v1.2.pgm",
     "90e9f759e29ce6508c9ef22c785bbb80d160a9a0e79e2983f88fff6213fbd312"),
    ("tsukuba2026_navigation_roadway_side_only_015m_v1.3.pgm",
     "af19db256785beed69ad69ce5013e99a980e35619d9d8ca988930cebbe1f9b56"),
    ("tsukuba2026_stop_bands_015m_v1.2.pgm",
     "24295141d14e37f68a9bd0000d779760703acf58259e448ed87257adee34f4a0"),
    ("tsukuba2026_stop_bands_015m_v1.3.pgm",
     "f54fe59155b6a01536004c55b91ead63d02785c7238851c536a171f8d98e3586"),
])
def test_provided_map_pixels_are_preserved(name: str, digest: str) -> None:
    # Given: fingerprints of the original and edited maps after downsampling.
    # When: the shipped asset is read.
    actual = hashlib.sha256((MAPS / name).read_bytes()).hexdigest()
    # Then: importing or renaming assets cannot silently change their pixels.
    assert actual == digest


def test_navigation_and_localization_keep_the_provided_world_frame() -> None:
    # Given: the selected maps and the supplied coordinate metadata.
    profile = yaml.safe_load((ROOT / "src/daifuku_config/sites/tsukuba2026/overrides.yaml").read_text(encoding="utf-8"))
    # When: the public profile's map references are resolved.
    maps = profile["site"]["map"]
    navigation = yaml.safe_load((MAPS.parent / maps["navigation"]).read_text(encoding="utf-8"))
    localization = yaml.safe_load((MAPS.parent / maps["localization"]).read_text(encoding="utf-8"))
    # Then: planning uses the edit, localization uses the original in the same frame.
    assert maps == {
        "navigation": "tsukuba2026/tsukuba2026_navigation_roadway_side_only_015m_v1.3.yaml",
        "localization": "tsukuba2026/tsukuba2026_localization_020m.yaml",
        "pointcloud": "tsukuba2026/tsukuba2026.pcd",
        "stop_zones": "tsukuba2026/tsukuba2026_stop_bands_015m_v1.3.pgm",
    }
    assert navigation["image"] == "tsukuba2026_navigation_roadway_side_only_015m_v1.3.pgm"
    assert navigation["resolution"] == 0.15
    assert localization["image"] == "tsukuba2026_localization_020m.pgm"
    assert navigation | {"image": localization["image"], "resolution": localization["resolution"]} == localization
    assert localization["resolution"] == 0.2
    assert localization["origin"] == [-239.888, -81.802, 0.0]
    assert localization["negate"] == 0
    assert localization["occupied_thresh"] == 0.65
    assert localization["free_thresh"] == 0.25


def test_planning_grid_supports_two_cell_transition_outcomes() -> None:
    # The selected map supports a complete 2x2 seed for any goal offsets.
    base = yaml.safe_load((ROOT / "src/daifuku_config/navigation/vi_planner.yaml").read_text(encoding="utf-8"))
    profile = yaml.safe_load((ROOT / "src/daifuku_config/sites/tsukuba2026/overrides.yaml").read_text(encoding="utf-8"))
    metadata = yaml.safe_load((MAPS.parent / profile["site"]["map"]["navigation"]).read_text(encoding="utf-8"))
    parameters = (base["vi_planner"]["ros__parameters"] |
                  profile["daifuku_navigation"]["vi_planner"]["ros__parameters"])
    resolution = metadata["resolution"] * parameters["map_scale"]
    radius = parameters["goal_margin_radius"]
    rows, columns = np.mgrid[-4:5, -4:5]
    lower = np.stack((columns, rows), axis=-1)*resolution
    upper = lower+resolution
    # When: goals fall at different subcell offsets on an obstacle-free patch.
    for x in np.linspace(0, resolution, 9):
        for y in np.linspace(0, resolution, 9):
            goal = np.array([x, y])
            final = ((np.sum((lower-goal)**2, axis=-1) < radius**2) &
                     (np.sum((upper-goal)**2, axis=-1) < radius**2))
            # Then: a complete 2x2 seed patch can absorb sampled XY outcomes.
            blocks = final[:-1, :-1] & final[1:, :-1] & final[:-1, 1:] & final[1:, 1:]
            assert np.any(blocks), (x, y, radius, resolution)


@pytest.mark.parametrize("route_version", ["v1.1", "v1.3"])
def test_each_waypoint_has_a_free_goal_cell_on_its_planning_map(route_version: str) -> None:
    profile = yaml.safe_load((ROOT / "src/daifuku_config/sites/tsukuba2026/overrides.yaml").read_text(encoding="utf-8"))
    selected = (MAPS / "tsukuba2026_navigation_020m.yaml" if route_version == "v1.1"
                else MAPS.parent / profile["site"]["map"]["navigation"])
    metadata = yaml.safe_load(selected.read_text(encoding="utf-8"))
    parameters = profile["daifuku_navigation"]["vi_planner"]["ros__parameters"]
    assert parameters["map_scale"] == 1
    resolution = float(np.float32(metadata["resolution"]))
    radius = parameters["goal_margin_radius"]
    ox, oy, _ = metadata["origin"]
    _, size, _, pixels = (MAPS / metadata["image"]).read_bytes().split(b"\n", 3)
    width, height = map(int, size.split())
    free = np.frombuffer(pixels, dtype=np.uint8).reshape(height, width)[::-1] > 255 * (1 - metadata["free_thresh"])
    route = MAPS.parent.parent / f"waypoints/waypoints_tsukuba2026_{route_version}.yaml"
    for waypoint in yaml.safe_load(route.read_text(encoding="utf-8"))["waypoints"]:
        x, y = (waypoint["position"][axis] for axis in ("x", "y"))
        ix, iy = math.floor((x - ox) / resolution), math.floor((y - oy) / resolution)
        span = math.ceil(radius / resolution)
        assert any(
            free[j, i] and all(math.hypot(ox + (i + k) * resolution - x, oy + (j + k) * resolution - y) < radius
                               for k in (0, 1))
            for i in range(max(0, ix - span), min(width, ix + span + 1))
            for j in range(max(0, iy - span), min(height, iy + span + 1))
        ), waypoint["name"]


def test_vi_arrival_angles_cover_every_discrete_action_phase() -> None:
    # Given: the actual heading cells and all configured rotation actions.
    base = yaml.safe_load((ROOT / "src/daifuku_config/navigation/vi_planner.yaml").read_text(encoding="utf-8"))
    site = yaml.safe_load((ROOT / "src/daifuku_config/sites/tsukuba2026/overrides.yaml").read_text(encoding="utf-8"))
    parameters = (base["vi_planner"]["ros__parameters"] |
                  site["daifuku_navigation"]["vi_planner"]["ros__parameters"])
    count = int(parameters["theta_cell_num"])
    resolution = 360/count
    steps = [int(round(float(angle)/resolution))
             for angle in parameters["action_rotation_deg"] if angle]
    assert all(abs(step*resolution-angle) < 1e-9
               for step, angle in zip(steps, (a for a in parameters["action_rotation_deg"] if a)))
    phases = math.gcd(count, *steps)
    margin = float(parameters["goal_margin_theta"])
    lower, upper = np.arange(count)*resolution, (np.arange(count)+1)*resolution
    # When: each integer goal heading is converted to fully contained final cells.
    for goal in range(360):
        other = goal-360 if goal > 180 else goal+360
        final = (((lower >= goal-margin) & (upper <= goal+margin)) |
                 ((lower >= other-margin) & (upper <= other+margin)))
        # Then: every phase remains covered after losing either edge cell to
        # floating-point angle quantization (120deg was mapped to cell 19).
        indices = np.flatnonzero(final)
        ordered = sorted(indices, key=lambda cell: (cell*resolution-goal+180) % 360-180)
        covered = set(np.array(ordered[1:-1], dtype=int) % phases)
        assert covered == set(range(phases)), (goal, margin, covered)


def test_finer_grid_preserves_the_configured_translation_distances() -> None:
    profile = yaml.safe_load((ROOT / "src/daifuku_config/sites/tsukuba2026/overrides.yaml").read_text(encoding="utf-8"))
    parameters = profile["daifuku_navigation"]["vi_planner"]["ros__parameters"]
    lengths = sorted({abs(displacement) for displacement in parameters["action_forward_m"] if displacement})
    assert lengths == [0.3, 0.6]
