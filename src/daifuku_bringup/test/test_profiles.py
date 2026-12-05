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

"""全公開プロファイルの実ファイルで設定合成と監視の配線を検査する."""

import os
from pathlib import Path

from daifuku_config import params
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch_ros.actions import Node
import pytest

from daifuku_bringup_launch import composition
from daifuku_navigation_launch import nav2_params
from daifuku_navigation_launch.stop_zones import StopMask


@pytest.mark.parametrize('site', params.available_overrides())
def test_installed_site_composes_its_maps_and_one_watcher(
    site: str, monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    # Given: installed settings/assets and the actual fixed-site entry defaults.
    # PCD assets are acquired separately, so use a file at that boundary in CI.
    pcd = tmp_path / 'map.pcd'
    pcd.touch()
    map_path = nav2_params._map_path
    monkeypatch.setattr(
        nav2_params, '_map_path',
        lambda declared: str(pcd) if str(declared).endswith('.pcd') else map_path(declared),
    )
    context = LaunchContext()
    for action in composition.generate_navigation(site).entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    if site == 'tsukuba2025':
        # This profile ships only 2D maps. Require an explicit aligned PCD.
        with pytest.raises(RuntimeError, match='PCD.*決まりません'):
            nav2_params.resolve_map(context)
        context.launch_configurations['map_pcd'] = str(pcd)
    # When: real composition, map checks and fingerprint generation run without processes.
    generated = []
    for action in composition._assemble_navigation(context, site=site):
        if isinstance(action, OpaqueFunction):
            results = action.execute(context) or []
            generated.extend(results)
            for result in results:
                if isinstance(result, SetLaunchConfiguration):
                    result.execute(context)
    watchers = [
        action for action in generated
        if isinstance(action, Node) and action.node_package == 'daifuku_config'
    ]
    # Then: both declared maps resolve and one top-level watcher owns the selected scope.
    assert context.launch_configurations['overrides'] == site
    assert os.path.isfile(context.launch_configurations['map'])
    assert os.path.isfile(context.launch_configurations['map_loc'])
    assert len(watchers) == 1
    assert os.path.isfile(context.launch_configurations['params_file'])
    assert context.launch_configurations['localization'] == 'emcl3d'
    assert context.launch_configurations['emcl3d_map_source'] == 'vq'
    assert context.launch_configurations['map_pcd'] == str(pcd)
    emcl3d = params.load(context.launch_configurations['emcl3d_params_file'])
    assert emcl3d['emcl3d']['ros__parameters']['cloud_topic'] == '/livox/lidar_elevation'
    navigation = params.load(context.launch_configurations['params_file'])
    vi = navigation['vi_planner']['ros__parameters']
    if site in {'tsudanuma', 'tsudanuma_exp', 'tsukuba2026'}:
        map_info = params.load(context.launch_configurations['map'])
        expected_resolution = 0.15 if site == 'tsukuba2026' else 0.20
        assert map_info['resolution'] * vi['map_scale'] == pytest.approx(expected_resolution)
    stop_gate = navigation['stop_zone_gate']['ros__parameters']
    assert stop_gate['max_stop_step'] == (5 if site == 'tsukuba2026' else 254)
    if site == 'tsudanuma_exp':
        costmap = Path(context.launch_configurations['costmap_yaml'])
        assert (costmap.parent / params.load(costmap)['image']).is_file()
        mask = StopMask.load(
            Path(context.launch_configurations['stop_zone_mask']),
            Path(context.launch_configurations['map']),
        )
        assert mask is not None
        assert mask.shade_at(-32.3, -35.028) == 1
        assert vi['costmap_multiplier'] == 3.0
