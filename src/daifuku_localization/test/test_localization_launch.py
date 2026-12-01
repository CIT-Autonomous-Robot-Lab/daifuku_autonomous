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
"""実際の launch action から自己位置推定の所有者と入力を確認する."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
import pytest
import yaml


@pytest.fixture
def component():
    source = Path(get_package_share_directory('daifuku_localization')) / (
        'launch/localization.launch.py'
    )
    specification = importlib.util.spec_from_file_location('localization_component', source)
    assert specification is not None and specification.loader is not None
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def test_vi_localization_adds_no_second_estimator(component):
    # Given: VI navigation already owns map->odom.
    context = LaunchContext()
    context.launch_configurations['localization'] = 'vi'
    # When: the localization component selects its nodes.
    nodes = component.localization_nodes(context)
    # Then: it neither duplicates VI nor introduces another estimator/map server.
    assert nodes == []


@pytest.mark.parametrize('backend,estimator', [
    ('amcl', 'nav2_amcl'), ('emcl2', 'emcl2'), ('emcl3d', 'emcl3d'),
])
def test_selected_estimator_reads_localization_scan(component, backend, estimator, tmp_path):
    # Given: distinct planning and localization scans and an empty estimator config.
    configuration = tmp_path / 'parameters.yaml'
    configuration.write_text('{}\n')
    context = LaunchContext()
    context.launch_configurations.update({
        'localization': backend, 'use_sim_time': 'true', 'use_respawn': 'false',
        'log_level': 'info', 'autostart': 'true', 'map_loc': '/localization.yaml',
        'map_server_backend': 'vq',
        'map_pcd': '/localization.pcd', 'emcl2_package': 'emcl2',
        'emcl2_executable': 'emcl2_node', 'emcl2_node_name': 'emcl2',
        'localization_scan_topic': '/scan_loc',
        'emcl3d_compute_backend': '',
        'emcl3d_map_source': 'pcd',
        **{name: str(configuration) for name in (
            'amcl_params_file', 'emcl2_params_file', 'emcl3d_params_file',
        )},
    })
    # When: substitutions are resolved without starting any hardware process.
    nodes = component.localization_nodes(context)
    selected = next(node for node in nodes if perform_substitutions(
        context, normalize_to_list_of_substitutions(node.node_package),
    ) == estimator)
    selected._perform_substitutions(context)
    # Then: only the chosen estimator is present; 2D estimators use the dedicated scan.
    assert all(isinstance(node, Node) and node.node_package != 'vi_planner' for node in nodes)
    if backend != 'emcl3d':
        assert ('scan', '/scan_loc') in selected.expanded_remapping_rules
        assert ('map', 'map_loc') in selected.expanded_remapping_rules


@pytest.mark.parametrize('map_loc,map_backend', [
    ('/localization.yaml', 'vq'), ('/localization.yaml', 'nav2'), ('', 'vq'),
])
def test_emcl3d_serves_localization_map_only_when_given(component, map_loc, map_backend):
    # Given: emcl3d, which localizes against the PCD and never reads /map_loc.
    context = LaunchContext()
    context.launch_configurations.update({
        'localization': 'emcl3d', 'use_sim_time': 'false', 'use_respawn': 'false',
        'log_level': 'info', 'autostart': 'true', 'map_loc': map_loc,
        'map_server_backend': map_backend,
        'map_pcd': '/localization.pcd', 'emcl3d_params_file': '/emcl3d.yaml',
        'emcl3d_compute_backend': '',
        'emcl3d_map_source': 'pcd',
    })
    # When: the localization component selects its nodes.
    packages = [
        perform_substitutions(context, normalize_to_list_of_substitutions(node.node_package))
        for node in component.localization_nodes(context)
    ]
    # Then: the 2D map is still published for RViz whenever one was resolved.
    assert ('vq_map_server' in packages) == (bool(map_loc) and map_backend == 'vq')
    assert ('nav2_map_server' in packages) == (bool(map_loc) and map_backend == 'nav2')
    assert ('nav2_lifecycle_manager' in packages) == (bool(map_loc) and map_backend == 'nav2')
    assert 'emcl3d' in packages


@pytest.mark.parametrize('backend', ['', 'cpu', 'vulkan'])
def test_emcl3d_compute_selection_overrides_yaml_only_when_explicit(component, backend, tmp_path):
    # Given: a YAML selection distinct from an explicit CPU override.
    configuration = tmp_path / 'parameters.yaml'
    configuration.write_text('emcl3d:\n  ros__parameters:\n    compute_backend: vulkan\n')
    context = LaunchContext()
    context.launch_configurations.update({
        'localization': 'emcl3d', 'use_sim_time': 'false', 'use_respawn': 'false',
        'log_level': 'info', 'map_pcd': '/map.pcd',
        'emcl3d_params_file': str(configuration), 'emcl3d_compute_backend': backend,
        'emcl3d_map_source': 'pcd',
    })
    # When: the actual Node action resolves its parameters.
    node = component.localization_nodes(context)[0]
    evaluated = evaluate_parameters(context, node._Node__parameters)
    resolved = {}
    for entry in evaluated:
        if isinstance(entry, Path):
            resolved.update(yaml.safe_load(entry.read_text())['emcl3d']['ros__parameters'])
        else:
            resolved.update(entry)
    # Then: an empty argument preserves YAML; an explicit selection takes precedence.
    assert resolved['compute_backend'] == (backend or 'vulkan')


@pytest.mark.parametrize('legacy_pcd', [False, True])
def test_emcl3d_uses_vq_unless_pcd_is_explicit(
    component, tmp_path: Path, legacy_pcd: bool,
) -> None:
    configuration = tmp_path / 'emcl3d.yaml'
    configuration.write_text(
        'emcl3d:\n  ros__parameters:\n    map_voxel_size: 0.35\n    map_frame: test_map\n',
        encoding='utf-8',
    )
    context = LaunchContext()
    context.launch_configurations.update({
        'localization': 'emcl3d', 'use_sim_time': 'false', 'use_respawn': 'false',
        'log_level': 'info', 'map_pcd': '/site-cloud.pcd',
        'emcl3d_params_file': str(configuration), 'emcl3d_compute_backend': '',
    })
    if legacy_pcd:
        context.launch_configurations['emcl3d_map_source'] = 'pcd'
    for action in component.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument) and action.name == 'emcl3d_map_source':
            action.execute(context)

    nodes = component.localization_nodes(context)
    localizer_params = evaluate_parameters(context, nodes[-1]._Node__parameters)[2]
    if legacy_pcd:
        assert len(nodes) == 1
        assert localizer_params == {'map_path': '/site-cloud.pcd', 'vq_map_topic': ''}
        return

    server, _ = nodes
    server_params = evaluate_parameters(context, server._Node__parameters)[1]

    assert server_params['map_path'] == '/site-cloud.pcd'
    assert server_params['voxel_size'] == 0.35
    assert server_params['frame_id'] == 'test_map'
    assert localizer_params['map_path'] == ''
    assert localizer_params['vq_map_topic'] == 'vq_map_server_3d/map'
    assert localizer_params['map_frame'] == 'test_map'
