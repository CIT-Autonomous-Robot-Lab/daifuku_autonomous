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
"""実際の launch action で VI の所有と場所固定を確認する."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from daifuku_config import layers, params
from launch import LaunchContext, LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, GroupAction, OpaqueFunction, SetLaunchConfiguration,
)
from launch.utilities import perform_substitutions
from launch_ros.actions import Node
import pytest
import yaml


@pytest.mark.parametrize('explicit', [False, True])
def test_fragment_resolver_preserves_explicit_base_and_fragment_ownership(
    tmp_path, monkeypatch, explicit,
):
    from daifuku_navigation_launch import nav2_params

    root = tmp_path / 'navigation'
    root.mkdir()
    (root / 'vi_planner.yaml').write_text('vi_planner: {}\n', encoding='utf-8')
    custom = tmp_path / 'custom'
    custom.mkdir()
    (custom / 'smoother.yaml').write_text('velocity_smoother: {}\n', encoding='utf-8')
    base = tmp_path / 'explicit.yaml'
    base.write_text('custom_node: {}\n', encoding='utf-8')
    monkeypatch.setattr(nav2_params, 'config_root', lambda package: str(root))
    context = LaunchContext()
    context.launch_configurations.update({
        'params_dir': str(custom), 'params_file': str(base) if explicit else '',
    })

    body, owned, _origin, always = nav2_params.fragments_resolver(context)

    assert body == ({'custom_node': {}} if explicit else {
        'velocity_smoother': {}, 'vi_planner': {},
    })
    assert owned == {'velocity_smoother', 'vi_planner'}
    assert always is not explicit


def _load(source):
    specification = importlib.util.spec_from_file_location(source.stem, source)
    assert specification is not None and specification.loader is not None
    module = importlib.util.module_from_spec(specification)
    specification.loader.exec_module(module)
    return module


def _navigation_nodes(description: LaunchDescription, context: LaunchContext) -> list[Node]:
    group = next(action for action in description.entities if isinstance(action, GroupAction))
    nodes = [action for action in group.get_sub_entities() if isinstance(action, Node)]
    planner = next(action for action in group.get_sub_entities()
                   if isinstance(action, OpaqueFunction))
    return [*nodes, *planner.execute(context)]


@pytest.mark.parametrize('backend,publish_tf,pose_topic,max_age', [
    ('vi', True, 'initialpose', 0.0), ('emcl2', False, 'vi_pose_from_tf', 0.5),
    ('emcl3d', False, 'vi_pose_from_tf', 1.0), ('amcl', False, 'vi_pose_from_tf', 0.5),
])
def test_navigation_has_one_vi_with_selected_tf_owner(
    monkeypatch, tmp_path, backend, publish_tf, pose_topic, max_age,
):
    # Given: the planner reads a real parameter file without an estimator process.
    root = Path(get_package_share_directory('daifuku_navigation'))
    module = _load(root / 'launch/navigation.launch.py')
    monkeypatch.setattr(params, 'config_root', lambda package: str(tmp_path))
    source = tmp_path / 'parameters.yaml'
    source.write_text('vi_planner:\n  ros__parameters:\n    localizer: external\n')
    context = LaunchContext()
    context.launch_configurations.update({
        'localization': backend, 'params_file': str(source), 'map': '/planning.yaml',
    })
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    nodes = _navigation_nodes(description, context)
    # When: the one VI node resolves its parameters, without starting a process.
    planners = [node for node in nodes if node.node_package == 'vi_planner']
    assert len(planners) == 1
    adapters = [node for node in nodes if node.node_executable == 'tf_pose.py'
                and node.condition.evaluate(context)]
    assert len(adapters) == int(not publish_tf)
    planner = planners[0]
    planner._perform_substitutions(context)
    context.extend_locals({'ros_specific_arguments': {
        'name': '__node:=vi_planner', 'ns': '__ns:=/',
    }})
    arguments = [perform_substitutions(context, arg) for arg in planner.cmd[1:]]
    files = [arguments[index + 1] for index, arg in enumerate(arguments)
             if arg == '--params-file']
    # Then: launch owns TF and seed/pose routing, overriding config as one unit.
    document = yaml.safe_load(Path(files[-1]).read_text())
    assert len(document) == 1
    parameters = next(iter(document.values()))['ros__parameters']
    assert parameters['publish_tf'] is publish_tf
    assert parameters['pose_topic'] == pose_topic
    assert parameters['external_pose_max_age_sec'] == max_age
    assert parameters['standalone'] is True
    assert parameters['follow'] is True


@pytest.mark.parametrize('costmap_yaml', ['', '/maps/site costs.yaml'])
def test_navigation_resolves_static_costmap_publisher_and_vip_topic_together(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, costmap_yaml: str,
) -> None:
    root = Path(get_package_share_directory('daifuku_navigation'))
    module = _load(root / 'launch/navigation.launch.py')
    monkeypatch.setattr(params, 'config_root', lambda package: str(tmp_path))
    source = tmp_path / 'parameters.yaml'
    source.write_text('vi_planner:\n  ros__parameters:\n    costmap_multiplier: 2.5\n')
    context = LaunchContext()
    context.launch_configurations.update(
        params_file=str(source), map='/planning.yaml', costmap_yaml=costmap_yaml,
    )
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    nodes = _navigation_nodes(description, context)

    sender = next(node for node in nodes if node.node_executable == 'static_costmap.py')
    planner = next(node for node in nodes if node.node_package == 'vi_planner')
    context.extend_locals({'ros_specific_arguments': {
        'name': '__node:=vi_planner', 'ns': '__ns:=/',
    }})
    planner._perform_substitutions(context)
    arguments = [perform_substitutions(context, arg) for arg in planner.cmd[1:]]
    files = [arguments[index + 1] for index, arg in enumerate(arguments)
             if arg == '--params-file']

    assert sender.condition.evaluate(context) is bool(costmap_yaml)
    base, owned = (yaml.safe_load(Path(path).read_text()) for path in files)
    assert base['vi_planner']['ros__parameters']['costmap_multiplier'] == 2.5
    planner_values = next(iter(owned.values()))['ros__parameters']
    assert planner_values['costmap_topic'] == ('vi_costmap' if costmap_yaml else '')


@pytest.mark.parametrize('path,error', [
    ('/absolute.yaml', '相対パス'),
    ('../other.yaml', '相対パス'),
    ('missing.yaml', 'YAML がありません'),
])
def test_site_costmap_requires_existing_path_relative_to_installed_maps(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path, path: str, error: str,
) -> None:
    from daifuku_navigation_launch import nav2_params

    monkeypatch.setattr(nav2_params, 'site_meta', lambda _: {'map': {'costmap': path}})
    monkeypatch.setattr(nav2_params, 'get_package_share_directory', lambda _: str(tmp_path))

    with pytest.raises(nav2_params.CostmapPathError, match=error):
        nav2_params.resolve_costmap(LaunchContext(), fixed_site=True)


def test_configured_costmap_rejects_a_planner_that_cannot_consume_it(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path,
) -> None:
    from daifuku_navigation_launch import backends

    (tmp_path / 'package.xml').write_text(
        '<package><export><stamped_external_pose/></export></package>',
    )
    monkeypatch.setattr(backends, 'get_package_share_directory', lambda _: str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update(localization='emcl2', costmap_yaml='costs.yaml')

    with pytest.raises(RuntimeError, match='cannot accept a static costmap'):
        backends.validate_vi_package(context)


@pytest.mark.parametrize('enabled,smooth,expected_input', [
    (False, True, 'cmd_vel_gated'),
    (False, False, None),
    (True, True, 'cmd_vel_gated'),
    (True, False, None),
])
def test_stop_mask_routes_autonomous_commands_without_a_bypass(
    tmp_path: Path, enabled: bool, smooth: bool, expected_input: str | None,
) -> None:
    root = Path(get_package_share_directory('daifuku_navigation'))
    module = _load(root / 'launch/navigation.launch.py')
    params_file = tmp_path / 'params.yaml'
    params_file.write_text('velocity_smoother:\n  ros__parameters:\n    use_sim_time: false\n')
    mask = tmp_path / "site's mask.pgm"
    mask.touch()
    context = LaunchContext()
    context.launch_configurations.update({
        'params_file': str(params_file), 'map': '/planning.yaml',
        'stop_zone_mask': str(mask) if enabled else '',
        'velocity_smoother': str(smooth).lower(),
    })
    description = module.generate_launch_description()
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    if enabled and not smooth:
        with pytest.raises(RuntimeError, match='velocity_smoother'):
            module.configure_stop_zone_mask(context)
        return
    for action in module.configure_stop_zone_mask(context):
        action.execute(context)
    if smooth:
        default = Path(get_package_share_directory('daifuku_maps')) / 'maps/stop_zones_blank.pgm'
        assert context.launch_configurations['stop_zone_mask'] == str(mask if enabled else default)
    nodes = _navigation_nodes(description, context)
    active = [node for node in nodes if node.condition is None or node.condition.evaluate(context)]
    assert sum(node.node_executable == 'stop_zone_gate.py' for node in active) == int(smooth)
    planner = next(node for node in active if node.node_package == 'vi_planner')
    planner._perform_substitutions(context)
    assert dict(planner.expanded_remapping_rules)['cmd_vel'] == (
        'cmd_vel_nav' if smooth else 'cmd_vel_smooth')
    smoothers = [node for node in active if node.node_package == 'nav2_velocity_smoother']
    if smooth:
        smoother, = smoothers
        smoother._perform_substitutions(context)
        routes = dict(smoother.expanded_remapping_rules)
        assert routes['cmd_vel'] == expected_input
        assert routes['cmd_vel_smoothed'] == 'cmd_vel_smooth'
    else:
        assert not smoothers


def test_site_override_replaces_stop_mask_using_maps_root(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    from daifuku_navigation_launch import nav2_params

    maps = tmp_path / 'maps'
    maps.mkdir()
    (maps / 'plan.yaml').touch()
    (maps / 'cost.yaml').touch()
    (tmp_path / 'base.yaml').write_text(
        'site:\n  map:\n    navigation: plan.yaml\n    localization: plan.yaml\n'
        '    costmap: cost.yaml\n    stop_zones: first.pgm\n',
    )
    (tmp_path / 'painted.yaml').write_text('site:\n  map:\n    stop_zones: second.pgm\n')
    monkeypatch.setattr(layers, 'overrides_path', lambda name: str(tmp_path / f'{name}.yaml'))
    monkeypatch.setattr(nav2_params, 'get_package_share_directory', lambda _name: str(tmp_path))
    context = LaunchContext()
    context.launch_configurations.update({
        'overrides': 'base,painted', 'extra_params_file': '', 'localization': 'emcl2',
        'map': '', 'map_loc': '', 'stop_zone_mask': '',
    })

    actions = nav2_params.resolve_map(context) + nav2_params.resolve_costmap(
        context, fixed_site=True,
    )
    for action in actions:
        if isinstance(action, SetLaunchConfiguration):
            action.execute(context)

    assert context.launch_configurations['stop_zone_mask'] == str(maps / 'second.pgm')
    assert context.launch_configurations['map'] == str(maps / 'plan.yaml')
    assert context.launch_configurations['costmap_yaml'] == str(maps / 'cost.yaml')
