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

"""Check that recovery permission is opt-in and stays separate from /map."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from daifuku_config import params
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.utilities import perform_substitutions
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.utilities import evaluate_parameters
import pytest
import rclpy
from rclpy.context import Context
import yaml


@pytest.mark.parametrize('mode,selector,namespace,error', [
    ('disabled', 'vi_planner', '', None),
    ('external', 'vi_planner', '', None),
    ('external', '/vi_planner', '', None),
    ('external', '/**', '', None),
    ('external', '**', 'survey', None),
    ('file', 'vi_planner', '', None),
    ('file', '**', 'survey', None),
    ('missing', 'vi_planner', '', 'YAML does not exist'),
    ('internal', 'vi_planner', '', 'requires external boundary recovery'),
    ('off', 'vi_planner', '', 'requires external boundary recovery'),
    ('planning', 'vi_planner', '', 'must not be the navigation map'),
    ('conflict', 'vi_planner', '', 'conflicts with a configured ROS mask topic'),
    ('conflict', '/vi_planner', '', 'conflicts with a configured ROS mask topic'),
    ('conflict', '/**', '', 'conflicts with a configured ROS mask topic'),
    ('conflict', '**', 'survey', 'conflicts with a configured ROS mask topic'),
    ('same_topic', '/**', '', 'conflicts with a configured ROS mask topic'),
])
def test_recovery_mask_is_explicit_and_separate_from_planning_map(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mode: str, selector: str,
    namespace: str, error: str | None,
) -> None:
    root = Path(get_package_share_directory('daifuku_navigation'))
    monkeypatch.setattr(params, 'config_root', lambda package: str(tmp_path))
    source = tmp_path / 'parameters.yaml'
    vi: dict[str, float | str] = {'boundary_recovery_radius_m': 0.0 if mode == 'off' else 2.0}
    if mode == 'external':
        vi['boundary_recovery_mask_topic'] = 'surveyed_mask'
    document = {selector: {'ros__parameters': vi}}
    if mode in ('conflict', 'same_topic'):
        document.setdefault('vi_planner', {'ros__parameters': vi})
        topic = 'boundary_recovery_mask' if mode == 'same_topic' else 'surveyed_mask'
        document[selector] = {'ros__parameters': {**vi, 'boundary_recovery_mask_topic': topic}}
    source.write_text(yaml.safe_dump(document))
    bond = tmp_path / 'bond.yaml'
    bond.write_text('{}\n')
    planning = tmp_path / 'planning.yaml'
    planning.touch()
    mask = planning if mode == 'planning' else tmp_path / 'surveyed mask.yaml'
    if mode != 'missing':
        mask.touch()
    context = LaunchContext()
    context.launch_configurations.update(
        params_file=str(source), map=str(planning), bond_params_file=str(bond),
        namespace=namespace, use_namespace='true' if namespace else 'false',
        localization='vi' if mode == 'internal' else 'emcl2',
        boundary_recovery_mask='' if mode in ('disabled', 'external') else str(mask),
    )
    description = PythonLaunchDescriptionSource(
        str(root / 'launch/navigation.launch.py'),
    ).get_launch_description(context)
    for action in description.entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    group = next(action for action in description.entities if isinstance(action, GroupAction))
    actions = group.get_sub_entities()
    push_namespace = next(action for action in actions if isinstance(action, PushRosNamespace))
    if push_namespace.condition.evaluate(context):
        push_namespace.execute(context)
    setup = next(action for action in actions if isinstance(action, OpaqueFunction))
    if error:
        with pytest.raises(RuntimeError, match=error):
            setup.execute(context)
        return
    planner, = setup.execute(context)
    planner._perform_substitutions(context)
    context.extend_locals({'ros_specific_arguments': {
        'name': '__node:=vi_planner', 'ns': f'__ns:=/{namespace}',
    }})
    arguments = [perform_substitutions(context, arg) for arg in planner.cmd[1:]]
    ros_context = Context()
    rclpy.init(args=[], context=ros_context)
    try:
        node = rclpy.create_node('vi_planner', cli_args=arguments, context=ros_context,
                                 start_parameter_services=False, enable_rosout=False)
        try:
            planner_topic = node.declare_parameter('boundary_recovery_mask_topic', '').value
        finally:
            node.destroy_node()
    finally:
        rclpy.shutdown(context=ros_context)
    nodes = [action for action in actions if isinstance(action, Node)]
    publishers = [
        node for node in nodes if node.node_package == 'vq_map_server'
        and node.condition.evaluate(context)
    ]
    for node in publishers:
        node._perform_substitutions(context)
    by_topic = {dict(node.expanded_remapping_rules)['~/occupancy_grid']: node
                for node in publishers}
    assert set(by_topic) == ({'map', planner_topic} if mode == 'file' else {'map'})
    if mode == 'file':
        assert planner_topic != 'map'
        source_params, = evaluate_parameters(context, by_topic[planner_topic]._Node__parameters)
        assert source_params['map_path'] == str(mask)
        assert source_params['publish_occupancy_grid'] is True
    else:
        assert planner_topic == ('surveyed_mask' if mode == 'external' else '')
    plan_parameters = evaluate_parameters(context, by_topic['map']._Node__parameters)[-1]
    assert plan_parameters['map_path'] == str(planning)
