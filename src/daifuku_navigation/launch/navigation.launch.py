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
"""計画用地図と VI だけを起動する内部コンポーネント."""

from collections.abc import Iterator, Mapping
import os
import re
from typing import Final

from ament_index_python.packages import get_package_share_directory
from daifuku_config import params, value
from launch import LaunchContext, LaunchDescription, Substitution
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    OpaqueFunction,
    SetLaunchConfiguration,
    Shutdown,
)
from launch.conditions import IfCondition, LaunchConfigurationNotEquals, UnlessCondition
from launch.substitutions import LaunchConfiguration as LC
from launch.substitutions import PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetParametersFromFile
from launch_ros.descriptions import ParameterFile, ParameterValue
from launch_ros.utilities import make_namespace_absolute, prefix_namespace
from nav2_common.launch import RewrittenYaml

from daifuku_navigation_launch import backends, nav2_params

RECOVERY_MASK_TOPIC: Final = 'boundary_recovery_mask'


class ExternalPoseMaxAge(Substitution):
    """Resolve the freshness limit after composing the site parameters."""

    def perform(self, context: LaunchContext) -> str:
        localization = LC('localization').perform(context)
        if localization == 'vi':
            return '0.0'
        configured = params.load(LC('params_file').perform(context))
        vi = configured.get('vi_planner', {}).get('ros__parameters', {})
        default_max_age = 1.0 if localization == 'emcl3d' else 0.5
        return str(vi.get('external_pose_max_age_sec', default_max_age))


class StaticCostmapTopic(Substitution):
    """地図未指定時は VI に購読先を渡さない."""

    def perform(self, context: LaunchContext) -> str:
        return 'vi_costmap' if LC('costmap_yaml').perform(context) else ''


def configure_stop_zone_mask(context: LaunchContext) -> list[SetLaunchConfiguration]:
    """Run the gate with an empty mask unless a site supplies its own."""
    mask = value(context, 'stop_zone_mask')
    smooth = value(context, 'velocity_smoother').lower() in ('true', '1')
    if not smooth:
        if mask:
            raise RuntimeError('stop_zone_mask requires velocity_smoother:=true')
        return []
    if not mask:
        mask = os.path.join(
            get_package_share_directory('daifuku_maps'), 'maps', 'stop_zones_blank.pgm',
        )
    if not os.path.isfile(mask):
        raise RuntimeError(f'Stop zone mask does not exist: {mask}')
    return [SetLaunchConfiguration('stop_zone_mask', mask)]


def matching_parameters(
    tree: Mapping[str, dict], node_name: str, namespace: str = '',
) -> Iterator[dict]:
    """Read ROS node selectors in the order they appear in a rewritten parameter file."""
    for name, entry in tree.items():
        if name == 'ros__parameters':
            continue
        selector = f'{namespace}/{name.strip("/")}'
        if 'ros__parameters' in entry:
            tokens = {'*': '/[^/]+', '**': '(?:/[^/]+)*'}
            pattern = ''.join(tokens.get(token, '/' + re.escape(token))
                              for token in selector.split('/') if token)
            if re.fullmatch(pattern, node_name):
                yield entry['ros__parameters']
        yield from matching_parameters(entry, node_name, selector)


def boundary_recovery_parameters(
    context: LaunchContext, configured: ParameterFile,
) -> dict[str, str]:
    """Add a mask source only on explicit request; leave other ROS overrides untouched."""
    mask = value(context, 'boundary_recovery_mask')
    if not mask:
        return {}
    if not os.path.isfile(mask):
        raise RuntimeError(f'boundary_recovery_mask YAML does not exist: {mask}')
    if os.path.samefile(mask, value(context, 'map')):
        raise RuntimeError('boundary_recovery_mask must not be the navigation map')
    namespace = context.launch_configurations.get('ros_namespace', '')
    node_name = make_namespace_absolute(prefix_namespace(namespace, 'vi_planner'))
    vi = {}
    for path in (value(context, 'bond_params_file'), str(configured.evaluate(context))):
        for parameters in matching_parameters(params.load(path), node_name):
            vi.update(parameters)
    if value(context, 'localization') == 'vi' or vi.get(
            'boundary_recovery_radius_m', 0.0) <= 0.0:
        raise RuntimeError('boundary_recovery_mask requires external boundary recovery')
    if vi.get('boundary_recovery_mask_topic', ''):
        raise RuntimeError('boundary_recovery_mask conflicts with a configured ROS mask topic')
    return {'boundary_recovery_mask_topic': RECOVERY_MASK_TOPIC}


def generate_launch_description():
    root = params.config_root('daifuku_navigation')
    sim = LC('use_sim_time')
    namespace = LC('namespace')
    vi_localization = PythonExpression(["'", LC('localization'), "' == 'vi'"])
    static_map = PythonExpression(["'", LC('map_server_backend'), "' == 'vq'"])
    smooth = LC('velocity_smoother')
    stop_mask = LC('stop_zone_mask')
    recovery_mask = LC('boundary_recovery_mask')
    configured = ParameterFile(RewrittenYaml(
        source_file=LC('params_file'), root_key=namespace,
        param_rewrites={'use_sim_time': sim, 'autostart': LC('autostart'),
                        'yaml_filename': LC('map')}, convert_types=True,
    ), allow_substs=True)
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    common = {
        'output': 'screen', 'respawn': LC('use_respawn'), 'respawn_delay': 2.0,
        'arguments': ['--ros-args', '--log-level', LC('log_level')],
    }

    def make_vi_planner(context: LaunchContext) -> list[Node]:
        """Combine launch-owned settings with the optional recovery mask source."""
        return [Node(
            package='vi_planner', executable='vi_planner', name='vi_planner',
            parameters=[configured, {
                'use_sim_time': sim, 'standalone': True, 'follow': True,
                'publish_tf': ParameterValue(vi_localization, value_type=bool),
                'pose_topic': PythonExpression([
                    "'initialpose' if ", vi_localization, " else 'vi_pose_from_tf'",
                ]),
                'external_pose_max_age_sec': ParameterValue(
                    ExternalPoseMaxAge(), value_type=float,
                ),
                'costmap_topic': ParameterValue(StaticCostmapTopic(), value_type=str),
                'scan_topic': LC('scan_topic'),
                **boundary_recovery_parameters(context, configured),
            }], remappings=tf + [('cmd_vel', PythonExpression([
                "'cmd_vel_nav' if '", smooth,
                "'.lower() in ('true', '1') else 'cmd_vel_smooth'",
            ]))], **common,
        )]

    return LaunchDescription([
        DeclareLaunchArgument('map'),
        DeclareLaunchArgument('costmap_yaml', default_value=''),
        DeclareLaunchArgument('boundary_recovery_mask', default_value=''),
        DeclareLaunchArgument('map_server_backend', default_value='vq', choices=['vq', 'nav2']),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('use_namespace', default_value='false'),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('params_dir', default_value=os.path.join(root, 'nav2')),
        DeclareLaunchArgument('bond_params_file',
                              default_value=os.path.join(root, 'lifecycle_bond.yaml')),
        *params.declare_args(),
        DeclareLaunchArgument('localization', default_value='emcl2'),
        DeclareLaunchArgument('emcl2_package', default_value='emcl2'),
        DeclareLaunchArgument('velocity_smoother', default_value='true'),
        DeclareLaunchArgument('stop_zone_mask', default_value=''),
        DeclareLaunchArgument('scan_topic', default_value='scan'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_respawn', default_value='false'),
        DeclareLaunchArgument('log_level', default_value='info'),
        OpaqueFunction(function=params.compose, kwargs={
            'package': 'daifuku_navigation', 'config_root': root,
            'targets': ['params_file', 'bond_params_file'],
            'base_resolvers': {'params_file': nav2_params.fragments_resolver},
        }),
        OpaqueFunction(function=backends.validate_localization),
        OpaqueFunction(function=backends.validate_vi_package),
        OpaqueFunction(function=configure_stop_zone_mask),
        GroupAction([
            PushRosNamespace(namespace, condition=IfCondition(LC('use_namespace'))),
            SetParametersFromFile(LC('bond_params_file')),
            OpaqueFunction(function=make_vi_planner),
            Node(package='vq_map_server', executable='vq_map_server_2d', name='map_server',
                 condition=IfCondition(static_map),
                 parameters=[configured, {
                     'use_sim_time': sim, 'map_path': LC('map'),
                     'publish_occupancy_grid': True, 'max_occupancy_grid_cells': 100000000,
                 }], remappings=[('~/occupancy_grid', 'map')], **common),
            Node(package='nav2_map_server', executable='map_server', name='map_server',
                 condition=UnlessCondition(static_map),
                 parameters=[configured], remappings=tf, **common),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_map', output='screen',
                 condition=UnlessCondition(static_map),
                 parameters=[{'use_sim_time': sim, 'autostart': LC('autostart'),
                              'node_names': ['map_server']}]),
            Node(package='vq_map_server', executable='vq_map_server_2d',
                 name='boundary_recovery_mask_server',
                 condition=LaunchConfigurationNotEquals('boundary_recovery_mask', ''),
                 parameters=[{
                     'use_sim_time': sim,
                     'map_path': ParameterValue(recovery_mask, value_type=str),
                     'publish_occupancy_grid': True, 'max_occupancy_grid_cells': 100000000,
                 }], remappings=[('~/occupancy_grid', RECOVERY_MASK_TOPIC)], **common),
            Node(package='daifuku_navigation', executable='tf_pose.py',
                 condition=UnlessCondition(vi_localization), remappings=tf,
                 parameters=[{'use_sim_time': sim}], **common),
            Node(package='daifuku_navigation', executable='static_costmap.py',
                 condition=LaunchConfigurationNotEquals('costmap_yaml', ''),
                 parameters=[{
                     'use_sim_time': sim,
                     'yaml_filename': ParameterValue(LC('costmap_yaml'), value_type=str),
                 }], output='screen', on_exit=Shutdown(reason='static_costmap stopped')),
            # 停止点の区切りと再開は機体側で持つ。RViz の PC を外しても B で再開できるように。
            Node(package='daifuku_navigation', executable='waypoint_runner.py',
                 parameters=[{'use_sim_time': sim}], **common),
            Node(package='daifuku_navigation', executable='stop_zone_gate.py',
                 name='stop_zone_gate',
                 condition=LaunchConfigurationNotEquals('stop_zone_mask', ''), remappings=tf,
                 parameters=[{'use_sim_time': sim,
                              'mask': ParameterValue(stop_mask, value_type=str),
                              'map_yaml': ParameterValue(LC('map'), value_type=str)}], **common),
            Node(package='nav2_velocity_smoother', executable='velocity_smoother',
                 name='velocity_smoother', condition=IfCondition(smooth),
                 parameters=[configured], remappings=tf + [
                     ('cmd_vel', 'cmd_vel_gated'), ('cmd_vel_smoothed', 'cmd_vel_smooth'),
                 ], **common),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_navigation', condition=IfCondition(smooth),
                 output='screen', parameters=[{
                     'use_sim_time': sim, 'autostart': LC('autostart'),
                     'node_names': ['velocity_smoother'],
                 }]),
        ]),
    ])
