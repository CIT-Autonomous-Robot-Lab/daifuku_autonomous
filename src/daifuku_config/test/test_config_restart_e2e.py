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
"""公開ナビゲーションが、使用中の設定の変更で終了する."""

import os
from pathlib import Path
import re
import signal
import subprocess

import pytest
import rclpy
from rcl_interfaces.srv import GetParameters


@pytest.mark.skipif(
    os.environ.get('ROS_LOCALHOST_ONLY') != '1' or not os.environ.get('ROS_DOMAIN_ID'),
    reason='run.sh sets the isolated DDS domain',
)
def test_e2e08_config_change_shuts_down_navigation(tmp_path: Path) -> None:
    # ナビゲーションが読める静止試験用の地図。走行や自己位置の初期化は不要。
    (tmp_path / 'room.pgm').write_bytes(
        b'P5\n40 40\n255\n' + bytes(40) + (b'\x00' + b'\xfe' * 38 + b'\x00') * 38 + bytes(40),
    )
    map_yaml = tmp_path / 'room.yaml'
    map_yaml.write_text(
        'image: room.pgm\nmode: trinary\nresolution: 0.1\norigin: [-2.0, -2.0, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n',
    )
    settings = tmp_path / 'watched.yaml'
    settings.write_text('daifuku_navigation:\n  vi_planner:\n    ros__parameters:\n'
                        '      scan_penalty: 10000\n')
    # launch_testing 自体の終了と混同しないよう、公開 launch を独立プロセスにする。
    log_path = Path(os.environ.get('ROS_LOG_DIR', str(tmp_path))) / 'e2e08-launch.log'
    log_path.parent.mkdir(parents=True, exist_ok=True)
    with log_path.open('w', encoding='utf-8') as log, subprocess.Popen(
        ['ros2', 'launch', 'daifuku_bringup', 'navigation.vtc.launch.py',
         'overrides:=none', f'map:={map_yaml}', f'map_loc:={map_yaml}',
         'lidar:=2d', 'scan_filter_enabled:=false', 'use_system_monitor:=false',
         'config_watch:=shutdown', f'extra_params_file:={settings}'],
        stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
    ) as launch:
        try:
            rclpy.init()
            node = rclpy.create_node('e2e_config_restart_probe')
            try:
                for name in ('vi_planner', 'config_sentinel_navigation'):
                    service = node.create_client(GetParameters, f'/{name}/get_parameters')
                    assert service.wait_for_service(timeout_sec=45), log_path.read_text()
            finally:
                node.destroy_node()
                rclpy.shutdown()
            assert launch.poll() is None, log_path.read_text()
            replacement = settings.with_suffix('.new')
            replacement.write_text(settings.read_text().replace('10000', '9000'))
            replacement.replace(settings)
            try:
                status = launch.wait(timeout=55)
            except subprocess.TimeoutExpired:
                pytest.fail(f'configuration change did not exit launch:\n{log_path.read_text()}')
        finally:
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGKILL)
                launch.wait()

    output = log_path.read_text()
    assert status == 0, output
    assert re.search(r'\[ERROR\] \[config_sentinel-\d+\]: .*exit code 42[,)]', output), output
    assert 'config_sentinel: 設定が変わったので launch を終了します。' in output
    started = set(re.findall(r'\[INFO\] \[([^\]]+)\]: process started with pid', output))
    exited = set(re.findall(
        r'\[(?:INFO|ERROR)\] \[([^\]]+)\]: process (?:has finished cleanly|has died)', output,
    ))
    assert started and started == exited, output
