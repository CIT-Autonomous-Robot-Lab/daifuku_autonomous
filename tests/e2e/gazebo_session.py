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
"""E2E の地図を Gazebo (usim) のワールドにして、機体を置いて走らせる.

シミュレータの venv で動かす (ROS は要らない)。gazebo.sh が呼ぶ。
    python gazebo_session.py <作業ディレクトリ> <x> <y> <yaw>
作業ディレクトリには prepare_gazebo.sh が書いた e2e_map.yaml と URDF がある。
SIGTERM か SIGINT で Gazebo を止めて終わる。
"""

import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
from uuid import uuid4
from xml.etree import ElementTree

from daifuku_sim.runtime import start_session
from daifuku_sim.tsukuba2026 import prepare_world
from daifuku_sim.vtc import checks
from daifuku_sim.vtc.runtime import simulator_command, STACK

import barrier

URDF = Path('robot/raspicat_description/urdf/raspicat_plain.urdf')


def e2e_world(
    work: Path, start: tuple[float, float, float], barrier_model: str | None,
) -> Path:
    # 固定版 usim の Gazebo backend は原点に spawn する。地図側を出発姿勢の逆変換で置く。
    generated = prepare_world(work / 'e2e_map.yaml', work / 'world')
    sdf = ElementTree.parse(generated)
    x, y, yaw = start
    c, s = math.cos(yaw), math.sin(yaw)
    for model in sdf.findall('./world/model'):
        pose = ElementTree.Element('pose')
        pose.text = f'{-c * x - s * y} {s * x - c * y} 0 0 0 {-yaw}'
        model.insert(0, pose)
    if barrier_model is not None:
        world_element = sdf.find('./world')
        assert world_element is not None
        model = ElementTree.SubElement(world_element, 'model', name=barrier_model)
        ElementTree.SubElement(model, 'static').text = 'true'
        dx, dy = barrier.CENTER_X - x, barrier.CENTER_Y - y
        ElementTree.SubElement(model, 'pose').text = (
            f'{c * dx + s * dy} {-s * dx + c * dy} 0.35 0 0 {-yaw}'
        )
        link = ElementTree.SubElement(model, 'link', name='body')
        for kind in ('collision', 'visual'):
            body = ElementTree.SubElement(link, kind, name=kind)
            box = ElementTree.SubElement(ElementTree.SubElement(body, 'geometry'), 'box')
            size = f'{barrier.THICKNESS_M} {barrier.WIDTH_M} 0.7'
            ElementTree.SubElement(box, 'size').text = size
    camera = sdf.find('./world/gui/camera/pose')
    if camera is not None:
        camera.text = '4.5 -7.0 10.0 0 0.8 1.570796'
    world = generated.with_name('e2e_world.sdf')
    sdf.write(world, encoding='utf-8', xml_declaration=True)
    return world


def remove_barrier(work: Path, model: str) -> None:
    """Call the simulation-only service from the image that owns its interface."""
    result = subprocess.run(
        ['docker', 'run', '--rm', '--network', 'host', '--entrypoint', 'bash',
         '-e', 'ROS_DOMAIN_ID', '-e', 'ROS_LOCALHOST_ONLY', '-e', 'RMW_IMPLEMENTATION',
         '-e', 'FASTDDS_BUILTIN_TRANSPORTS', 'usim-gazebo:local', '-ec',
         'source /opt/ros/humble/setup.bash; '
         'ros2 service call /delete_entity gazebo_msgs/srv/DeleteEntity "name: $1"', '_', model],
        capture_output=True, text=True, timeout=20, check=False,
    )
    output = result.stdout + result.stderr
    (work / 'barrier-delete.log').write_text(output)
    if result.returncode != 0 or 'success=True' not in output:
        raise RuntimeError(f'Gazebo did not remove the barrier: {output}')
    (work / 'barrier.removed').touch()


def main() -> int:
    work = Path(sys.argv[1]).resolve()
    x, y, yaw = (float(value) for value in sys.argv[2:5])
    barrier_model = None
    if os.getenv('E2E_GAZEBO_BARRIER') == '1':
        barrier_model = f'e2e_barrier_{uuid4().hex}'
        for name in ('barrier.open', 'barrier.removed'):
            (work / name).unlink(missing_ok=True)
    world = e2e_world(work, (x, y, yaw), barrier_model)
    robot = checks.robot_geometry(work / URDF)
    command = simulator_command({
        'engine': 'docker', 'network': 'host', 'image': 'usim-gazebo:local',
        'world': str(world), 'robot': robot, 'camera_enabled': False,
        'headless': os.getenv('E2E_GAZEBO_GUI') != '1',
    }, cmd_vel_topic='/cmd_vel_mux')
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    session = start_session(command, work / 'gazebo.log', {
        'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4',
        'FASTRTPS_DEFAULT_PROFILES_FILE': str(STACK / 'fastdds_udp.xml'),
    })
    try:
        while not stop.wait(1.0):
            if session.poll() is not None:
                print(f'Gazebo exited early; see {work / "gazebo.log"}', file=sys.stderr)
                break
            if barrier_model is not None and (work / 'barrier.open').is_file():
                remove_barrier(work, barrier_model)
                barrier_model = None
    finally:
        status = session.stop(timeout=90)
    return status if stop.is_set() else status or 1


if __name__ == '__main__':
    sys.exit(main())
