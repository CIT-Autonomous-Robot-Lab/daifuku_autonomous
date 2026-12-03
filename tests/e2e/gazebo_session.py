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
import sys
import threading
from xml.etree import ElementTree

from daifuku_sim.runtime import start_session
from daifuku_sim.tsukuba2026 import prepare_world
from daifuku_sim.vtc import checks
from daifuku_sim.vtc.runtime import simulator_command, STACK

URDF = Path('robot/raspicat_description/urdf/raspicat_plain.urdf')


def e2e_world(work: Path, x: float, y: float, yaw: float) -> Path:
    # 固定版 usim の Gazebo backend は原点に spawn する。地図側を出発姿勢の逆変換で置く。
    generated = prepare_world(work / 'e2e_map.yaml', work / 'world')
    sdf = ElementTree.parse(generated)
    c, s = math.cos(yaw), math.sin(yaw)
    for model in sdf.findall('./world/model'):
        pose = ElementTree.Element('pose')
        pose.text = f'{-c * x - s * y} {s * x - c * y} 0 0 0 {-yaw}'
        model.insert(0, pose)
    camera = sdf.find('./world/gui/camera/pose')
    if camera is not None:
        camera.text = '4.5 -7.0 10.0 0 0.8 1.570796'
    world = generated.with_name('e2e_world.sdf')
    sdf.write(world, encoding='utf-8', xml_declaration=True)
    return world


def main() -> int:
    work = Path(sys.argv[1]).resolve()
    x, y, yaw = (float(value) for value in sys.argv[2:5])
    world = e2e_world(work, x, y, yaw)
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
    while not stop.wait(1.0):
        if session.poll() is not None:
            print(f'Gazebo exited early; see {work / "gazebo.log"}', file=sys.stderr)
            return 1
    return session.stop(timeout=90)


if __name__ == '__main__':
    sys.exit(main())
