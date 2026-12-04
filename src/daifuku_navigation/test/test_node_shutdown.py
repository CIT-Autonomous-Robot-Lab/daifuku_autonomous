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
"""終了シグナル後も、実行中のROSコールバックを最後まで動かす."""

from pathlib import Path
import signal
import subprocess
import sys

import pytest

SOURCE = Path(__file__).resolve().parents[1] / 'src'
PROBE = """
import os
import runpy
import sys
from threading import Event

from rclpy.node import Node
from std_msgs.msg import Empty

entry = runpy.run_path(sys.argv[1])['main']
signum = int(sys.argv[3])

class PublishingNode(Node):
    def __init__(self):
        super().__init__('e2e_shutdown_probe')
        self.output = self.create_publisher(Empty, 'shutdown_probe', 1)
        self.closed = Event()
        self.context.on_shutdown(self.closed.set)
        self.timer = self.create_timer(0.01, self.tick)

    def tick(self):
        self.timer.cancel()
        os.kill(os.getpid(), signum)
        # If the default rclpy handler closes the context on its worker thread,
        # observe that before attempting the callback's last publish.
        self.closed.wait(timeout=0.25)
        self.output.publish(Empty())
        print('publish completed inside callback', flush=True)

entry.__globals__[sys.argv[2]] = PublishingNode
entry()
"""


@pytest.mark.parametrize('script, factory', [
    ('stop_zone_gate.py', 'StopZoneGate'),
    ('tf_pose.py', 'TfPose'),
])
@pytest.mark.parametrize('signum', [signal.SIGINT, signal.SIGTERM])
def test_signal_allows_inflight_publish(script: str, factory: str, signum: signal.Signals) -> None:
    result = subprocess.run(
        [sys.executable, '-c', PROBE, str(SOURCE / script), factory, str(int(signum))],
        capture_output=True, text=True, timeout=15, check=False,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    assert 'publish completed inside callback' in result.stdout, result.stderr
