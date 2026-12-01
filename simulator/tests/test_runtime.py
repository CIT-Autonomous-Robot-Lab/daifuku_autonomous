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
"""The shared process supervisor stops its owned child through standard input."""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

from daifuku_sim.runtime import ContainerRuntime, start_session
import pytest


def test_session_delivers_stop_and_environment_to_owned_process(tmp_path: Path) -> None:
    # Given: a child waits for the supervisor's exact stop signal.
    log = tmp_path / 'child.log'
    script = (
        'import os, sys\n'
        'print(sys.stdin.readline().strip())\n'
        'print(os.environ["DAIFUKU_TEST_SESSION"])\n'
    )
    session = start_session(
        [sys.executable, '-c', script], log, {'DAIFUKU_TEST_SESSION': 'owned'},
    )
    # When: shutdown sends the signal and joins the real process.
    try:
        code = session.stop(timeout=10)
    finally:
        if session.poll() is None:
            session.stop(timeout=0)
    # Then: the child exits cleanly after receiving both the signal and environment.
    assert code == 0
    assert log.read_text(encoding='utf-8').splitlines() == ['stop', 'owned']


def test_session_wait_observes_real_child_exit_without_stopping_it(tmp_path: Path) -> None:
    # Given: an owned child exits on its own.
    log = tmp_path / "child.log"
    session = start_session([sys.executable, "-c", "print('CHILD_DONE')"], log, {})
    # When: the supervisor awaits that exact exit event.
    try:
        code = session.wait(timeout=10)
    finally:
        session.stop(timeout=0)
    # Then: natural completion and its output are preserved.
    assert code == 0
    assert log.read_text(encoding="utf-8").strip() == "CHILD_DONE"


def test_container_listing_error_is_not_an_empty_listing(monkeypatch: pytest.MonkeyPatch) -> None:
    runtime = ContainerRuntime('docker')

    def run(args: list[str], timeout: float = 120) -> subprocess.CompletedProcess[str]:
        return subprocess.CompletedProcess(args, 1, '', 'daemon unavailable')

    monkeypatch.setattr(runtime, '_run', run)
    with pytest.raises(RuntimeError, match='daemon unavailable'):
        runtime.names('owned-container')


@pytest.mark.parametrize('still_exists', [True, False])
def test_failed_remove_only_succeeds_if_container_has_gone(
    monkeypatch: pytest.MonkeyPatch, still_exists: bool,
) -> None:
    runtime = ContainerRuntime('docker')
    removal_attempted = False

    def run(args: list[str], timeout: float = 120) -> subprocess.CompletedProcess[str]:
        nonlocal removal_attempted
        if args[0] == 'rm':
            removal_attempted = True
            return subprocess.CompletedProcess(args, 1, '', 'remove failed')
        names = 'owned-container\n' if still_exists or not removal_attempted else ''
        return subprocess.CompletedProcess(args, 0, names, '')

    monkeypatch.setattr(runtime, '_run', run)
    if still_exists:
        with pytest.raises(RuntimeError, match='remove failed'):
            runtime.remove('owned-container')
    else:
        runtime.remove('owned-container')
    assert removal_attempted
