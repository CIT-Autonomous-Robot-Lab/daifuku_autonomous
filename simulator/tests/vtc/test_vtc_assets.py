# Copyright 2026 Keita Sekiguchi / nop
# SPDX-License-Identifier: Apache-2.0
"""Pinned checkout acquisition for the shared Gazebo runtime."""
from __future__ import annotations

import json
import subprocess
from types import SimpleNamespace

import pytest

from daifuku_sim.vtc import assets


def test_installed_git_revision_is_fetched_and_reused(tmp_path, monkeypatch) -> None:
    # Given: an installed Git dependency points at an older commit, not remote HEAD.
    upstream = tmp_path / 'upstream'
    subprocess.run(['git', 'init', '--quiet', str(upstream)], check=True)
    dockerfile = upstream / 'docker' / 'Dockerfile.gazebo'
    dockerfile.parent.mkdir()
    dockerfile.write_text('FROM scratch\n', encoding='utf-8')
    subprocess.run(['git', '-C', str(upstream), 'add', '.'], check=True)
    commit = [
        'git', '-C', str(upstream), '-c', 'user.name=VTC tests',
        '-c', 'user.email=vtc-tests@example.invalid', 'commit', '--quiet', '-m',
    ]
    subprocess.run([*commit, 'pinned'], check=True)
    revision = subprocess.check_output(
        ['git', '-C', str(upstream), 'rev-parse', 'HEAD'], text=True,
    ).strip()
    dockerfile.write_text('FROM changed\n', encoding='utf-8')
    subprocess.run(['git', '-C', str(upstream), 'add', '.'], check=True)
    subprocess.run([*commit, 'newer'], check=True)
    metadata = json.dumps({
        'url': upstream.as_uri(), 'vcs_info': {'vcs': 'git', 'commit_id': revision},
    })
    monkeypatch.setattr(
        assets, 'distribution', lambda name: SimpleNamespace(read_text=lambda path: metadata),
    )
    monkeypatch.setattr(assets, 'RESOURCE_BASE', tmp_path / 'venv' / 'share')
    # When: assets are requested twice, with the source gone on the second request.
    root = assets.default_usim_root()
    upstream.rename(tmp_path / 'offline-upstream')
    second = assets.default_usim_root()
    # Then: only the pinned files were acquired, and reuse requires no network/source.
    assert root == second == assets.RESOURCE_BASE / revision
    assert (root / 'docker' / 'Dockerfile.gazebo').read_text(encoding='utf-8') == 'FROM scratch\n'
    assert not list(assets.RESOURCE_BASE.glob('.usim-*'))


@pytest.mark.parametrize('metadata', [None, '{"url":"file:///editable","dir_info":{}}'])
def test_non_git_install_is_rejected_without_checkout(tmp_path, monkeypatch, metadata) -> None:
    # Given: a distribution has no fixed Git provenance.
    monkeypatch.setattr(
        assets, 'distribution', lambda name: SimpleNamespace(read_text=lambda path: metadata),
    )
    monkeypatch.setattr(assets, 'RESOURCE_BASE', tmp_path / 'venv')
    # When / Then: automatic mode fails clearly instead of guessing a sibling checkout.
    with pytest.raises(RuntimeError, match='pinned Git source'):
        assets.default_usim_root()
    assert not assets.RESOURCE_BASE.exists()
