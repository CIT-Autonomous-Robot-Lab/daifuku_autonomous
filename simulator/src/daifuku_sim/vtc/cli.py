# Copyright 2026 Keita Sekiguchi / nop
# SPDX-License-Identifier: Apache-2.0
"""Internal Gazebo stack options shared by the 2025 course and native probes."""
from __future__ import annotations

import argparse
import os
from pathlib import Path

from .runtime import SIMULATOR


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Parse shared options without registering a public scenario."""
    parser = argparse.ArgumentParser()
    env_root = os.environ.get("USIM_ROOT")
    parser.add_argument("--usim-root", type=Path, default=Path(env_root) if env_root else None)
    parser.add_argument("--world", type=Path)
    parser.add_argument("--engine", choices=("podman", "docker"), default="docker")
    parser.add_argument("--usim-image", default="usim-gazebo:local")
    parser.add_argument("--base-image", default="daifuku-autonomous:humble")
    parser.add_argument("--stack-image", default="daifuku-usim-vtc-stack:local")
    parser.add_argument("--run-dir", type=Path, default=SIMULATOR / "runs" / "tsukuba2025")
    parser.add_argument("--ros-domain-id", type=int, default=87, choices=range(102))
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-build", action="store_true")
    return parser.parse_args(argv)
