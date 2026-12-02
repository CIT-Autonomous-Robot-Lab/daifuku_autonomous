# Copyright 2026 Keita Sekiguchi / nop
# SPDX-License-Identifier: Apache-2.0
"""Prepare and own the isolated runtime used by the 2025 course."""
from __future__ import annotations

import argparse
from pathlib import Path
import subprocess
import uuid

from ..runtime import Runtime, Session
from . import checks
from .assets import default_usim_root
from .runtime import (
    CONTAINER_PREFIX, EXIT_BLOCKED, EXIT_FAIL, EXIT_USAGE, FASTDDS_TRANSPORTS,
    REPO, RMW, STACK, Stop, URDF_RELATIVE,
)


class Workflow:
    """Prepare a supplied world and robot; the caller owns course execution."""

    def __init__(self, options: argparse.Namespace, runtime: Runtime) -> None:
        self.o = options
        self.runtime = runtime
        self.run_dir: Path = options.run_dir.resolve()
        if self.run_dir.is_dir() and any(self.run_dir.iterdir()):
            self.run_dir /= "vtc-" + uuid.uuid4().hex[:12]
        self.run_id = self.run_dir.name.lower().replace("_", "-") + "-" + uuid.uuid4().hex[:12]
        self.sessions: list[Session] = []
        self.containers: list[str] = []
        self.engine_used = False

    def _ros_env(self) -> dict[str, str]:
        return {
            "ROS_DOMAIN_ID": str(self.o.ros_domain_id), "RMW_IMPLEMENTATION": RMW,
            "FASTDDS_BUILTIN_TRANSPORTS": FASTDDS_TRANSPORTS, "ROS_LOCALHOST_ONLY": "0",
        }

    def _name(self, phase: str) -> str:
        return f"{CONTAINER_PREFIX}{self.run_id}-{phase}"

    def preflight(self) -> None:
        self.usim_root = (self.o.usim_root or default_usim_root()).resolve()
        if not (self.usim_root / "docker" / "Dockerfile.gazebo").is_file():
            raise Stop(
                "FAIL", "preflight", f"USIM_ROOT is not a usim checkout: {self.usim_root}", EXIT_USAGE,
            )
        if self.o.world is None:
            raise Stop("FAIL", "preflight", "an explicit course world is required", EXIT_USAGE)
        self.world = self.o.world.resolve()
        try:
            checks.validate_world(self.world)
        except checks.CheckError as error:
            raise Stop("FAIL", "preflight", f"malformed course world: {error}", EXIT_USAGE) from error

    def check_runtime(self) -> None:
        ok, output = self.runtime.available()
        if not ok:
            raise Stop(
                "BLOCKED", "runtime", f"container engine {self.runtime.engine!r} is unavailable",
                EXIT_BLOCKED, detail=output,
            )
        self.engine_used = True
        self.runtime.create_network(self._name("network"))

    def images(self, *, simulator_image: bool = True) -> None:
        logs = self.run_dir / "images"
        logs.mkdir(parents=True, exist_ok=True)
        builds: list[tuple[str, Path, Path, str, dict[str, str]]] = []
        if simulator_image and not self.runtime.image_exists(self.o.usim_image):
            builds.append((
                "usim-gazebo", self.usim_root / "docker" / "Dockerfile.gazebo",
                self.usim_root, self.o.usim_image, {},
            ))
        if not self.runtime.image_exists(self.o.base_image):
            builds.append(("base", REPO / "docker/raspberrypi/Dockerfile", REPO, self.o.base_image, {}))
        if not self.o.no_build or not self.runtime.image_exists(self.o.stack_image):
            builds.append((
                "stack", STACK / "Dockerfile", REPO, self.o.stack_image, {"BASE_IMAGE": self.o.base_image},
            ))
        for label, dockerfile, context, tag, args in builds:
            log = logs / f"{label}.log"
            if self.runtime.build(dockerfile, context, tag, args, log) != 0:
                raise Stop(
                    "FAIL", "images", f"building {tag} failed; see images/{label}.log",
                    EXIT_FAIL, detail=log.read_text(encoding="utf-8"),
                )

    def prepare(self) -> None:
        directory = self.run_dir / "prepare"
        directory.mkdir(parents=True, exist_ok=True)
        name = self._name("prepare")
        self.containers.append(name)
        handle = self.runtime.start(
            name, self.o.stack_image, {**self._ros_env(), "HOME": "/tmp", "PYTHONUNBUFFERED": "1"},
            self.run_dir, ["bash", "/opt/usim_vtc/stack.sh", "prepare"], directory / "stack.log",
        )
        try:
            code = handle.wait(timeout=600)
        except subprocess.TimeoutExpired as error:
            self.runtime.remove(name)
            handle.wait(timeout=60)
            raise Stop("FAIL", "prepare", "URDF preparation exceeded 600 s", EXIT_FAIL) from error
        if code != 0:
            raise Stop("FAIL", "prepare", f"URDF preparation exited {code}; see prepare/stack.log", EXIT_FAIL)
        try:
            self.robot = checks.robot_geometry(self.run_dir / URDF_RELATIVE)
        except checks.CheckError as error:
            raise Stop("FAIL", "prepare", str(error), EXIT_FAIL) from error

    def cleanup(self) -> None:
        exits = [session.stop(timeout=90) for session in self.sessions]
        self.sessions.clear()
        if self.engine_used:
            for name in self.containers:
                self.runtime.remove(name)
            self.runtime.remove_network()
        if any(exits):
            raise RuntimeError(f"usim Gazebo cleanup exits: {exits}")
