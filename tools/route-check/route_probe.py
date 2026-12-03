# SPDX-License-Identifier: Apache-2.0
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "pyyaml"]
# ///
# How to run: see README.md for the isolated ROS Humble command.
import json
import math
import os
import subprocess
import sys
import time
from copy import deepcopy
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowWaypoints
from rclpy.action import ActionClient
from rclpy.node import Node

from route_sim import Replay, load_grid


def pose_from(point: dict[str, dict[str, float]], frame: str) -> PoseStamped:
    msg = PoseStamped()
    msg.header.frame_id = frame
    for key in ("x", "y", "z"):
        setattr(msg.pose.position, key, float(point["position"][key]))
    for key in ("x", "y", "z", "w"):
        setattr(msg.pose.orientation, key, float(point["orientation"][key]))
    return msg


def spin_for(node: Node, seconds: float) -> None:
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


def main() -> int:
    if len(sys.argv) < 2 or sys.argv[1] not in {"tsudanuma", "tsukuba2026"}:
        raise SystemExit("Usage: route_probe.py {tsudanuma,tsukuba2026} [waypoint-index ...]")
    if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Use an isolated Docker container with ROS_LOCALHOST_ONLY=1.")
    site = sys.argv[1]
    kinetic = "KINETIC" in os.environ
    data = Path(os.getenv("PROBE_SRC", "/check/data/src"))
    config = data / "daifuku_config"
    overrides = yaml.safe_load((config / "sites" / site / "overrides.yaml").read_text())
    route_file = sorted((data / "daifuku_maps/waypoints").glob(f"waypoints_{site}_v*.yaml"))[-1]
    if os.environ.get("ROUTE_OVERRIDE"):
        route_file = Path(os.environ["ROUTE_OVERRIDE"])
    route = yaml.safe_load(route_file.read_text())
    frame = route["frame_id"]
    targets = [pose_from(p, frame) for p in route["waypoints"]]
    names = [p["name"] for p in route["waypoints"]]
    xy = (-45.93705, -24.97438) if site == "tsudanuma" else (-62.88272, 80.36831)
    lead = PoseStamped()
    lead.header.frame_id = frame
    lead.pose.position.x, lead.pose.position.y = xy
    start_yaw = math.atan2(targets[0].pose.position.y - xy[1], targets[0].pose.position.x - xy[0])
    lead.pose.orientation.z = math.sin(start_yaw / 2)
    lead.pose.orientation.w = math.cos(start_yaw / 2)
    base_params = yaml.safe_load((config / "navigation/vi_planner.yaml").read_text())
    params = base_params["vi_planner"]["ros__parameters"]
    params.update(overrides["daifuku_navigation"]["vi_planner"]["ros__parameters"])
    params.update(standalone=True, follow=True, publish_tf=False, pose_topic="vi_pose_from_tf")
    params.setdefault("external_pose_max_age_sec", 0.5)
    if os.environ.get("DIAG_PARAMS"):
        params.update(json.loads(os.environ["DIAG_PARAMS"]))
        for key in ("action_forward_m", "action_rotation_deg"):
            params[key] = [float(value) for value in params[key]]
    label = f"{site}-{os.environ.get('PROBE_LABEL', 'sim' if kinetic else 'fixed')}"
    paramfile = Path(f"/check/{label}.yaml")
    paramfile.write_text(yaml.safe_dump(base_params))
    maps = data / "daifuku_maps/maps"
    site_maps = overrides["site"]["map"]
    grid = load_grid(maps / site_maps["navigation"], frame)
    scan_source = os.getenv("PROBE_SCAN_MAP", "navigation")
    if scan_source not in {"navigation", "localization"}:
        raise SystemExit("PROBE_SCAN_MAP must be navigation or localization.")
    scan_grid = grid if scan_source == "navigation" else load_grid(maps / site_maps[scan_source], frame)
    if os.environ.get("PROBE_NO_SCAN") == "1":
        scan_grid = None
    if scan_grid is not None and scan_grid.info.origin.orientation.z != 0.0:
        raise SystemExit("The scan source must have zero map rotation.")
    selected = {int(i) for i in sys.argv[2:]} or set(range(len(targets)))
    if not selected or any(i < 0 or i >= len(targets) for i in selected):
        raise SystemExit("The requested waypoint indices must exist in the route.")
    carry = "CARRY_POSE" in os.environ
    initial = os.environ.get("PROBE_INITIAL_POSE")
    progress_y_text = os.environ.get("PROBE_PROGRESS_Y")
    progress_y = float(progress_y_text) if progress_y_text is not None else None
    if progress_y is not None and len(selected) != 1:
        raise SystemExit("Choose exactly one waypoint for a progress gate.")
    if initial is not None and len(selected) != 1 and not carry:
        raise SystemExit("Choose one waypoint or use CARRY_POSE for an initial pose.")
    if progress_y is not None and (not kinetic or not math.isfinite(progress_y)):
        raise SystemExit("PROBE_PROGRESS_Y requires KINETIC and a finite map y coordinate.")
    if carry and (not kinetic or max(selected) - min(selected) + 1 != len(selected)):
        raise SystemExit("CARRY_POSE requires KINETIC and consecutive waypoints.")
    print(f"START {label} {route_file.name} n={len(targets)} map={grid.info.width}x{grid.info.height}", flush=True)
    rclpy.init(args=[])
    node = rclpy.create_node("route_probe")
    replay = Replay(node, kinetic=kinetic, scan_grid=scan_grid)
    client = ActionClient(node, FollowWaypoints, "follow_waypoints")
    vi_binary = os.getenv("VI_PLANNER_BIN", "/vip/lib/vi_planner/vi_planner")
    all_passed = True
    with Path(f"/check/{label}.vi.log").open("w") as log, Path(f"/check/{label}.vi.log").open() as tail:
        planner = subprocess.Popen([
            vi_binary,
            "--ros-args", "--params-file", str(paramfile), "-r", "cmd_vel:=cmd_vel_nav",
        ], stdout=log, stderr=subprocess.STDOUT)
        try:
            replay.map_pub.publish(grid)
            spin_for(node, 1.0)
            assert client.wait_for_server(timeout_sec=60), "FollowWaypoints unavailable"
            for i, (name, start, target) in enumerate(zip(names, [lead, *targets], targets)):
                if i not in selected:
                    continue
                if initial is not None and i == min(selected):
                    x, y, yaw = map(float, initial.split(","))
                    if not all(map(math.isfinite, (x, y, yaw))):
                        raise SystemExit("PROBE_INITIAL_POSE must be finite x,y,yaw_rad.")
                    start = deepcopy(start)
                    start.pose.position.x, start.pose.position.y = x, y
                    start.pose.orientation.z = math.sin(yaw / 2)
                    start.pose.orientation.w = math.cos(yaw / 2)
                replay.pose.header.frame_id = frame
                if not carry or i == min(selected):
                    replay.pose.pose.pose = deepcopy(start.pose)
                else:
                    start = deepcopy(start)
                    start.pose = deepcopy(replay.pose.pose.pose)
                spin_for(node, 0.25)
                log.write(f"\n===== {i}: {name} =====\n")
                log.flush()
                tail.seek(0, os.SEEK_END)
                replay.reset()
                replay.active = True
                request = FollowWaypoints.Goal()
                request.poses = [target]
                sent = client.send_goal_async(request)
                rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
                assert sent.done() and sent.result().accepted, f"rejected {name}"
                handle = sent.result()
                done = handle.get_result_async()
                traces = []
                goal = target.pose.position
                distance = math.hypot(goal.x - start.pose.position.x, goal.y - start.pose.position.y)
                timeout = float(os.getenv("PROBE_TIMEOUT", 180 + distance * 4 if kinetic else 160))
                deadline = replay.t0 + timeout
                stall_timeout = float(os.getenv("PROBE_STALL_TIMEOUT", "inf"))
                last_advance = replay.t0
                last_xy = (start.pose.position.x, start.pose.position.y)
                stalled = False
                progress_y_s = None
                while not done.done() and time.monotonic() < deadline:
                    assert planner.poll() is None, f"planner died at {name}: {planner.returncode}"
                    rclpy.spin_once(node, timeout_sec=0.05)
                    fresh_lines = tail.read().splitlines()
                    traces.extend(fresh_lines)
                    if kinetic and replay.first_cmd is not None:
                        p = replay.pose.pose.pose.position
                        if progress_y is not None and p.y >= progress_y:
                            progress_y_s = time.monotonic() - replay.t0
                            break
                        if math.hypot(p.x - last_xy[0], p.y - last_xy[1]) >= 0.25:
                            last_advance = time.monotonic()
                            last_xy = (p.x, p.y)
                        latest = max(last_advance, replay.t0 + replay.first_cmd)
                        if time.monotonic() - latest >= stall_timeout:
                            stalled = True
                            break
                    if not kinetic and (
                        (replay.plan is not None and replay.first_cmd is not None)
                        or any("no path to draw" in s for s in fresh_lines)
                    ):
                        break
                was_done = done.done()
                timed_out = not was_done and progress_y_s is None and time.monotonic() >= deadline
                replay.active = False
                if not was_done:
                    cancel = handle.cancel_goal_async()
                    rclpy.spin_until_future_complete(node, cancel, timeout_sec=10)
                    rclpy.spin_until_future_complete(node, done, timeout_sec=30)
                    assert done.done(), f"failed to settle {name}"
                spin_for(node, 0.25)
                traces.extend(tail.read().splitlines())
                final = replay.pose.pose.pose.position
                plan = replay.plan
                end = plan.poses[-1].pose.position if plan else None
                result = done.result()
                if kinetic:
                    replay.trajectory.append((time.monotonic(), final.x, final.y))
                    Path(f"/check/{label}-wp{i}.trajectory.json").write_text(
                        json.dumps(replay.trajectory))
                    Path(f"/check/{label}-wp{i}.controls.json").write_text(
                        json.dumps(replay.controls))
                if plan is not None and "PROBE_PATHS" in os.environ:
                    Path(f"/check/{label}-wp{i}.plan.json").write_text(json.dumps([
                        (point.pose.position.x, point.pose.position.y)
                        for point in plan.poses
                    ]))
                print("RESULT " + json.dumps({
                    "index": i, "target": name, "start": [start.pose.position.x, start.pose.position.y],
                    "goal": [goal.x, goal.y], "field_s": replay.first_field,
                    "peak_field_cells": replay.peak_finite, "field_msgs": replay.publish_count,
                    "peak_known_cells": replay.peak_known,
                    "path_poses": len(plan.poses) if plan else 0,
                    "path_end_error_m": math.hypot(goal.x - end.x, goal.y - end.y) if end else None,
                    "cmd_s": replay.first_cmd, "linear_s": replay.first_linear,
                    "motion_m": replay.motion,
                    "final_error_m": math.hypot(goal.x - final.x, goal.y - final.y),
                    "timed_out": timed_out,
                    "stalled": stalled,
                    "progress_y_s": progress_y_s,
                    "simulated_scans": replay.scan_count,
                    "scan_map": site_maps[scan_source] if replay.scan_count else None,
                    "status": result.status, "missed": list(result.result.missed_waypoints),
                    "trace": [s for s in traces if any(k in s for k in
                              ("iters=", "no path", "ERROR", "reached", "prefetch"))],
                }), flush=True)
                if timed_out or stalled:
                    passed = False
                elif progress_y is not None:
                    passed = progress_y_s is not None
                elif kinetic:
                    passed = (result.status == GoalStatus.STATUS_SUCCEEDED
                              and not result.result.missed_waypoints)
                else:
                    passed = plan is not None and replay.first_cmd is not None
                all_passed = all_passed and passed
                if carry and not passed:
                    break
        finally:
            planner.terminate()
            planner.wait(timeout=15)
            client.destroy()
            node.destroy_node()
            rclpy.shutdown()
    print(f"DONE {label}", flush=True)
    return 0 if all_passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
