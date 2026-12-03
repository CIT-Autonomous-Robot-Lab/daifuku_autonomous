# SPDX-License-Identifier: Apache-2.0
"""Local pose feedback and synthetic scans for the isolated route probe."""

import math
import time
from array import array
from pathlib import Path

import numpy as np
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Path as RosPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan


def load_grid(map_yaml: Path, frame: str) -> OccupancyGrid:
    spec = yaml.safe_load(map_yaml.read_text())
    if spec.get("mode", "trinary") != "trinary":
        raise SystemExit(f"{map_yaml}: expected a trinary occupancy map")
    with map_yaml.with_name(spec["image"]).open("rb") as stream:
        if stream.readline().strip() != b"P5":
            raise SystemExit(f"{map_yaml}: expected a binary PGM")
        dims = stream.readline().strip()
        while dims.startswith(b"#"):
            dims = stream.readline().strip()
        w, h = map(int, dims.split())
        if int(stream.readline()) != 255:
            raise SystemExit(f"{map_yaml}: expected 8-bit PGM pixels")
        pixels = np.frombuffer(stream.read(), dtype=np.uint8).reshape(h, w)[::-1]
    shade = pixels / 255.0
    occ = shade if spec["negate"] else 1.0 - shade
    cells = np.where(
        occ > spec["occupied_thresh"], 100, np.where(occ < spec["free_thresh"], 0, -1)
    ).astype(np.int8)
    msg = OccupancyGrid()
    msg.header.frame_id = frame
    msg.info.width, msg.info.height, msg.info.resolution = w, h, spec["resolution"]
    msg.info.origin.position.x, msg.info.origin.position.y, rot = spec["origin"]
    msg.info.origin.orientation.z = math.sin(rot / 2)
    msg.info.origin.orientation.w = math.cos(rot / 2)
    payload = array("b")
    payload.frombytes(cells.tobytes())
    msg.data = payload
    return msg


class Replay:
    def __init__(self, node: Node, *, kinetic: bool, scan_grid: OccupancyGrid | None) -> None:
        self.node = node
        self.kinetic = kinetic
        self.pose_pub = node.create_publisher(PoseWithCovarianceStamped, "vi_pose_from_tf", 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = node.create_publisher(OccupancyGrid, "map", latched)
        self.subs = [
            node.create_subscription(OccupancyGrid, "value_function", self.on_value, latched),
            node.create_subscription(RosPath, "plan", self.on_path, 1),
            node.create_subscription(Twist, "cmd_vel_nav", self.on_command, 10),
        ]
        self.pose = PoseWithCovarianceStamped()
        self.timer = node.create_timer(0.05, self.publish_pose)
        self.active = False
        self.reset()
        if scan_grid is not None:
            info = scan_grid.info
            self.scan_origin = (info.origin.position.x, info.origin.position.y)
            self.scan_resolution = info.resolution
            self.scan_walls = np.frombuffer(scan_grid.data, dtype=np.int8).reshape(
                info.height, info.width
            ) == 100
            self.beam_angles = np.linspace(-math.pi, math.pi, 180, endpoint=False)
            self.beam_ranges = np.linspace(0.05, 4.0, 80)
            self.scan_pub = node.create_publisher(LaserScan, "scan", 5)
            self.scan_timer = node.create_timer(0.2, self.publish_scan)

    def reset(self) -> None:
        self.t0 = time.monotonic()
        self.first_field: float | None = None
        self.peak_finite = 0
        self.peak_known = 0
        self.publish_count = 0
        self.plan: RosPath | None = None
        self.first_cmd: float | None = None
        self.first_linear: float | None = None
        self.motion = 0.0
        self.trajectory: list[tuple[float, float, float]] = []
        self.controls: list[tuple[float, float, float, float, float, float, float]] = []
        self.scan_count = 0
        self.last_twist = Twist()
        self.last_pose_t = self.t0

    def publish_pose(self) -> None:
        p = self.pose.pose.pose
        now = time.monotonic()
        if self.active and self.kinetic:
            dt = min(now - self.last_pose_t, 0.1)
            velocity, angular = self.last_twist.linear.x, self.last_twist.angular.z
            forward = velocity * dt
            turn = angular * dt
            yaw = 2 * math.atan2(p.orientation.z, p.orientation.w)
            half = yaw + turn / 2
            arc = forward if turn == 0 else forward * math.sin(turn / 2) / (turn / 2)
            p.position.x += arc * math.cos(half)
            p.position.y += arc * math.sin(half)
            p.orientation.z = math.sin((yaw + turn) / 2)
            p.orientation.w = math.cos((yaw + turn) / 2)
            self.motion += abs(arc)
            if not self.trajectory or now - self.trajectory[-1][0] >= 0.25:
                self.trajectory.append((now, p.position.x, p.position.y))
                self.controls.append((
                    now - self.t0, p.position.x, p.position.y, yaw + turn, velocity, angular, dt,
                ))
        self.last_pose_t = now
        self.pose.header.stamp = self.node.get_clock().now().to_msg()
        self.pose_pub.publish(self.pose)

    def publish_scan(self) -> None:
        if not self.active:
            return
        p = self.pose.pose.pose
        heading = 2 * math.atan2(p.orientation.z, p.orientation.w)
        angles = self.beam_angles + heading
        ox, oy = self.scan_origin
        res = self.scan_resolution
        ranges = self.beam_ranges[None, :]
        x = np.floor((p.position.x - ox + np.cos(angles)[:, None] * ranges) / res).astype(int)
        y = np.floor((p.position.y - oy + np.sin(angles)[:, None] * ranges) / res).astype(int)
        h, w = self.scan_walls.shape
        inside = (0 <= x) & (x < w) & (0 <= y) & (y < h)
        hit = np.zeros(x.shape, dtype=bool)
        hit[inside] = self.scan_walls[y[inside], x[inside]]
        first = np.where(np.any(hit, axis=1), self.beam_ranges[np.argmax(hit, axis=1)], np.inf)
        scan = LaserScan()
        scan.header.stamp = self.node.get_clock().now().to_msg()
        scan.header.frame_id = "base_link"
        scan.angle_min = float(self.beam_angles[0])
        scan.angle_max = float(self.beam_angles[-1])
        scan.angle_increment = float(self.beam_angles[1] - self.beam_angles[0])
        scan.range_min, scan.range_max = 0.05, 4.0
        scan.ranges = first.tolist()
        self.scan_pub.publish(scan)
        self.scan_count += 1

    def on_value(self, msg: OccupancyGrid) -> None:
        if not self.active:
            return
        self.publish_count += 1
        data = np.frombuffer(msg.data, dtype=np.int8)
        finite = int(np.count_nonzero((data >= 0) & (data < 100)))
        self.peak_finite = max(self.peak_finite, finite)
        self.peak_known = max(self.peak_known, int(np.count_nonzero(data >= 0)))
        if finite and self.first_field is None:
            self.first_field = time.monotonic() - self.t0

    def on_path(self, msg: RosPath) -> None:
        if self.active and msg.poses:
            self.plan = msg

    def on_command(self, msg: Twist) -> None:
        if not self.active:
            return
        now = time.monotonic() - self.t0
        self.last_twist = msg
        if self.first_cmd is None and (msg.linear.x or msg.angular.z):
            self.first_cmd = now
        if self.first_linear is None and msg.linear.x:
            self.first_linear = now
