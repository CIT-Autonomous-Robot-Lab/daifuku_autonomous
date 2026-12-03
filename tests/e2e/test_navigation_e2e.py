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
"""公開入口 navigation.vtc.launch.py を偽ロボットで走らせる E2E (README の E2E-01〜04)."""

from collections.abc import Callable
import math
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from world import footprint_hits, Grid, read_map, START, write_map  # noqa: E402

# VI の goal_margin_radius (0.5 m) に 0.1 m の余裕。VI の調整に合わせて広げない。
GOAL_TOLERANCE_M = 0.6
LOCALIZATION_TOLERANCE_M = 0.25
LOCALIZATION_TOLERANCE_RAD = math.radians(10.0)
STOPPED_SPEED = 1e-3
# 仕切り壁を回り込んだ先。START から直進では届かない。
GOAL = (8.5, 1.5)
# START から GOAL へ仕切りの上端を回る最短経路は約 10 m。遅い復帰や迂回を捕まえる上限。
# 所要時間は CPU 負荷で大きく変わるので、上限は真値の走行距離で引く。
MAX_GOAL_PATH_M = 15.0
# 取り消しの試験で走らせる先。ゴール到達後の位置から仕切りの向こうへ戻る。
CANCEL_GOAL = (1.0, 2.5)
# 止まった後、再び動き出さないことを見る時間。
HOLD_STOPPED_S = 1.0
# generate_test_description が書いた地図。テストは同じプロセスで走る。
MAP_YAML: Path | None = None


@pytest.mark.launch_test
def generate_test_description():
    global MAP_YAML
    workdir = Path(tempfile.mkdtemp(prefix='daifuku_e2e_'))
    MAP_YAML = write_map(workdir)
    map_yaml = str(MAP_YAML)
    entry = os.path.join(
        get_package_share_directory('daifuku_bringup'), 'launch', 'navigation.vtc.launch.py',
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(entry),
        launch_arguments={
            'overrides': 'none', 'map': map_yaml, 'map_loc': map_yaml,
            'lidar': '2d', 'use_system_monitor': 'false',
            # 角度フィルタは実機後方のコネクタを消すためのもの。偽ロボットには無い。
            # nix の laser_filters はプラグインを読めないので、有効にすると /scan が出ない
            # (README の既知の問題)。
            'scan_filter_enabled': 'false',
        }.items(),
    )
    robot = ExecuteProcess(
        cmd=[sys.executable, str(HERE / 'fake_robot.py'), '--ros-args',
             '-p', f'map_yaml:={map_yaml}',
             '-p', f'x:={START[0]}', '-p', f'y:={START[1]}', '-p', f'yaw:={START[2]}'],
        name='e2e_fake_robot', output='screen',
    )
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '77'),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        robot,
        navigation,
        launch_testing.actions.ReadyToTest(),
    ])


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class TestNavigationEndToEnd(unittest.TestCase):
    """テストは名前順に走り、前のテストが残した機体の状態を引き継ぐ."""

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node('e2e_probe')
        cls.truth: Odometry | None = None
        cls.grid: Grid = read_map(MAP_YAML)
        # 機体の外形が壁に掛かった最初の真値の姿勢。偽ロボットには衝突判定が無い。
        cls.collision: tuple[float, float, float] | None = None
        # 真値の累積走行距離。各テストが走り始める前に 0 に戻す。
        cls.path_length = 0.0
        cls.last_position: tuple[float, float] | None = None
        cls.maps: list[OccupancyGrid] = []
        cls.node.create_subscription(Odometry, 'e2e/ground_truth', cls._on_truth, 10)
        cls.node.create_subscription(
            OccupancyGrid, 'map', cls.maps.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        cls.tf_buffer = Buffer()
        cls.tf_listener = TransformListener(cls.tf_buffer, cls.node)
        cls.initial_pose = cls.node.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 1,
        )
        cls.navigate = ActionClient(cls.node, NavigateToPose, 'navigate_to_pose')
        cls.waypoints = ActionClient(cls.node, FollowWaypoints, 'follow_waypoints')

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_truth(cls, msg: Odometry) -> None:
        cls.truth = msg
        pose = msg.pose.pose
        x, y, yaw = pose.position.x, pose.position.y, yaw_of(pose.orientation)
        if cls.last_position is not None:
            cls.path_length += math.dist(cls.last_position, (x, y))
        cls.last_position = (x, y)
        if cls.collision is None and footprint_hits(cls.grid, x, y, yaw):
            cls.collision = (x, y, yaw)

    def spin_until(self, condition: Callable[[], bool], timeout: float, what: str) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if condition():
                return
        self.fail(f'{what} did not happen within {timeout:.0f} s')

    def wait_future(self, future, timeout: float, what: str):
        self.spin_until(future.done, timeout, what)
        return future.result()

    def assert_no_collision(self) -> None:
        self.assertIsNone(self.collision, 'robot footprint overlapped a wall at (x, y, yaw)')

    def assert_stays_stopped(self, what: str) -> None:
        self.spin_until(lambda: self.truth_speed() < STOPPED_SPEED, 3, f'stop {what}')
        stopped_at = time.monotonic()
        while time.monotonic() - stopped_at < HOLD_STOPPED_S:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            self.assertLess(self.truth_speed(), STOPPED_SPEED, f'robot moved again {what}')

    def truth_speed(self) -> float:
        twist = self.truth.twist.twist
        return abs(twist.linear.x) + abs(twist.angular.z)

    def estimated_pose(self) -> tuple[float, float, float] | None:
        try:
            edge = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception:  # noqa: BLE001 TF が揃うまでは何度でも引き直す
            return None
        t = edge.transform
        return t.translation.x, t.translation.y, yaw_of(t.rotation)

    def goal(self, x: float, y: float) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.w = 1.0
        return goal

    def test_01_stack_starts_from_public_entry(self):
        # Given: 公開入口と偽ロボットだけを立てた。
        # Then: 計画用地図が届き、VI の巡回と単発移動のサーバが応答する。
        self.spin_until(lambda: bool(self.maps), 60, '/map reception')
        self.assertGreater(len(self.maps[-1].data), 0)
        self.assertTrue(self.navigate.wait_for_server(timeout_sec=60), 'navigate_to_pose')
        self.assertTrue(self.waypoints.wait_for_server(timeout_sec=10), 'follow_waypoints')
        self.spin_until(lambda: self.truth is not None, 10, 'ground truth from fake robot')

    def test_02_localization_converges_from_initial_pose(self):
        # Given: 運用と同じく RViz 相当の初期姿勢を与える。
        self.spin_until(
            lambda: self.initial_pose.get_subscription_count() > 0, 30, 'initialpose subscriber',
        )
        seed = PoseWithCovarianceStamped()
        seed.header.frame_id = 'map'
        seed.pose.pose.position.x, seed.pose.pose.position.y = START[0], START[1]
        seed.pose.pose.orientation.z = math.sin(START[2] / 2.0)
        seed.pose.pose.orientation.w = math.cos(START[2] / 2.0)
        seed.pose.covariance[0] = seed.pose.covariance[7] = 0.04
        seed.pose.covariance[35] = 0.03
        self.initial_pose.publish(seed)

        # Then: 推定 map→base_footprint が真値に一致する。
        def converged() -> bool:
            estimate = self.estimated_pose()
            if estimate is None:
                return False
            truth = self.truth.pose.pose
            error = math.hypot(estimate[0] - truth.position.x, estimate[1] - truth.position.y)
            heading = angle_diff(estimate[2], yaw_of(truth.orientation))
            return error < LOCALIZATION_TOLERANCE_M and heading < LOCALIZATION_TOLERANCE_RAD

        self.spin_until(converged, 30, 'localization convergence')

    def test_03_reaches_goal_around_partition(self):
        # When: 仕切りの向こうへ単発ゴールを送る。
        type(self).path_length = 0.0
        handle = self.wait_future(
            self.navigate.send_goal_async(self.goal(*GOAL)), 30, 'goal acceptance',
        )
        self.assertTrue(handle.accepted)
        result = self.wait_future(handle.get_result_async(), 240, 'navigation result')

        # Then: 推定ではなく真値でゴールに着き、壁に触れず、その場で止まり続ける。
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        position = self.truth.pose.pose.position
        distance = math.hypot(position.x - GOAL[0], position.y - GOAL[1])
        self.assertLess(distance, GOAL_TOLERANCE_M, f'arrived {distance:.2f} m from goal')
        self.assertLess(
            self.path_length, MAX_GOAL_PATH_M, f'travelled {self.path_length:.1f} m to the goal',
        )
        self.assert_no_collision()
        self.assert_stays_stopped('after arrival')

    def test_04_cancel_stops_robot(self):
        # Given: 走行中。
        handle = self.wait_future(
            self.navigate.send_goal_async(self.goal(*CANCEL_GOAL)), 30, 'goal acceptance',
        )
        self.assertTrue(handle.accepted)
        self.spin_until(lambda: self.truth_speed() > 0.05, 60, 'robot starts moving')

        # When: 取り消す。
        self.wait_future(handle.cancel_goal_async(), 10, 'cancel response')

        # Then: 取り消しとして終わり、止まり続ける。偽ロボットは最後の指令を保持するので、
        # 計画側がゼロを送らない限り止まらない。
        result = self.wait_future(handle.get_result_async(), 10, 'cancel result')
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
        self.assert_stays_stopped('after cancel')
        self.assert_no_collision()


@launch_testing.post_shutdown_test()
class TestProcessesExit(unittest.TestCase):

    def test_all_processes_exit_cleanly(self, proc_info):
        # 走行中に落ちたノードもここで非ゼロの終了コードとして現れる (use_respawn は既定 false)。
        launch_testing.asserts.assertExitCodes(proc_info, [0, -2, -15])
