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
"""公開入口 navigation.vtc.launch.py を偽ロボットまたは Gazebo で走らせる E2E."""

from collections.abc import Callable
import math
import os
from pathlib import Path
import signal
import sys
import tempfile
import time
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from launch_ros.actions import Node
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import pytest
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener

HERE = Path(__file__).resolve().parent
GAZEBO = os.getenv('E2E_SIM') == 'gazebo'
FAKE_ONLY = unittest.skipIf(GAZEBO, 'requires fake robot fault injection')
sys.path.insert(0, str(HERE))
from fake_robot import FAULTS  # noqa: E402
from world import footprint_hits, Grid, read_map, START, write_map  # noqa: E402

# VI の goal_margin_radius (0.5 m) に 0.1 m の余裕。VI の調整に合わせて広げない。
GOAL_TOLERANCE_M = 0.6
LOCALIZATION_TOLERANCE_M = 0.25
LOCALIZATION_TOLERANCE_RAD = math.radians(10.0)
STOPPED_SPEED = 1e-3
# Gazebo の車体はゼロ指令でもわずかに揺れる。軸ごとに停止を判定する。
GAZEBO_STILL_LINEAR = 0.01
GAZEBO_STILL_ANGULAR = 0.02
# 仕切り壁を回り込んだ先。START から直進では届かない。
GOAL = (8.5, 1.5)
# Gazebo では仕切りを回り込んだ先の開けた場所をゴールにする。
GAZEBO_GOAL = (6.3, 4.6)
# START から GOAL へ仕切りの上端を回る最短経路は約 10 m。遅い復帰や迂回を捕まえる上限。
# 所要時間は CPU 負荷で大きく変わるので、上限は真値の走行距離で引く。
MAX_GOAL_PATH_M = 15.0
# 取り消しの試験で走らせる先。ゴール到達後の位置から仕切りの向こうへ戻る。
CANCEL_GOAL = (1.0, 2.5)
# 止まった後、再び動き出さないことを見る時間。
HOLD_STOPPED_S = 1.0
# 入力の途絶やノードの停止から機体が止まるまでの上限。姿勢の鮮度上限 (emcl2 で 0.5 s) と
# smoother の velocity_timeout (1.0 s) に減速の余裕を足した値。手元の実測は 0.7〜1.1 s。
MAX_STOP_S = 2.0
# generate_test_description が書いた地図。テストは同じプロセスで走る。
MAP_YAML: Path | None = None


@pytest.mark.launch_test
def generate_test_description():
    global MAP_YAML
    if GAZEBO:
        workdir = Path(os.environ['E2E_GAZEBO_WORK'])
        MAP_YAML = workdir / 'e2e_map.yaml'
    else:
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
            'use_sim_time': str(GAZEBO).lower(),
            # 角度フィルタは実機後方のコネクタを消すためのもの。偽ロボットには無い。
            # nix の laser_filters はプラグインを読めないので、有効にすると /scan が出ない
            # (README の既知の問題)。
            'scan_filter_enabled': 'false',
        }.items(),
    )
    # 実機と同じく、自律側の /cmd_vel_smooth を twist_mux が仲裁してドライバへ渡す。
    twist_mux = Node(
        package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
        parameters=[os.path.join(
            get_package_share_directory('daifuku_config'), 'robot', 'robot', 'twist_mux.yaml',
        ), {'use_sim_time': GAZEBO}],
        remappings=[('cmd_vel_out', 'cmd_vel_mux')],
    )
    robot = gazebo_nodes(workdir) if GAZEBO else [fake_robot(map_yaml)]
    return LaunchDescription([
        *robot,
        twist_mux,
        navigation,
        launch_testing.actions.ReadyToTest(),
    ])


def fake_robot(map_yaml: str) -> ExecuteProcess:
    return ExecuteProcess(
        cmd=[sys.executable, str(HERE / 'fake_robot.py'), '--ros-args',
             '-p', f'map_yaml:={map_yaml}',
             '-p', f'x:={START[0]}', '-p', f'y:={START[1]}', '-p', f'yaw:={START[2]}'],
        name='e2e_fake_robot', output='screen',
    )


def gazebo_nodes(workdir: Path) -> list:
    urdf = workdir / 'robot/raspicat_description/urdf/raspicat_plain.urdf'
    return [
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[{'robot_description': urdf.read_text(), 'use_sim_time': True}],
        ),
        ExecuteProcess(
            cmd=[sys.executable, str(HERE / 'gazebo_bridge.py'), '--ros-args',
                 '-p', f'x:={START[0]}', '-p', f'y:={START[1]}', '-p', f'yaw:={START[2]}'],
            name='e2e_gazebo_bridge', output='screen',
        ),
    ]


def descendant_pids(executable: str) -> list[int]:
    """このテストが立てたプロセスのうち、実行ファイル名が executable のもの.

    名前だけで探すと、同じホストで動く別の試験のノードまで止めてしまう。
    """
    parents: dict[int, tuple[int, str]] = {}
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit():
            continue
        try:
            stat = (entry / 'stat').read_text()
            argv0 = (entry / 'cmdline').read_bytes().split(b'\0')[0].decode(errors='replace')
        except OSError:
            continue
        parents[int(entry.name)] = (int(stat.rsplit(')', 1)[1].split()[1]), Path(argv0).name)

    def ours(pid: int) -> bool:
        while pid > 1:
            pid = parents.get(pid, (0, ''))[0]
            if pid == os.getpid():
                return True
        return False

    return [pid for pid, (_, name) in parents.items() if name == executable and ours(pid)]


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angle_diff(a: float, b: float) -> float:
    return abs(math.atan2(math.sin(a - b), math.cos(a - b)))


class TestNavigationEndToEnd(unittest.TestCase):
    """テストは名前順に走り、前のテストが残した機体の状態を引き継ぐ."""

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node(
            'e2e_probe', parameter_overrides=[Parameter('use_sim_time', value=GAZEBO)],
        )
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
        cls.faults = cls.node.create_client(SetParameters, 'e2e_fake_robot/set_parameters')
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
        if GAZEBO and self.truth is not None:
            pose = self.truth.pose.pose
            truth = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
            self.fail(
                f'{what} did not happen within {timeout:.0f} s: '
                f'truth={truth}, estimate={self.estimated_pose()}, '
                f'speed={self.truth_speed():.4f}, distance={self.path_length:.2f}, '
                f'collision={self.collision}',
            )
        self.fail(f'{what} did not happen within {timeout:.0f} s')

    def wait_future(self, future, timeout: float, what: str):
        self.spin_until(future.done, timeout, what)
        return future.result()

    def set_faults(self, **faults) -> None:
        self.assertTrue(self.faults.wait_for_service(timeout_sec=10), 'fake robot parameters')
        request = SetParameters.Request()
        request.parameters = [Parameter(n, value=v).to_parameter_msg() for n, v in faults.items()]
        response = self.wait_future(self.faults.call_async(request), 10, 'fault injection')
        self.assertTrue(all(result.successful for result in response.results))

    def inject(self, **faults) -> None:
        """故障を入れ、テストの終わりに故障なしへ戻す."""
        self.addCleanup(self.set_faults, **{name: FAULTS[name] for name in faults})
        self.set_faults(**faults)

    def pause(self, executable: str) -> None:
        """ノードを止めたままにする (ハングアップ)。テストの終わりに再開させる."""
        pids = descendant_pids(executable)
        self.assertEqual(len(pids), 1, f'{executable} processes started by this test: {pids}')
        os.kill(pids[0], signal.SIGSTOP)
        self.addCleanup(os.kill, pids[0], signal.SIGCONT)

    def resume(self) -> None:
        """故障を持ち込んだ cleanup を、テストの途中で先に実行する."""
        self.doCleanups()

    def start_driving(self, target: tuple[float, float]):
        type(self).path_length = 0.0
        handle = self.wait_future(
            self.navigate.send_goal_async(self.goal(*target)), 30, 'goal acceptance',
        )
        self.assertTrue(handle.accepted)
        self.spin_until(lambda: self.truth_speed() > 0.05, 60, 'robot starts moving')
        return handle

    def assert_stops(self, what: str) -> None:
        self.spin_until(lambda: self.truth_speed() < STOPPED_SPEED, MAX_STOP_S, f'stop {what}')

    def assert_arrives(self, handle, target: tuple[float, float]) -> None:
        """推定ではなく真値でゴールに着き、壁に触れず、その場で止まり続ける."""
        result = self.wait_future(handle.get_result_async(), 240, 'navigation result')
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        position = self.truth.pose.pose.position
        distance = math.hypot(position.x - target[0], position.y - target[1])
        self.assertLess(distance, GOAL_TOLERANCE_M, f'arrived {distance:.2f} m from goal')
        self.assert_no_collision()
        self.assert_stays_stopped('after arrival')

    def assert_no_collision(self) -> None:
        self.assertIsNone(self.collision, 'robot footprint overlapped a wall at (x, y, yaw)')

    def assert_stays_stopped(self, what: str) -> None:
        self.spin_until(self.truth_stopped, 3, f'stop {what}')
        stopped_at = time.monotonic()
        while time.monotonic() - stopped_at < HOLD_STOPPED_S:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            self.assertTrue(
                self.truth_stopped(), f'robot moved again {what}: {self.truth_speed()}',
            )

    def truth_stopped(self) -> bool:
        if GAZEBO:
            twist = self.truth.twist.twist
            return (math.hypot(twist.linear.x, twist.linear.y) < GAZEBO_STILL_LINEAR
                    and abs(twist.angular.z) < GAZEBO_STILL_ANGULAR)
        return self.truth_speed() < STOPPED_SPEED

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
        self.spin_until(lambda: self.truth is not None, 180 if GAZEBO else 10, 'ground truth')
        if GAZEBO:
            # usim は電源を入れるまで速度指令を車輪へ渡さない。
            motor = self.node.create_client(SetBool, 'motor_power')
            self.assertTrue(motor.wait_for_service(timeout_sec=10), 'Gazebo motor power service')
            result = self.wait_future(
                motor.call_async(SetBool.Request(data=True)), 10, 'Gazebo motor power',
            )
            self.assertTrue(result.success, result.message)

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
        target = GAZEBO_GOAL if GAZEBO else GOAL
        handle = self.start_driving(target)

        # Then: 真値でゴールに着き、遠回りしていない。
        self.assert_arrives(handle, target)
        self.assertLess(
            self.path_length, MAX_GOAL_PATH_M, f'travelled {self.path_length:.1f} m to the goal',
        )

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

    # ここから故障注入。走行中に故障を入れ、機体が止まるかゴールに着くかを真値で見る。
    # ゴールは仕切りのこちらと向こうを交互に使い、毎回回り込ませる。

    @FAKE_ONLY
    def test_05_scan_dropout_stops_then_recovers(self):
        handle = self.start_driving(CANCEL_GOAL)
        self.inject(fault_scan_drop=True)
        self.assert_stops('after scan dropout')
        self.assert_stays_stopped('while scans are missing')
        self.resume()
        self.assert_arrives(handle, CANCEL_GOAL)

    @FAKE_ONLY
    def test_06_stale_scans_stop_robot(self):
        handle = self.start_driving(GOAL)
        self.inject(fault_scan_age=1.0)
        self.assert_stops('with 1.0 s old scans')
        self.resume()
        self.assert_arrives(handle, GOAL)

    @FAKE_ONLY
    def test_07_slightly_late_scans_reach_goal(self):
        self.inject(fault_scan_age=0.2)
        self.assert_arrives(self.start_driving(CANCEL_GOAL), CANCEL_GOAL)

    @FAKE_ONLY
    def test_08_odometry_dropout_stops_then_recovers(self):
        handle = self.start_driving(GOAL)
        self.inject(fault_odom_drop=True)
        self.assert_stops('after odometry dropout')
        self.resume()
        self.assert_arrives(handle, GOAL)

    @FAKE_ONLY
    def test_09_slow_motor_response_reaches_goal(self):
        self.inject(fault_cmd_delay=0.2)
        self.assert_arrives(self.start_driving(CANCEL_GOAL), CANCEL_GOAL)

    @FAKE_ONLY
    def test_10_odometry_scale_error_reaches_goal(self):
        self.inject(fault_odom_scale=1.1)
        self.assert_arrives(self.start_driving(GOAL), GOAL)

    @FAKE_ONLY
    def test_11_planner_hang_stops_robot(self):
        handle = self.start_driving(CANCEL_GOAL)
        self.pause('vi_planner')
        self.assert_stops('after vi_planner hangs')
        self.resume()
        self.assert_arrives(handle, CANCEL_GOAL)

    @FAKE_ONLY
    def test_12_dropped_scans_reach_goal(self):
        self.inject(fault_scan_drop_ratio=0.3)
        self.assert_arrives(self.start_driving(GOAL), GOAL)

    @FAKE_ONLY
    def test_13_smoother_hang_stops_robot(self):
        handle = self.start_driving(CANCEL_GOAL)
        self.pause('velocity_smoother')
        self.assert_stops('after velocity_smoother hangs')
        self.resume()
        self.assert_arrives(handle, CANCEL_GOAL)


@launch_testing.post_shutdown_test()
class TestProcessesExit(unittest.TestCase):

    def test_all_processes_exit_cleanly(self, proc_info):
        # 走行中に落ちたノードもここで非ゼロの終了コードとして現れる (use_respawn は既定 false)。
        launch_testing.asserts.assertExitCodes(proc_info, [0, -2, -15])
