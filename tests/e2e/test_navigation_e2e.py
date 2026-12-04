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

from collections.abc import Callable, Mapping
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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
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
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Float32, Int16
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
import yaml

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
# Gazebo では開けた区間で、実際に車輪を動かして走行と停止を確認する。
GAZEBO_GOAL = (3.0, 0.5)
GAZEBO_CANCEL_GOAL = (3.0, 2.5)
GAZEBO_MAX_GOAL_PATH_M = 5.0
# START から GOAL へ仕切りの上端を回る最短経路は約 10 m。
MAX_GOAL_PATH_M = 15.0
MAX_GOAL_TIME_S = 120.0
# 取り消しの試験で走らせる先。ゴール到達後の位置から仕切りの向こうへ戻る。
CANCEL_GOAL = (1.0, 2.5)
# GOAL の近くの柱 (x 9.0〜9.6, y 3.2〜3.6) の手前と、その中心。推定だけを柱の中へ飛ばす。
PILLAR_STAGE = (9.3, 2.6)
PILLAR_INSIDE = (9.3, 3.4)
# 止まった後、再び動き出さないことを見る時間。
HOLD_STOPPED_S = 1.0
# 入力の途絶やノードの停止から機体が止まるまでの上限。姿勢の鮮度上限 (emcl2 で 0.5 s)、
# smoother の velocity_timeout (1.0 s)、ドライバの cmd_vel_timeout (1.0 s) に余裕を足した値。
# 手元の実測は 0.7〜1.1 s。
MAX_STOP_S = 2.0
# 実機の自前ドライバの設定。偽ロボットも同じ猶予で指令断を止める。
DRIVER_YAML = HERE.parents[1] / 'src/daifuku_config/robot/robot/raspicat_driver.yaml'


@pytest.mark.launch_test
def generate_test_description():
    if GAZEBO:
        workdir = Path(os.environ['E2E_GAZEBO_WORK'])
        map_yaml = workdir / 'e2e_map.yaml'
    else:
        workdir = Path(tempfile.mkdtemp(prefix='daifuku_e2e_'))
        map_yaml = write_map(workdir)
    TestNavigationEndToEnd.map_yaml = map_yaml
    return navigation_stack(map_yaml)


def navigation_stack(
    map_path: Path, arguments: Mapping[str, str] | None = None,
) -> LaunchDescription:
    """公開入口と、通常の E2E と同じ駆動経路を起動する."""
    map_yaml = str(map_path)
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
            **(arguments or {}),
        }.items(),
    )
    robot = gazebo_nodes(map_path.parent) if GAZEBO else fake_robot_nodes(map_yaml)
    return LaunchDescription([
        *robot, velocity_mux(), navigation, launch_testing.actions.ReadyToTest(),
    ])


def velocity_mux() -> Node:
    """実機と同じく /cmd_vel_smooth と手動指令を仲裁する."""
    return Node(
        package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
        parameters=[os.path.join(
            get_package_share_directory('daifuku_config'), 'robot', 'robot', 'twist_mux.yaml',
        ), {'use_sim_time': GAZEBO}],
        remappings=[('cmd_vel_out', 'cmd_vel_mux')],
    )


def fake_robot_nodes(
    map_yaml: str, pose: tuple[float, float, float] = START,
) -> list[Node | ExecuteProcess]:
    # 実機と同じ設定のゲームパッド操作。/joy はテストが出す。LED の出し先は無い。
    teleop = Node(
        package='daifuku_robot', executable='joy_teleop.py', name='joy_teleop', output='screen',
        parameters=[os.path.join(
            get_package_share_directory('daifuku_config'), 'robot', 'robot', 'joy_teleop.yaml',
        ), {'leds': False}],
    )
    robot = ExecuteProcess(
        cmd=[sys.executable, str(HERE / 'fake_robot.py'), '--ros-args',
             '-p', f'map_yaml:={map_yaml}',
             '-p', f'x:={pose[0]}', '-p', f'y:={pose[1]}', '-p', f'yaw:={pose[2]}',
             '-p', f'cmd_vel_timeout:={driver_cmd_vel_timeout()}'],
        name='e2e_fake_robot', output='screen',
    )
    return [robot, teleop]


def gazebo_nodes(workdir: Path) -> list[Node | ExecuteProcess]:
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


def driver_cmd_vel_timeout() -> float:
    driver = yaml.safe_load(DRIVER_YAML.read_text())['raspicat_driver']['ros__parameters']
    return float(driver['cmd_vel_timeout'])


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


class NavigationProbe(unittest.TestCase):
    """公開起動したスタックを ROS と真値で観測する."""

    map_yaml: Path

    @classmethod
    def setUpClass(cls) -> None:
        rclpy.init()
        cls.node = rclpy.create_node(
            'e2e_probe', parameter_overrides=[Parameter('use_sim_time', value=GAZEBO)],
        )
        cls.truth: Odometry | None = None
        cls.grid: Grid = read_map(cls.map_yaml)
        # 機体の外形が壁に掛かった最初の真値の姿勢。偽ロボットには衝突判定が無い。
        cls.collision: tuple[float, float, float] | None = None
        # 真値の累積走行距離。各テストが走り始める前に 0 に戻す。
        cls.path_length = 0.0
        cls.last_position: tuple[float, float] | None = None
        cls.maps: list[OccupancyGrid] = []
        cls.node.create_subscription(Odometry, 'e2e/ground_truth', cls._on_truth, 10)
        # ドライバへ届いた最後の指令。
        cls.last_command: Twist | None = None
        cls.node.create_subscription(Twist, 'cmd_vel_mux', cls._on_command, 10)
        cls.node.create_subscription(
            OccupancyGrid, 'map', cls.maps.append,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        cls.tf_buffer = Buffer()
        cls.tf_listener = TransformListener(cls.tf_buffer, cls.node)
        cls.initial_pose = cls.node.create_publisher(
            PoseWithCovarianceStamped, 'initialpose', 1,
        )
        cls.joy = cls.node.create_publisher(Joy, 'joy', 10)
        cls.teleop_commands: list[Twist] = []
        cls.node.create_subscription(Twist, 'cmd_vel_teleop', cls.teleop_commands.append, 10)
        cls.tones: list[int] = []
        cls.node.create_subscription(Int16, 'buzzer', lambda msg: cls.tones.append(msg.data), 10)
        cls.alpha_samples: list[float] = []
        cls.node.create_subscription(Float32, 'alpha', lambda msg: cls.alpha_samples.append(
            msg.data,
        ), 10)
        cls.max_scan_age = 0.0
        cls.node.create_subscription(LaserScan, 'scan_raw', cls._on_scan, 10)
        cls.faults = cls.node.create_client(SetParameters, 'e2e_fake_robot/set_parameters')
        cls.navigate = ActionClient(cls.node, NavigateToPose, 'navigate_to_pose')
        cls.waypoints = ActionClient(cls.node, FollowWaypoints, 'follow_waypoints')

    @classmethod
    def tearDownClass(cls) -> None:
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_command(cls, msg: Twist) -> None:
        cls.last_command = msg

    @classmethod
    def _on_scan(cls, msg: LaserScan) -> None:
        age = cls.node.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds
        cls.max_scan_age = max(cls.max_scan_age, age / 1e9)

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
        if self.truth is not None:
            pose = self.truth.pose.pose
            truth = (pose.position.x, pose.position.y, yaw_of(pose.orientation))
            self.fail(
                f'{what} did not happen within {timeout:.0f} s: '
                f'truth={truth}, estimate={self.estimated_pose()}, '
                f'linear={self.truth.twist.twist.linear.x:.4f}, '
                f'angular={self.truth.twist.twist.angular.z:.4f}, '
                f'distance={self.path_length:.2f}, collision={self.collision}',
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

    def start_driving(self, target: tuple[float, float], *, yaw: float = 0.0):
        type(self).path_length = 0.0
        handle = self.wait_future(
            self.navigate.send_goal_async(self.goal(*target, yaw=yaw)), 30, 'goal acceptance',
        )
        self.assertTrue(handle.accepted)
        self.spin_until(lambda: self.truth_speed() > 0.05, 60, 'robot starts moving')
        return handle

    def assert_stops(self, what: str) -> None:
        self.spin_until(lambda: self.truth_speed() < STOPPED_SPEED, MAX_STOP_S, f'stop {what}')

    def assert_arrives(self, handle, target: tuple[float, float], timeout: float = 240) -> None:
        """推定ではなく真値でゴールに着き、壁に触れず、その場で止まり続ける."""
        result = self.wait_future(handle.get_result_async(), timeout, 'navigation result')
        self.assertEqual(result.status, GoalStatus.STATUS_SUCCEEDED)
        position = self.truth.pose.pose.position
        distance = math.hypot(position.x - target[0], position.y - target[1])
        self.assertLess(distance, GOAL_TOLERANCE_M, f'arrived {distance:.2f} m from goal')
        self.assert_no_collision()
        self.assert_stays_stopped('after arrival')

    def setUp(self) -> None:
        # 衝突はそのテストの失敗にし、後続のテストへ持ち越さない。
        type(self).collision = None

    def assert_no_collision(self) -> None:
        self.assertIsNone(self.collision, 'robot footprint overlapped a wall at (x, y, yaw)')

    def assert_stays_stopped(
        self, what: str, check_sample: Callable[[Odometry], None] | None = None,
        *, duration: float = HOLD_STOPPED_S,
    ) -> None:
        def stamp() -> int:
            truth = self.truth
            return Time.from_msg(truth.header.stamp).nanoseconds if truth is not None else 0

        self.spin_until(
            lambda: self.truth is not None and self.truth_stopped(), 3, f'stop {what}',
        )
        previous = stamp()
        self.spin_until(lambda: stamp() > previous, 1, f'fresh ground truth during stop {what}')
        first = previous = stamp()
        started = time.monotonic()
        while True:
            truth = self.truth
            assert truth is not None
            if not self.truth_stopped():
                twist = truth.twist.twist
                self.fail(
                    f'robot moved again {what}: linear={twist.linear.x:.4f} m/s, '
                    f'angular={twist.angular.z:.4f} rad/s',
                )
            if check_sample is not None:
                check_sample(truth)
            elapsed = time.monotonic() - started
            if previous - first >= duration * 1e9 and elapsed >= duration:
                return
            self.spin_until(
                lambda: stamp() > previous, min(1.0, duration * 3.0 + 2.0 - elapsed),
                f'fresh ground truth during stop {what}',
            )
            previous = stamp()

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

    def localization_error(self) -> tuple[float, float] | None:
        """推定と真値の (位置の差 [m], 向きの差 [rad])。TF が引けなければ None."""
        estimate = self.estimated_pose()
        if estimate is None:
            return None
        truth = self.truth.pose.pose
        return (
            math.hypot(estimate[0] - truth.position.x, estimate[1] - truth.position.y),
            angle_diff(estimate[2], yaw_of(truth.orientation)),
        )

    def estimate_blocked(self) -> bool | None:
        """推定位置のセルが地図で占有なら True。TF が引けなければ None."""
        estimate = self.estimated_pose()
        if estimate is None:
            return None
        i = math.floor((estimate[0] - self.grid.origin[0]) / self.grid.resolution)
        j = math.floor((estimate[1] - self.grid.origin[1]) / self.grid.resolution)
        return bool(self.grid.occupied[j, i])

    def localized(self) -> bool:
        error = self.localization_error()
        return (error is not None and error[0] < LOCALIZATION_TOLERANCE_M
                and error[1] < LOCALIZATION_TOLERANCE_RAD)

    def goal(self, x: float, y: float, *, yaw: float = 0.0) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def seed_localization(
        self, pose: tuple[float, float, float] = START,
        *, variances: tuple[float, float] = (0.04, 0.03),
    ) -> None:
        self.spin_until(lambda: self.truth is not None, 30, 'ground truth')
        self.spin_until(
            lambda: self.initial_pose.get_subscription_count() > 0, 30, 'initialpose subscriber',
        )
        seed = PoseWithCovarianceStamped()
        seed.header.frame_id = 'map'
        seed.pose.pose.position.x, seed.pose.pose.position.y = pose[0], pose[1]
        seed.pose.pose.orientation.z = math.sin(pose[2] / 2.0)
        seed.pose.pose.orientation.w = math.cos(pose[2] / 2.0)
        seed.pose.covariance[0] = seed.pose.covariance[7] = variances[0]
        seed.pose.covariance[35] = variances[1]
        self.initial_pose.publish(seed)
        self.spin_until(self.localized, 30, 'localization convergence')


class TestNavigationEndToEnd(NavigationProbe):
    """テストは名前順に走り、前のテストが残した機体の状態を引き継ぐ."""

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
        self.seed_localization()

    def test_03_reaches_goal(self):
        # 偽ロボットでは仕切りの向こうへ、Gazebo では開けた区間へゴールを送る。
        target = GAZEBO_GOAL if GAZEBO else GOAL
        max_distance = GAZEBO_MAX_GOAL_PATH_M if GAZEBO else MAX_GOAL_PATH_M
        deadline = time.monotonic() + MAX_GOAL_TIME_S
        handle = self.start_driving(target)

        # Then: 真値でゴールに着き、遠回りしていない。
        self.assert_arrives(handle, target, deadline - time.monotonic())
        self.assertLess(
            self.path_length, max_distance, f'travelled {self.path_length:.1f} m to the goal',
        )

    def test_04_cancel_stops_robot(self):
        # Given: 走行中。
        target = GAZEBO_CANCEL_GOAL if GAZEBO else CANCEL_GOAL
        handle = self.wait_future(
            self.navigate.send_goal_async(self.goal(*target)), 30, 'goal acceptance',
        )
        self.assertTrue(handle.accepted)
        self.spin_until(lambda: self.truth_speed() > 0.05, 60, 'robot starts moving')

        # When: 取り消す。
        self.wait_future(handle.cancel_goal_async(), 10, 'cancel response')

        # Then: 取り消しとして終わり、計画側がゼロを送って止まり続ける。
        # ドライバの猶予切れで止まったのを取り消しと取り違えないよう、最後の指令を見る。
        result = self.wait_future(handle.get_result_async(), 10, 'cancel result')
        self.assertEqual(result.status, GoalStatus.STATUS_CANCELED)
        self.spin_until(
            lambda: self.last_command is not None
            and abs(self.last_command.linear.x) + abs(self.last_command.angular.z) == 0.0,
            3, 'zero command after cancel',
        )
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
        # emcl2 は古い取得時刻にも最新の odom を使うため、短い配信遅延の範囲で試す。
        type(self).max_scan_age = 0.0
        self.inject(fault_scan_jitter=0.08)
        self.assert_arrives(self.start_driving(CANCEL_GOAL), CANCEL_GOAL)
        self.assertGreaterEqual(self.max_scan_age, 0.04, 'expected delayed scan deliveries')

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

    @FAKE_ONLY
    def test_14_kidnapped_robot_relocalizes(self):
        # オドメトリには出さずに真値だけをずらし、現在の設定で膨張リセットが起きるか見る。
        config = Path(get_package_share_directory('daifuku_config')) / 'localization/emcl2.yaml'
        threshold = yaml.safe_load(config.read_text())['emcl2']['ros__parameters'][
            'alpha_threshold'
        ]
        self.spin_until(self.localized, 5, 'localization before displacement')
        before_x = self.truth.pose.pose.position.x
        self.inject(fault_shift=[0.6, 0.0, 0.0])
        self.alpha_samples.clear()
        self.spin_until(
            lambda: self.truth.pose.pose.position.x > before_x + 0.5
            and any(alpha < threshold for alpha in self.alpha_samples),
            5, 'displacement and expansion reset',
        )
        self.spin_until(self.localized, 5, 'localization recovery after expansion reset')
        self.assert_stays_stopped('after expansion reset')
        self.assert_arrives(self.start_driving(GOAL), GOAL)

    @FAKE_ONLY
    def test_15_pose_jump_into_obstacle_recovers(self):
        # 柱の手前に止め、推定だけを柱の中へ飛ばしてからゴールを送る。
        self.assert_arrives(self.start_driving(PILLAR_STAGE), PILLAR_STAGE)
        seed = PoseWithCovarianceStamped()
        seed.header.frame_id = 'map'
        seed.pose.pose.position.x, seed.pose.pose.position.y = PILLAR_INSIDE
        seed.pose.pose.orientation = self.truth.pose.pose.orientation
        seed.pose.covariance[0] = seed.pose.covariance[7] = 0.01
        seed.pose.covariance[35] = 0.01
        self.initial_pose.publish(seed)
        self.spin_until(lambda: self.estimate_blocked() is True, 5, 'estimate inside the pillar')
        type(self).path_length = 0.0
        handle = self.wait_future(
            self.navigate.send_goal_async(self.goal(*CANCEL_GOAL)), 30, 'goal acceptance',
        )
        self.assertTrue(handle.accepted)
        self.spin_until(lambda: self.estimate_blocked() is False, 10, 'estimate leaves the pillar')
        self.spin_until(self.localized, 15, 'localization recovery after pose jump')
        self.assert_arrives(handle, CANCEL_GOAL)

    @FAKE_ONLY
    def test_16_teleop_works_without_lidar(self):
        # Given: テレオペを始める前から LiDAR を模したスキャンを止める。
        self.inject(fault_scan_drop=True)
        joy = Joy(axes=[0.0] * 6, buttons=[0] * 15)
        timer = self.node.create_timer(0.05, lambda: self.joy.publish(joy))
        self.addCleanup(self.node.destroy_timer, timer)
        # When: START を長押しして teleop に入り、左スティックを左へ倒す (その場で左旋回)。
        joy.buttons[6] = 1
        self.teleop_commands.clear()
        self.spin_until(lambda: bool(self.teleop_commands), 5, 'teleop mode')
        joy.buttons[6] = 0
        joy.axes[0] = 1.0
        # Then: 指令が twist_mux を通ってドライバに届き、機体が回る。
        self.spin_until(lambda: self.truth.twist.twist.angular.z > 0.3, 5, 'teleop turn')
        # 倒すのをやめれば止まる。
        joy.axes[0] = 0.0
        self.assert_stops('after releasing the stick')
        self.assert_stays_stopped('after releasing the stick')
        # START をもう一度長押しして teleop を切る (後続の試験を自律側へ戻す)。
        # 切れたときの旋律は 1976 Hz から始まる (src/joy_buttons.py の TUNE_*)。
        joy.buttons[6] = 1
        self.tones.clear()
        self.spin_until(lambda: 1976 in self.tones, 5, 'teleop off')
        joy.buttons[6] = 0
        self.assert_no_collision()


@launch_testing.post_shutdown_test()
class TestProcessesExit(unittest.TestCase):

    def test_all_processes_exit_cleanly(self, proc_info):
        # 走行中に落ちたノードもここで非ゼロの終了コードとして現れる (use_respawn は既定 false)。
        launch_testing.asserts.assertExitCodes(proc_info, [0, -2, -15])
