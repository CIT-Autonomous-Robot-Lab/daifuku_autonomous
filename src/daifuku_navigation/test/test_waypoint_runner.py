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
"""waypoint_runner が停止点で止まり、パネル無しの再開要求で続きを走ることを確かめる."""

import importlib.util
from pathlib import Path
import time
from typing import Callable

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from nav2_msgs import msg as nav2_msg
from nav2_msgs.action import FollowWaypoints, NavigateToPose
from nav_msgs.msg import Path as Route
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.task import Future
from std_msgs.msg import Bool, Empty, Int32, Int32MultiArray, String

SOURCE = Path(__file__).resolve().parents[1] / 'src' / 'waypoint_runner.py'
SPEC = importlib.util.spec_from_file_location('waypoint_runner', SOURCE)
runner_module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner_module)
LATCHED = runner_module.LATCHED


def route(xs):
    msg = Route()
    msg.header.frame_id = 'map'
    for x in xs:
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.pose.position.x = float(x)
        pose.pose.orientation.w = 1.0
        msg.poses.append(pose)
    return msg


class Harness(Node):
    """vi_planner の follow_waypoints と、パネル・ゲームパッドの出すトピックの代役."""

    def __init__(self, start_server=True):
        super().__init__('waypoint_runner_harness')
        self.goals = []
        self.hold = False
        self.release = Future()
        self.goal_response: Future | None = None
        self.goal_pending = False
        self.accept_cancels = False
        self.active_goal: ServerGoalHandle | None = None
        self.missed_index: int | None = None
        self.status = ''
        self.next = None
        self.ready: bool | None = None
        self.server: ActionServer | None = None
        if start_server:
            self.start_server()
        self.route_pub = self.create_publisher(Route, 'waypoint/route', LATCHED)
        self.stops_pub = self.create_publisher(Int32MultiArray, 'waypoint/stops', LATCHED)
        self.start_pub = self.create_publisher(Empty, 'waypoint/start', 10)
        self.resume_pub = self.create_publisher(Empty, 'waypoint/resume', 10)
        self.create_subscription(String, 'waypoint/status', self._on_status, LATCHED)
        self.create_subscription(Int32, 'waypoint/next', self._on_next, LATCHED)
        self.create_subscription(Bool, 'waypoint/ready', self._on_ready, LATCHED)

    def start_server(self):
        self.server = ActionServer(
            self, FollowWaypoints, 'follow_waypoints', self._execute,
            goal_callback=self._accept_goal, cancel_callback=self._accept_cancel,
            callback_group=ReentrantCallbackGroup(),
        )

    def _accept_cancel(self, _goal: ServerGoalHandle) -> CancelResponse:
        return CancelResponse.ACCEPT if self.accept_cancels else CancelResponse.REJECT

    async def _execute(self, goal_handle):
        self.active_goal = goal_handle
        self.goals.append([p.pose.position.x for p in goal_handle.request.poses])
        if self.hold:
            await self.release
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        result = FollowWaypoints.Result()
        if self.missed_index is not None:
            field_type = result.get_fields_and_field_types()['missed_waypoints']
            if 'WaypointStatus' in field_type:
                result.missed_waypoints = [
                    nav2_msg.WaypointStatus(waypoint_index=self.missed_index)]
            elif 'MissedWaypoint' in field_type:
                result.missed_waypoints = [nav2_msg.MissedWaypoint(index=self.missed_index)]
            else:
                result.missed_waypoints = [self.missed_index]
        return result

    async def _accept_goal(self, _goal: FollowWaypoints.Goal) -> GoalResponse:
        if self.goal_response is None:
            return GoalResponse.ACCEPT
        self.goal_pending = True
        return await self.goal_response

    def _on_status(self, msg):
        self.status = msg.data

    def _on_next(self, msg):
        self.next = msg.data

    def _on_ready(self, msg: Bool) -> None:
        self.ready = msg.data


@pytest.fixture
def system(request):
    rclpy.init()
    runner = runner_module.WaypointRunner()
    start_server = getattr(request, 'param', True)
    harness = Harness(start_server)
    executor = SingleThreadedExecutor()
    executor.add_node(runner)
    executor.add_node(harness)

    def spin_until(predicate, what):
        deadline = time.monotonic() + 10.0
        while not predicate():
            assert time.monotonic() < deadline, f'timed out waiting for {what}'
            executor.spin_once(timeout_sec=0.05)

    for publisher in (harness.route_pub, harness.stops_pub,
                      harness.start_pub, harness.resume_pub):
        spin_until(lambda p=publisher: p.get_subscription_count() > 0, 'runner subscriptions')
    if start_server:
        spin_until(runner._client.server_is_ready, 'follow_waypoints server')
    harness.stops_pub.publish(Int32MultiArray(data=[1]))
    harness.route_pub.publish(route([0, 1, 2, 3]))
    spin_until(lambda: runner._stops == {1}, 'stop flags')
    spin_until(lambda: harness.status == 'Route received: 4 waypoint(s)', 'route')
    try:
        yield runner, harness, spin_until
    finally:
        executor.shutdown()
        if harness.server is not None:
            harness.server.destroy()
        runner.destroy_node()
        harness.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('system', [False], indirect=True)
def test_notifies_runner_readiness_without_dispatching_earlier_requests(system):
    _, harness, spin_until = system
    spin_until(lambda: harness.ready is False, 'runner not ready')
    harness.start_pub.publish(Empty())
    spin_until(lambda: harness.status.endswith('server is unavailable'), 'early start rejected')

    harness.start_server()
    spin_until(lambda: harness.ready is True, 'runner discovers action server')
    received_until = time.monotonic() + 0.5
    spin_until(lambda: bool(harness.goals) or time.monotonic() >= received_until,
               'observation after canceled start')
    assert harness.goals == []
    stopped_at_first_stop(harness, spin_until)
    assert harness.server is not None
    harness.server.destroy()
    harness.server = None
    spin_until(lambda: harness.ready is False, 'runner notices server loss')


def stopped_at_first_stop(harness, spin_until):
    harness.start_pub.publish(Empty())
    # status と next は別トピックなので、両方そろうまで待つ。
    spin_until(lambda: harness.next == 2 and harness.status.startswith('Stopped at waypoint 1'),
               'pause at the stop waypoint')
    assert harness.goals == [[0.0, 1.0]]


def test_stop_waypoint_pauses_and_resume_alone_continues(system):
    _, harness, spin_until = system
    stopped_at_first_stop(harness, spin_until)
    # パネルを通さない再開 (ゲームパッドの B と同じ経路) だけで続きを走る。
    harness.resume_pub.publish(Empty())
    spin_until(lambda: harness.next == 0 and harness.status.startswith('Succeeded'),
               'second segment')
    assert harness.goals == [[0.0, 1.0], [2.0, 3.0]]


@pytest.mark.parametrize(('missed_index', 'resumable'), [(1, False), (0, True)])
def test_only_reaching_the_stop_waypoint_allows_resume(
    system: tuple[
        runner_module.WaypointRunner, Harness, Callable[[Callable[[], bool], str], None],
    ],
    missed_index: int,
    resumable: bool,
) -> None:
    _, harness, spin_until = system
    harness.hold = True
    harness.missed_index = missed_index
    harness.start_pub.publish(Empty())
    spin_until(lambda: harness.next == -1 and bool(harness.goals), 'segment in flight')
    harness.release.set_result(None)
    spin_until(lambda: harness.next != -1, 'segment finished')
    assert harness.next == (2 if resumable else 0)

    harness.missed_index = None
    harness.resume_pub.publish(Empty())
    if resumable:
        spin_until(lambda: len(harness.goals) == 2, 'resumed segment')
        assert harness.goals == [[0.0, 1.0], [2.0, 3.0]]
    else:
        spin_until(lambda: 'resume ignored' in harness.status, 'rejected resume')
        assert harness.goals == [[0.0, 1.0]]


def test_same_route_again_keeps_the_pause_but_a_new_route_drops_it(system):
    runner, harness, spin_until = system
    stopped_at_first_stop(harness, spin_until)
    # RViz の PC をつなぎ直すと同じ latch がもう一度届く。
    runner._on_route(route([0, 1, 2, 3]))
    harness.resume_pub.publish(Empty())
    spin_until(lambda: len(harness.goals) == 2, 'resumed segment')
    assert harness.goals[1] == [2.0, 3.0]
    spin_until(lambda: harness.next == 0, 'tour end')

    harness.start_pub.publish(Empty())
    spin_until(lambda: harness.next == 2, 'pause again')
    runner._on_route(route([5, 6, 7]))
    spin_until(lambda: harness.next == 0, 'pause dropped by the new route')
    harness.resume_pub.publish(Empty())
    spin_until(lambda: 'resume ignored' in harness.status, 'rejected resume')
    assert len(harness.goals) == 3


def test_resume_while_following_is_ignored(system):
    _, harness, spin_until = system
    harness.hold = True
    harness.start_pub.publish(Empty())
    spin_until(lambda: harness.goals and harness.next == -1, 'segment in flight')
    harness.resume_pub.publish(Empty())
    spin_until(lambda: harness.status == 'Already following - resume ignored', 'ignored')
    harness.release.set_result(None)
    spin_until(lambda: harness.next == 2, 'pause after release')
    assert harness.goals == [[0.0, 1.0]]


@pytest.mark.parametrize('result_still_pending', [False, True], ids=['paused', 'result-race'])
def test_cancel_prevents_resuming_the_tour(
    system: tuple[
        runner_module.WaypointRunner, Harness, Callable[[Callable[[], bool], str], None],
    ],
    result_still_pending: bool,
) -> None:
    _, harness, spin_until = system
    cancel = harness.create_publisher(Empty, 'waypoint/cancel', 10)
    if result_still_pending:
        harness.hold = True
        harness.start_pub.publish(Empty())
        spin_until(lambda: harness.next == -1 and bool(harness.goals), 'segment in flight')
    else:
        stopped_at_first_stop(harness, spin_until)

    spin_until(lambda: cancel.get_subscription_count() > 0, 'runner accepts tour cancellation')
    cancel.publish(Empty())
    if result_still_pending:
        # action の取消が成功結果に間に合わなかった場合を再現する。
        spin_until(lambda: harness.status.startswith('Cancel requested'), 'cancel received')
        harness.release.set_result(None)
        spin_until(lambda: harness.next != -1, 'segment result')
    else:
        spin_until(lambda: harness.next == 0, 'paused tour canceled')
    assert harness.next == 0

    harness.resume_pub.publish(Empty())
    spin_until(lambda: 'resume ignored' in harness.status, 'rejected resume')
    assert harness.goals == [[0.0, 1.0]]


def test_cancel_clears_resume_even_if_pending_goal_is_rejected(
    system: tuple[
        runner_module.WaypointRunner, Harness, Callable[[Callable[[], bool], str], None],
    ],
) -> None:
    runner, harness, spin_until = system
    stopped_at_first_stop(harness, spin_until)
    cancel = harness.create_publisher(Empty, 'waypoint/cancel', 10)
    spin_until(lambda: cancel.get_subscription_count() > 0, 'runner accepts tour cancellation')
    response = Future()
    harness.goal_response = response
    # runner はサーバ未検出なら再開を送らない。CI で一時的に未検出になったことがある。
    spin_until(runner._client.server_is_ready, 'follow_waypoints server')
    harness.resume_pub.publish(Empty())
    spin_until(lambda: harness.goal_pending and harness.next == -1, 'goal response pending')

    cancel.publish(Empty())
    spin_until(lambda: harness.status.startswith('Cancel requested'), 'cancel received')
    response.set_result(GoalResponse.REJECT)
    spin_until(lambda: harness.next != -1 and 'goal was rejected' in harness.status,
               'goal rejected')
    assert harness.next == 0

    harness.goal_response = None
    harness.resume_pub.publish(Empty())
    spin_until(lambda: 'resume ignored' in harness.status, 'rejected resume')
    assert harness.goals == [[0.0, 1.0]]


@pytest.mark.parametrize('system,action_type,action_name,prior_reply_pending', [
    (True, FollowWaypoints, 'follow_waypoints', False),
    (True, NavigateToPose, 'navigate_to_pose', False),
    (False, NavigateToPose, 'navigate_to_pose', True),
], indirect=['system'], ids=[
    'external-waypoints', 'external-single-goal', 'earlier-reply-pending',
])
def test_reconnected_panel_can_cancel_a_goal_sent_by_another_client(
    system, action_type: type[FollowWaypoints] | type[NavigateToPose], action_name: str,
    prior_reply_pending: bool,
) -> None:
    runner, harness, spin_until = system
    harness.hold = harness.accept_cancels = True

    async def execute_pose(handle: ServerGoalHandle) -> NavigateToPose.Result:
        harness.active_goal = handle
        await harness.release
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        return NavigateToPose.Result()

    pose_server = ActionServer(
        harness, NavigateToPose, 'navigate_to_pose', execute_pose,
        cancel_callback=harness._accept_cancel, callback_group=ReentrantCallbackGroup(),
    )
    origin = ActionClient(harness, action_type, action_name)
    panel = Node('reconnected_waypoint_panel')
    cancel = panel.create_publisher(Empty, 'waypoint/cancel', 10)
    received, reply = Future(), Future()
    pending_replies = 0

    async def hold_reply(
        _request: CancelGoal.Request, response: CancelGoal.Response,
    ) -> CancelGoal.Response:
        nonlocal pending_replies
        pending_replies += 1
        if not received.done():
            received.set_result(None)
        await reply
        pending_replies -= 1
        return response

    slow_server = None
    result = None
    try:
        spin_until(origin.server_is_ready, action_name)
        spin_until(lambda: cancel.get_subscription_count() > 0, 'reconnected cancel publisher')
        if prior_reply_pending:
            slow_server = harness.create_service(
                CancelGoal, 'follow_waypoints/_action/cancel_goal', hold_reply,
                callback_group=ReentrantCallbackGroup(),
            )
            spin_until(runner._cancel_clients['follow_waypoints'].service_is_ready,
                       'delayed waypoint cancel service')
            cancel.publish(Empty())
            spin_until(received.done, 'first waypoint cancellation received')
            spin_until(lambda: 'navigate_to_pose' not in runner._cancel_calls,
                       'first pose cancel answered before sending a pose goal')

        poses = route([0, 1]).poses
        goal = (FollowWaypoints.Goal(poses=poses) if action_type is FollowWaypoints
                else NavigateToPose.Goal(pose=poses[-1]))
        sent = origin.send_goal_async(goal)
        spin_until(sent.done, 'external action goal accepted')
        assert sent.result().accepted
        result = sent.result().get_result_async()
        spin_until(lambda: harness.active_goal is not None, 'external goal executing')
        cancel.publish(Empty())
        spin_until(lambda: harness.active_goal.is_cancel_requested, 'external goal canceling')
        harness.release.set_result(None)
        spin_until(result.done, 'external goal result')
        assert result.result().status == GoalStatus.STATUS_CANCELED
    finally:
        if result is not None and not result.done():
            if not harness.release.done():
                harness.release.set_result(None)
            spin_until(result.done, 'external goal cleanup')
        if slow_server is not None:
            reply.set_result(None)
            spin_until(lambda: pending_replies == 0, 'delayed cancel service cleanup')
            harness.destroy_service(slow_server)
        panel.destroy_node()
        origin.destroy()
        pose_server.destroy()


def test_cancel_before_goal_acceptance_cancels_the_late_goal(system) -> None:
    _, harness, spin_until = system
    harness.hold = harness.accept_cancels = True
    response = Future()
    harness.goal_response = response
    cancel = harness.create_publisher(Empty, 'waypoint/cancel', 10)
    spin_until(lambda: cancel.get_subscription_count() > 0, 'runner accepts tour cancellation')
    harness.start_pub.publish(Empty())
    spin_until(lambda: harness.goal_pending and harness.next == -1, 'goal response pending')

    cancel.publish(Empty())
    spin_until(lambda: harness.status.startswith('Cancel requested'), 'cancel received')
    response.set_result(GoalResponse.ACCEPT)
    spin_until(lambda: harness.active_goal is not None
               and harness.active_goal.is_cancel_requested, 'late goal canceling')
    harness.release.set_result(None)
    spin_until(lambda: harness.next == 0 and harness.status.startswith('Canceled'),
               'tour canceled without a resume point')
