from unittest.mock import MagicMock

from manipulation_interfaces.action import Pick, Place
import pytest
from rclpy.action import GoalResponse
from rclpy.task import Future

from manipulation_pipeline.skill_server import PickPlaceSkillServer
from manipulation_pipeline.skill_steps import TCP_OFFSET


class FakeGoalHandle:
    """
    Stand-in for rclpy's ServerGoalHandle.

    cancel_after=N reports a cancel request from the (N+1)-th check onwards.
    """

    def __init__(self, request, cancel_after=None):
        self.request = request
        self.cancel_after = cancel_after
        self.cancel_checks = 0
        self.feedback = []
        self.status = None

    @property
    def is_cancel_requested(self):
        self.cancel_checks += 1
        return self.cancel_after is not None and self.cancel_checks > self.cancel_after

    def publish_feedback(self, feedback):
        self.feedback.append((feedback.step_index, feedback.current_step))

    def succeed(self):
        self.status = 'succeeded'

    def abort(self):
        self.status = 'aborted'

    def canceled(self):
        self.status = 'canceled'


def _done(value):
    future = Future()
    future.set_result(value)
    return future


def _action_client(results):
    """Mock ActionClient whose goals finish with the given results in order (None = hang)."""
    client = MagicMock()
    client.server_is_ready.return_value = True
    client.sent_goals = []
    client.inner_handles = []
    results = iter(results)

    def send_goal_async(goal):
        client.sent_goals.append(goal)
        handle = MagicMock(accepted=True)
        result = next(results, MagicMock(success=True))
        handle.get_result_async.return_value = \
            Future() if result is None else _done(MagicMock(result=result))
        client.inner_handles.append(handle)
        return _done(handle)

    client.send_goal_async.side_effect = send_goal_async
    return client


@pytest.fixture
def server():
    node = PickPlaceSkillServer()
    node.move_client = _action_client([])
    node.gripper_client = _action_client([])
    node.scene_client = MagicMock()
    node.scene_client.service_is_ready.return_value = True
    node.scene_client.call_async.side_effect = lambda request: _done(MagicMock(success=True))
    node._lookup_frame_position = MagicMock(return_value=(0.5, 0.0, 0.02))
    yield node
    node.destroy_node()


def _pick_handle(cancel_after=None):
    request = Pick.Goal()
    request.object_frame = 'object'
    return FakeGoalHandle(request, cancel_after)


def _place_handle(cancel_after=None):
    request = Place.Goal()
    request.target_frame = 'platform'
    return FakeGoalHandle(request, cancel_after)


# ---------- goal acceptance ----------

def test_place_is_rejected_while_hand_is_empty(server):
    goal = Place.Goal()
    goal.target_frame = 'platform'
    assert server._place_goal(goal) == GoalResponse.REJECT


def test_pick_is_rejected_while_holding_an_object(server):
    server.held_object_size = 0.04
    goal = Pick.Goal()
    goal.object_frame = 'object'
    assert server._pick_goal(goal) == GoalResponse.REJECT


def test_only_one_skill_runs_at_a_time(server):
    goal = Pick.Goal()
    goal.object_frame = 'object'
    assert server._pick_goal(goal) == GoalResponse.ACCEPT
    assert server._pick_goal(goal) == GoalResponse.REJECT
    server._release()
    assert server._pick_goal(goal) == GoalResponse.ACCEPT


def test_goal_without_frame_is_rejected(server):
    assert server._pick_goal(Pick.Goal()) == GoalResponse.REJECT


# ---------- Pick ----------

def test_pick_runs_all_steps_and_holds_the_object(server):
    handle = _pick_handle()
    result = server._execute_pick(handle)

    assert handle.status == 'succeeded' and result.success
    assert server.held_object_size == pytest.approx(0.04)
    assert [name for _, name in handle.feedback] == [
        'open-gripper', 'approach-pick', 'descend-pick', 'grasp', 'attach-object', 'retreat-pick']
    assert server.scene_client.call_async.call_count == 2  # add, attach


def test_pick_sends_flange_targets_and_linear_flags_to_move_to_pose(server):
    server._execute_pick(_pick_handle())
    goals = server.move_client.sent_goals

    assert [g.linear for g in goals] == [False, True, True]
    assert all(g.allow_free_space_fallback == g.linear for g in goals)
    descend = goals[1].target.pose.position
    assert (descend.x, descend.y) == pytest.approx((0.5, 0.0))
    assert descend.z == pytest.approx(0.02 + TCP_OFFSET)


def test_pick_closes_gripper_to_half_the_object_size(server):
    handle = _pick_handle()
    handle.request.object_size = 0.06
    server._execute_pick(handle)
    widths = [g.command.position for g in server.gripper_client.sent_goals]
    assert widths == pytest.approx([server.GRIPPER_OPEN, 0.03])


def test_pick_aborts_when_object_frame_is_missing(server):
    server._lookup_frame_position.return_value = None
    handle = _pick_handle()
    result = server._execute_pick(handle)

    assert handle.status == 'aborted'
    assert result.failed_step == 'lookup-object'
    assert server.move_client.sent_goals == []


def test_failed_move_is_retried_after_moving_home_then_aborts(server):
    failure = MagicMock(success=False)
    server.move_client = _action_client([failure, MagicMock(success=True), failure])
    handle = _pick_handle()
    result = server._execute_pick(handle)

    assert handle.status == 'aborted'
    assert result.failed_step == 'approach-pick'
    goals = server.move_client.sent_goals
    assert len(goals) == 3  # attempt, recovery home, attempt
    home = goals[1].target.pose.position
    assert (home.x, home.y, home.z) == pytest.approx(server.HOME_POSE_XYZ)
    assert server.held_object_size is None


def test_cancel_between_steps_stops_the_skill(server):
    handle = _pick_handle(cancel_after=2)  # third step boundary sees the cancel
    result = server._execute_pick(handle)

    assert handle.status == 'canceled'
    assert result.failed_step == 'descend-pick'
    assert len(server.move_client.sent_goals) == 1


def test_cancel_during_a_move_cancels_the_move_to_pose_goal(server):
    server.move_client = _action_client([None])  # first move never finishes
    handle = _pick_handle(cancel_after=2)  # passes two step checks, then cancels
    result = server._execute_pick(handle)

    assert handle.status == 'canceled'
    assert result.failed_step == 'approach-pick'
    server.move_client.inner_handles[0].cancel_goal_async.assert_called_once()


def test_unavailable_move_server_fails_the_step(server):
    server.move_client.server_is_ready.return_value = False
    handle = _pick_handle()
    result = server._execute_pick(handle)
    assert handle.status == 'aborted'
    assert result.failed_step == 'approach-pick'


# ---------- Place ----------

def test_place_puts_object_on_surface_and_empties_the_hand(server):
    server.held_object_size = 0.04
    server._lookup_frame_position.return_value = (0.0, 0.5, 0.10)
    handle = _place_handle()
    result = server._execute_place(handle)

    assert handle.status == 'succeeded' and result.success
    assert server.held_object_size is None
    descend = server.move_client.sent_goals[1].target.pose.position
    assert descend.z == pytest.approx(0.10 + 0.02 + 0.005 + TCP_OFFSET)
    assert [g.command.position for g in server.gripper_client.sent_goals] == \
        pytest.approx([server.GRIPPER_OPEN])


def test_place_keeps_holding_when_it_fails_before_release(server):
    server.held_object_size = 0.04
    server.move_client = _action_client([MagicMock(success=False)] * 4)
    handle = _place_handle()
    server._execute_place(handle)

    assert handle.status == 'aborted'
    assert server.held_object_size == pytest.approx(0.04)


def test_pick_then_place(server):
    assert server._execute_pick(_pick_handle()).success
    server._lookup_frame_position.return_value = (0.0, 0.5, 0.10)
    assert server._execute_place(_place_handle()).success
    assert server.held_object_size is None
