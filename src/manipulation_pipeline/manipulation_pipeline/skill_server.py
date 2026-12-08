import threading

from control_msgs.action import GripperCommand
from manipulation_interfaces.action import MoveToPose, Pick, Place
from moveit_msgs.msg import CollisionObject
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from manipulation_pipeline.pick_place_node import GRASP_ORIENTATION, make_pose, PickPlaceNode
from manipulation_pipeline.scene import attached_object_scene, object_scene
from manipulation_pipeline.skill_steps import flange_target, pick_steps, place_steps
from manipulation_pipeline.waiting import ABORTED, DONE, wait_for_future

OK = 'ok'
FAILED = 'failed'
CANCELED = 'canceled'


class PickPlaceSkillServer(Node):
    """
    Pick and Place as ROS 2 action servers (/skills/pick, /skills/place).

    Each skill is a short list of steps from skill_steps.py. Every arm motion is
    sent to the MoveToPose skill (C++, manipulation_skills), which owns planner
    choice, timeouts and the straight-line fallback. This node adds the gripper,
    the planning scene, a retry with a recovery move home, and cancellation
    between and during steps.

    Place is only accepted while an object is held, and Pick only while the
    hand is empty, so the skills can't be called in an order that makes no sense.
    """

    PLANNING_FRAME = PickPlaceNode.PLANNING_FRAME
    HAND_LINK = PickPlaceNode.HAND_LINK
    TOUCH_LINKS = PickPlaceNode.TOUCH_LINKS
    OBJECT_ID = PickPlaceNode.OBJECT_ID
    DEFAULT_OBJECT_SIZE = PickPlaceNode.OBJECT_SIZE
    GRIPPER_OPEN = PickPlaceNode.GRIPPER_OPEN
    HOME_POSE_XYZ = PickPlaceNode.HOME_POSE_XYZ
    MAX_ATTEMPTS = PickPlaceNode.MAX_ATTEMPTS

    # MoveToPose has its own timeout per planning attempt (8 s) and may try a
    # second planner, so this outer limit is only a safety net.
    MOVE_TIMEOUT_SEC = 20.0
    GRIPPER_TIMEOUT_SEC = 4.0
    SCENE_TIMEOUT_SEC = 3.0

    def __init__(self):
        super().__init__('pick_place_skills')
        group = ReentrantCallbackGroup()

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.move_client = ActionClient(
            self, MoveToPose, 'skills/move_to_pose', callback_group=group)
        self.gripper_client = ActionClient(
            self, GripperCommand, '/panda_hand_controller/gripper_cmd', callback_group=group)
        self.scene_client = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene', callback_group=group)

        # edge length of the object in the hand, None when the hand is empty
        self.held_object_size = None
        self._busy = False
        self._lock = threading.Lock()

        self.pick_server = ActionServer(
            self, Pick, 'skills/pick',
            execute_callback=self._execute_pick,
            goal_callback=self._pick_goal,
            cancel_callback=self._accept_cancel,
            callback_group=group)
        self.place_server = ActionServer(
            self, Place, 'skills/place',
            execute_callback=self._execute_place,
            goal_callback=self._place_goal,
            cancel_callback=self._accept_cancel,
            callback_group=group)

        self.get_logger().info('Pick and Place skills ready.')

    # ---------- goal and cancel callbacks ----------

    def _pick_goal(self, goal):
        if not goal.object_frame:
            return self._reject('pick', 'no object_frame given')
        if self.held_object_size is not None:
            return self._reject('pick', 'the hand is already holding an object')
        return self._claim('pick')

    def _place_goal(self, goal):
        if not goal.target_frame:
            return self._reject('place', 'no target_frame given')
        if self.held_object_size is None:
            return self._reject('place', 'no object is held')
        return self._claim('place')

    def _claim(self, skill):
        with self._lock:
            if self._busy:
                return self._reject(skill, 'another skill is running')
            self._busy = True
        return GoalResponse.ACCEPT

    def _release(self):
        with self._lock:
            self._busy = False

    def _reject(self, skill, reason):
        self.get_logger().warn(f'Rejecting {skill} goal: {reason}.')
        return GoalResponse.REJECT

    def _accept_cancel(self, _goal_handle):
        # rclpy rejects cancel requests unless a callback accepts them
        return CancelResponse.ACCEPT

    # ---------- skills ----------

    def _execute_pick(self, goal_handle):
        request = goal_handle.request
        size = request.object_size if request.object_size > 0.0 else self.DEFAULT_OBJECT_SIZE
        try:
            position = self._lookup_frame_position(request.object_frame)
            if position is None:
                return self._finish(
                    goal_handle, Pick.Result(), 'lookup-object',
                    message=f'TF frame "{request.object_frame}" is not available')
            scene = object_scene(self.PLANNING_FRAME, self.OBJECT_ID, position, size)
            if not self._apply_scene(scene, 'add-object'):
                return self._finish(
                    goal_handle, Pick.Result(), 'add-object',
                    message='could not add the object to the planning scene')
            failed_step, status = self._run_steps(goal_handle, Pick, pick_steps(position), size)
            return self._finish(goal_handle, Pick.Result(), failed_step,
                                canceled=status == CANCELED)
        finally:
            self._release()

    def _execute_place(self, goal_handle):
        request = goal_handle.request
        size = self.held_object_size
        try:
            position = self._lookup_frame_position(request.target_frame)
            if position is None:
                return self._finish(
                    goal_handle, Place.Result(), 'lookup-target',
                    message=f'TF frame "{request.target_frame}" is not available')
            steps = place_steps(position, size)
            failed_step, status = self._run_steps(goal_handle, Place, steps, size)
            return self._finish(goal_handle, Place.Result(), failed_step,
                                canceled=status == CANCELED)
        finally:
            self._release()

    def _run_steps(self, goal_handle, action_type, steps, object_size):
        """Run the steps in order. Return (None, OK) or (failed step, status)."""
        feedback = action_type.Feedback()
        feedback.step_count = len(steps)
        for index, step in enumerate(steps, start=1):
            if goal_handle.is_cancel_requested:
                return step.name, CANCELED
            feedback.current_step = step.name
            feedback.step_index = index
            goal_handle.publish_feedback(feedback)

            status = self._run_step(step, goal_handle, object_size)
            if status != OK:
                return step.name, status
        return None, OK

    def _run_step(self, step, goal_handle, object_size):
        if step.kind == 'move':
            return self._move_with_recovery(step, goal_handle)
        if step.kind == 'gripper':
            width = object_size / 2.0 if step.close else self.GRIPPER_OPEN
            return self._gripper(width, step.name, goal_handle)

        attach = step.operation == 'attach'
        scene = attached_object_scene(
            self.HAND_LINK, self.OBJECT_ID, self.TOUCH_LINKS,
            CollisionObject.ADD if attach else CollisionObject.REMOVE)
        if not self._apply_scene(scene, step.name):
            return FAILED
        # the held state follows the planning scene, so a skill that stops
        # halfway still leaves it correct
        self.held_object_size = object_size if attach else None
        return OK

    def _finish(self, goal_handle, result, failed_step=None, message='step failed',
                canceled=False):
        result.failed_step = failed_step or ''
        if failed_step is None:
            result.success = True
            result.message = 'done'
            goal_handle.succeed()
            self.get_logger().info('Skill succeeded.')
        elif canceled:
            result.message = 'canceled'
            goal_handle.canceled()
            self.get_logger().info(f'Skill canceled at step "{failed_step}".')
        else:
            result.message = message
            goal_handle.abort()
            self.get_logger().error(f'Skill aborted at step "{failed_step}": {result.message}')
        return result

    # ---------- arm, gripper and scene ----------

    def _move_with_recovery(self, step, goal_handle):
        target = make_pose(self.PLANNING_FRAME, *flange_target(step.position), GRASP_ORIENTATION)
        for attempt in range(1, self.MAX_ATTEMPTS + 1):
            self.get_logger().info(f'[{step.name}] attempt {attempt}/{self.MAX_ATTEMPTS}')
            status = self._move(target, step.linear, step.name, goal_handle)
            if status != FAILED:
                return status
            if attempt < self.MAX_ATTEMPTS:
                self.get_logger().warn(f'[{step.name}] failed, moving home before retrying.')
                home = make_pose(self.PLANNING_FRAME, *self.HOME_POSE_XYZ)
                if self._move(home, False, 'recovery-to-home', goal_handle) == CANCELED:
                    return CANCELED
        self.get_logger().error(f'[{step.name}] failed after {self.MAX_ATTEMPTS} attempts.')
        return FAILED

    def _move(self, target, linear, description, goal_handle):
        goal = MoveToPose.Goal()
        goal.target = target
        goal.linear = linear
        goal.allow_free_space_fallback = linear
        return self._send_and_wait(
            self.move_client, goal, self.MOVE_TIMEOUT_SEC, description, goal_handle,
            succeeded=lambda result: result.success)

    def _gripper(self, width, description, goal_handle):
        goal = GripperCommand.Goal()
        goal.command.position = width
        goal.command.max_effort = 20.0
        # when the fingers close on the object they stall before the commanded
        # width, so reached_goal is false on a good grasp; any result counts
        return self._send_and_wait(
            self.gripper_client, goal, self.GRIPPER_TIMEOUT_SEC, description, goal_handle,
            succeeded=lambda result: True)

    def _send_and_wait(self, client, goal, timeout_sec, description, goal_handle, succeeded):
        if not client.server_is_ready():
            self.get_logger().error(f'[{description}] action server not available.')
            return FAILED

        send_future = client.send_goal_async(goal)
        # A cancel is only acted on once the goal is accepted, so the inner goal
        # can be cancelled too and doesn't start after this skill has returned.
        if wait_for_future(send_future, timeout_sec) != DONE:
            self.get_logger().error(f'[{description}] timed out waiting for goal acceptance.')
            return FAILED
        inner = send_future.result()
        if inner is None or not inner.accepted:
            self.get_logger().error(f'[{description}] goal rejected.')
            return FAILED

        result_future = inner.get_result_async()
        status = wait_for_future(
            result_future, timeout_sec,
            should_abort=lambda: goal_handle.is_cancel_requested)
        if status != DONE:
            inner.cancel_goal_async()
            if status == ABORTED:
                self.get_logger().info(f'[{description}] canceled.')
                return CANCELED
            self.get_logger().error(f'[{description}] timed out waiting for result, cancelled.')
            return FAILED

        if not succeeded(result_future.result().result):
            self.get_logger().error(f'[{description}] failed.')
            return FAILED
        self.get_logger().info(f'[{description}] succeeded.')
        return OK

    def _apply_scene(self, scene, description):
        if not self.scene_client.service_is_ready():
            self.get_logger().error(f'[{description}] /apply_planning_scene not available.')
            return False
        request = ApplyPlanningScene.Request()
        request.scene = scene
        future = self.scene_client.call_async(request)
        if wait_for_future(future, self.SCENE_TIMEOUT_SEC) != DONE:
            self.get_logger().error(f'[{description}] timed out applying the planning scene.')
            return False
        if not future.result().success:
            self.get_logger().error(f'[{description}] planning scene update rejected.')
            return False
        self.get_logger().info(f'[{description}] succeeded.')
        return True

    def _lookup_frame_position(self, frame):
        try:
            tf = self.tf_buffer.lookup_transform(self.PLANNING_FRAME, frame, Time())
        except TransformException as ex:
            self.get_logger().error(f'TF2 lookup for "{frame}" failed: {ex}')
            return None
        t = tf.transform.translation
        return (t.x, t.y, t.z)


def main():
    rclpy.init()
    node = PickPlaceSkillServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
