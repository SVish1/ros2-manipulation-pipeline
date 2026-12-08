from manipulation_interfaces.action import MoveToPose, Pick, Place
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from manipulation_pipeline.pick_place_node import make_pose, PickPlaceNode


class TaskRunner(Node):
    """
    Pick-and-place written as a short chain of skill calls.

    This does the same job as the 12-step state machine in pick_place_node.py,
    but the task only says *what* to do (pick this, place it there, go home).
    How each step is done lives in the skills, so a new task is a few lines.
    """

    SERVER_WAIT_SEC = 10.0
    SKILL_TIMEOUT_SEC = 120.0

    def __init__(self):
        super().__init__('task_runner')
        self.object_frame = self.declare_parameter('object_frame', 'object').value
        self.target_frame = self.declare_parameter('target_frame', 'platform').value

        self.pick_client = ActionClient(self, Pick, 'skills/pick')
        self.place_client = ActionClient(self, Place, 'skills/place')
        self.move_client = ActionClient(self, MoveToPose, 'skills/move_to_pose')

    def run(self):
        for name, client in (('skills/pick', self.pick_client),
                             ('skills/place', self.place_client),
                             ('skills/move_to_pose', self.move_client)):
            if not client.wait_for_server(timeout_sec=self.SERVER_WAIT_SEC):
                self.get_logger().error(f'Skill server {name} not available.')
                return False

        pick = Pick.Goal()
        pick.object_frame = self.object_frame
        place = Place.Goal()
        place.target_frame = self.target_frame
        home = MoveToPose.Goal()
        home.target = make_pose(PickPlaceNode.PLANNING_FRAME, *PickPlaceNode.HOME_POSE_XYZ)

        for name, client, goal in (('pick', self.pick_client, pick),
                                   ('place', self.place_client, place),
                                   ('return-home', self.move_client, home)):
            if not self.call_skill(name, client, goal):
                self.get_logger().error(f'Task stopped: skill "{name}" did not succeed.')
                return False

        self.get_logger().info('Task completed: object picked and placed.')
        return True

    def call_skill(self, name, client, goal):
        """Send one skill goal and block until it finishes. Return True on success."""
        send_future = client.send_goal_async(
            goal, feedback_callback=lambda msg: self._log_feedback(name, msg.feedback))
        rclpy.spin_until_future_complete(self, send_future, timeout_sec=self.SERVER_WAIT_SEC)
        handle = send_future.result() if send_future.done() else None
        if handle is None or not handle.accepted:
            self.get_logger().error(f'[{name}] goal rejected.')
            return False

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(
            self, result_future, timeout_sec=self.SKILL_TIMEOUT_SEC)
        if not result_future.done():
            self.get_logger().error(f'[{name}] no result in time, cancelling.')
            handle.cancel_goal_async()
            return False

        result = result_future.result().result
        if not result.success:
            failed_step = getattr(result, 'failed_step', '')
            where = f' at step "{failed_step}"' if failed_step else ''
            self.get_logger().error(f'[{name}] failed{where}: {result.message}')
            return False
        self.get_logger().info(f'[{name}] done.')
        return True

    def _log_feedback(self, name, feedback):
        if hasattr(feedback, 'current_step'):
            self.get_logger().info(
                f'[{name}] {feedback.step_index}/{feedback.step_count} {feedback.current_step}')


def main():
    rclpy.init()
    node = TaskRunner()
    success = node.run()
    node.destroy_node()
    rclpy.shutdown()
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
