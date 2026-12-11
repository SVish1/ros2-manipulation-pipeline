"""
Robot Framework keyword library for the manipulation pipeline.

Starts the simulation and the pipeline's nodes as real ROS 2 processes, sends
goals to MoveIt and the gripper, injects faults (an action server that stalls
or rejects goals, an unreachable target), and checks the result through TF and
MoveIt's planning scene rather than through log text alone.

The timeout and recovery keywords drive the real PickPlaceNode code
(_send_and_wait, _move_with_recovery) in-process, so what is tested is the
node's own monitoring logic, talking to real action servers over DDS.
"""
import math
import os
import signal
import subprocess
import threading
import time

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from robot.api import logger
from robot.api.deco import keyword, library
from tf2_ros import Buffer, TransformException, TransformListener

from control_msgs.action import FollowJointTrajectory, GripperCommand
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import GetPlanningScene

from manipulation_pipeline.pick_place_node import PickPlaceNode, make_pose

PACKAGE = 'manipulation_pipeline'
PLANNING_FRAME = 'panda_link0'
ACTION_TYPES = {
    'MoveGroup': MoveGroup,
    'GripperCommand': GripperCommand,
    'FollowJointTrajectory': FollowJointTrajectory,
}
MOVEIT_SUCCESS = 1


def _rotate(q, v):
    """Rotate vector v by quaternion q (x, y, z, w)."""
    x, y, z, w = q
    vx, vy, vz = v
    # t = 2 * cross(q.xyz, v); v' = v + w * t + cross(q.xyz, t)
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + (y * tz - z * ty),
            vy + w * ty + (z * tx - x * tz),
            vz + w * tz + (x * ty - y * tx))


@library(scope='SUITE', auto_keywords=False)
class ManipulationLibrary:
    """Keywords for testing the ROS 2 pick-and-place pipeline end to end."""

    def __init__(self, log_dir='ros_logs'):
        self._log_dir = os.path.abspath(log_dir)
        self._procs = {}
        self._last_run = None
        self._helper = None
        self._executor = None
        self._spin_thread = None
        self._pick_place = None
        self._fault_server = None
        self._fault = {'mode': 'stall', 'goals': 0, 'cancelled': 0}
        self._last_goal = None
        self._recoveries = 0

    # ------------------------------------------------------------------ ROS setup

    def _ros(self):
        """Start rclpy and a helper node spun in a background thread (once)."""
        if self._helper is not None:
            return self._helper
        if not rclpy.ok():
            rclpy.init()
        self._helper = Node('robot_test_helper')
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self._helper)
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self._helper)
        self._spin_thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin_thread.start()
        return self._helper

    def _pick_place_node(self):
        """In-process PickPlaceNode, the code under test for monitor/recovery."""
        if self._pick_place is None:
            self._ros()
            self._pick_place = PickPlaceNode()
        return self._pick_place

    @staticmethod
    def _wait_until(condition, timeout, message):
        deadline = time.monotonic() + float(timeout)
        while time.monotonic() < deadline:
            if condition():
                return
            time.sleep(0.1)
        raise AssertionError(f'{message} (waited {float(timeout):.0f} s)')

    # ------------------------------------------------------------------ processes

    def _spawn(self, name, cmd):
        if name in self._procs and self._procs[name][0].poll() is None:
            raise AssertionError(f'Process "{name}" is already running.')
        os.makedirs(self._log_dir, exist_ok=True)
        log_path = os.path.join(self._log_dir, f'{name}.log')
        log_file = open(log_path, 'w')
        proc = subprocess.Popen(cmd, stdout=log_file, stderr=subprocess.STDOUT,
                                start_new_session=True)
        self._procs[name] = (proc, log_file, log_path)
        logger.info(f'Started {name} (pid {proc.pid}): {" ".join(cmd)}\nLog: {log_path}')

    @keyword
    def start_simulation(self, timeout=90):
        """Launch MoveIt 2 + ros2_control (headless) and wait until it can move the arm."""
        self._spawn('sim', ['ros2', 'launch', PACKAGE, 'sim.launch.py', 'rviz:=false'])
        self.wait_for_action_server('/move_action', 'MoveGroup', timeout)
        self.wait_for_action_server(
            '/panda_arm_controller/follow_joint_trajectory', 'FollowJointTrajectory', timeout)
        self.wait_for_action_server(
            '/panda_hand_controller/gripper_cmd', 'GripperCommand', timeout)

    @keyword
    def start_node(self, executable, *parameters):
        """Start a node of this package, e.g. ``Start Node  scene_broadcaster  publish_object:=false``."""
        cmd = ['ros2', 'run', PACKAGE, executable]
        if parameters:
            cmd += ['--ros-args'] + [arg for p in parameters for arg in ('-p', p)]
        self._spawn(executable, cmd)

    @keyword
    def process_should_be_running(self, name):
        """Fail if a started process has exited."""
        proc = self._procs[name][0]
        if proc.poll() is not None:
            raise AssertionError(
                f'"{name}" exited with code {proc.returncode}; see {self._procs[name][2]}')

    @keyword
    def stop_process(self, name, timeout=10):
        """Stop a process with SIGINT (like Ctrl+C), then SIGKILL if it does not exit."""
        proc, log_file, _ = self._procs.pop(name)
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=float(timeout))
            except subprocess.TimeoutExpired:
                logger.warn(f'{name} ignored SIGINT; killing it.')
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
        log_file.close()

    @keyword
    def stop_all_processes(self):
        """Stop every started process and shut down ROS (suite teardown)."""
        for name in list(self._procs):
            if name != 'sim':
                self.stop_process(name)
        if 'sim' in self._procs:
            self.stop_process('sim', timeout=20)
        if self._executor is not None:
            self._executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()

    @keyword
    def run_node_to_completion(self, executable, timeout=180):
        """Run a node until it exits; return its exit code. Output goes to the log."""
        os.makedirs(self._log_dir, exist_ok=True)
        start = time.monotonic()
        try:
            done = subprocess.run(['ros2', 'run', PACKAGE, executable], capture_output=True,
                                  text=True, timeout=float(timeout))
        except subprocess.TimeoutExpired as ex:
            raise AssertionError(f'{executable} did not finish within {timeout} s') from ex
        output = done.stdout + done.stderr
        self._last_run = output
        with open(os.path.join(self._log_dir, f'{executable}.log'), 'w') as f:
            f.write(output)
        logger.info(f'{executable} exited with {done.returncode} after '
                    f'{time.monotonic() - start:.1f} s:\n{output}')
        return done.returncode

    @keyword
    def last_run_output_should_contain(self, text):
        """Check the output of the last ``Run Node To Completion``."""
        if text not in (self._last_run or ''):
            raise AssertionError(f'Output does not contain "{text}".')

    @keyword
    def last_run_output_should_not_contain(self, text):
        """Check the output of the last ``Run Node To Completion``."""
        if text in (self._last_run or ''):
            raise AssertionError(f'Output unexpectedly contains "{text}".')

    # ------------------------------------------------------------------ ROS graph / TF

    @keyword
    def wait_for_action_server(self, name, action_type, timeout=30):
        """Wait until an action server of the given type (e.g. ``MoveGroup``) is available."""
        client = ActionClient(self._ros(), ACTION_TYPES[action_type], name)
        try:
            if not client.wait_for_server(timeout_sec=float(timeout)):
                raise AssertionError(f'Action server {name} not available after {timeout} s')
        finally:
            client.destroy()

    @keyword
    def wait_for_tf_frame(self, frame, timeout=30):
        """Wait until ``frame`` can be looked up from the planning frame."""
        self._ros()
        self._wait_until(
            lambda: self._tf_buffer.can_transform(PLANNING_FRAME, frame, Time()),
            timeout, f'TF frame "{frame}" never appeared')

    @keyword
    def get_frame_position(self, frame):
        """Return (x, y, z) of ``frame`` in the planning frame."""
        self.wait_for_tf_frame(frame, timeout=5)
        try:
            t = self._tf_buffer.lookup_transform(PLANNING_FRAME, frame, Time())
        except TransformException as ex:
            raise AssertionError(f'TF lookup for "{frame}" failed: {ex}') from ex
        p = t.transform.translation
        return (p.x, p.y, p.z)

    @keyword
    def frame_should_be_near(self, frame, x, y, z, tolerance=0.01):
        """Fail unless ``frame`` is within ``tolerance`` metres of (x, y, z)."""
        self._assert_near(frame, self.get_frame_position(frame), (x, y, z), tolerance)

    @staticmethod
    def _assert_near(what, actual, expected, tolerance):
        expected = tuple(float(v) for v in expected)
        error = math.dist(actual, expected)
        logger.info(f'{what}: actual ({actual[0]:.4f}, {actual[1]:.4f}, {actual[2]:.4f}), '
                    f'expected ({expected[0]:.4f}, {expected[1]:.4f}, {expected[2]:.4f}), '
                    f'error {error * 1000:.1f} mm')
        if error > float(tolerance):
            raise AssertionError(
                f'{what} is {error * 1000:.1f} mm from the expected position '
                f'(tolerance {float(tolerance) * 1000:.1f} mm).')

    # ------------------------------------------------------------------ goals

    @keyword
    def send_gripper_goal(self, position, timeout=5):
        """Command the real gripper to ``position`` (per finger, m); return True on success."""
        node = self._pick_place_node()
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = 20.0
        ok, _ = node._send_and_wait(node.gripper_client, goal, float(timeout), 'robot-gripper')
        return ok

    @keyword
    def send_move_goal(self, x, y, z, linear=False):
        """Send a MoveIt goal putting the fingertips at (x, y, z); return MoveIt's error code."""
        node = self._pick_place_node()
        pose = node._tcp_pose(float(x), float(y), float(z))
        goal = node._build_move_goal(pose, linear in (True, 'True', 'true'))
        ok, result = node._send_and_wait(
            node.move_client, goal, node.MOVE_TIMEOUT_SEC, 'robot-move')
        code = result.error_code.val if ok else None
        logger.info(f'MoveIt error code: {code}')
        return code

    @keyword
    def move_should_succeed(self, x, y, z):
        """Send a MoveIt goal and fail unless MoveIt reports SUCCESS."""
        code = self.send_move_goal(x, y, z)
        if code != MOVEIT_SUCCESS:
            raise AssertionError(f'MoveIt returned error code {code}, expected SUCCESS (1).')

    # ------------------------------------------------------------------ fault injection

    @keyword
    def start_faulty_gripper_server(self, name, mode='stall'):
        """
        Serve GripperCommand at ``name`` with a fault.

        ``stall``: accept goals but never finish them until cancelled.
        ``reject``: reject every goal.
        """
        node = self._ros()
        self._fault.update(mode=mode, goals=0, cancelled=0)

        def on_goal(_request):
            self._fault['goals'] += 1
            return GoalResponse.REJECT if self._fault['mode'] == 'reject' else GoalResponse.ACCEPT

        def execute(goal_handle):
            deadline = time.monotonic() + 60.0
            while not goal_handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.05)
            if goal_handle.is_cancel_requested:
                self._fault['cancelled'] += 1
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return GripperCommand.Result()

        self._fault_server = ActionServer(
            node, GripperCommand, name, execute_callback=execute, goal_callback=on_goal,
            cancel_callback=lambda _handle: CancelResponse.ACCEPT)

    @keyword
    def stop_faulty_gripper_server(self):
        """Remove the fault-injecting action server."""
        if self._fault_server is not None:
            self._fault_server.destroy()
            self._fault_server = None

    @keyword
    def send_goal_through_node_monitor(self, server, timeout_sec):
        """
        Send a gripper goal to ``server`` through PickPlaceNode's execution monitor.

        Returns True if the monitor reported success. The elapsed time is kept
        for ``Last Goal Should Have Taken Between``.
        """
        node = self._pick_place_node()
        client = ActionClient(node, GripperCommand, server)
        try:
            if not client.wait_for_server(timeout_sec=10.0):
                raise AssertionError(f'Action server {server} not available')
            start = time.monotonic()
            ok, _ = node._send_and_wait(
                client, GripperCommand.Goal(), float(timeout_sec), 'robot-monitor')
            self._last_goal = {'ok': ok, 'elapsed': time.monotonic() - start}
        finally:
            client.destroy()
        logger.info(f'Monitor returned {ok} after {self._last_goal["elapsed"]:.2f} s')
        return ok

    @keyword
    def last_goal_should_have_taken_between(self, minimum, maximum):
        """Check how long the last monitored goal took, in seconds."""
        elapsed = self._last_goal['elapsed']
        if not float(minimum) <= elapsed <= float(maximum):
            raise AssertionError(
                f'Goal took {elapsed:.2f} s, expected {minimum}–{maximum} s.')

    @keyword
    def faulty_server_should_have_received_cancel(self, timeout=3):
        """Fail unless the stalled goal was cancelled by the node."""
        self._wait_until(lambda: self._fault['cancelled'] >= 1, timeout,
                         'The stalled goal was never cancelled')

    @keyword
    def move_with_recovery_to(self, x, y, z):
        """
        Run PickPlaceNode._move_with_recovery to fingertip target (x, y, z).

        Returns its result and counts recovery-to-home moves for
        ``Recovery Count Should Be``.
        """
        node = self._pick_place_node()
        original = node._recover_to_home
        self._recoveries = 0

        def counting_recover():
            self._recoveries += 1
            original()

        node._recover_to_home = counting_recover
        try:
            return node._move_with_recovery(
                node._tcp_pose(float(x), float(y), float(z)), 'robot-recovery')
        finally:
            node._recover_to_home = original

    @keyword
    def recovery_count_should_be(self, expected):
        """Check how many recovery-to-home moves the last ``Move With Recovery To`` made."""
        if self._recoveries != int(expected):
            raise AssertionError(
                f'{self._recoveries} recovery move(s), expected {int(expected)}.')

    @keyword
    def arm_should_be_at_home(self, tolerance=0.02):
        """Fail unless the flange is at PickPlaceNode's home pose."""
        home = make_pose(PLANNING_FRAME, *PickPlaceNode.HOME_POSE_XYZ).pose.position
        self._assert_near('Flange (panda_link8)', self.get_frame_position('panda_link8'),
                          (home.x, home.y, home.z), tolerance)

    # ------------------------------------------------------------------ planning scene

    @keyword
    def get_planning_scene_object_position(self, object_id='object'):
        """Return the position of a world collision object from MoveIt's planning scene."""
        node = self._ros()
        client = node.create_client(GetPlanningScene, '/get_planning_scene')
        try:
            if not client.wait_for_service(timeout_sec=10.0):
                raise AssertionError('/get_planning_scene not available')
            request = GetPlanningScene.Request()
            request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            future = client.call_async(request)
            self._wait_until(future.done, 10, 'No reply from /get_planning_scene')
        finally:
            node.destroy_client(client)
        objects = {o.id: o for o in future.result().scene.world.collision_objects}
        if object_id not in objects:
            raise AssertionError(
                f'"{object_id}" is not a world object in the planning scene '
                f'(found: {sorted(objects) or "none"}). Is it still attached to the robot?')
        obj = objects[object_id]
        origin, q = obj.pose.position, obj.pose.orientation
        offset = obj.primitive_poses[0].position if obj.primitive_poses else None
        rotated = _rotate((q.x, q.y, q.z, q.w),
                          (offset.x, offset.y, offset.z) if offset else (0.0, 0.0, 0.0))
        return (origin.x + rotated[0], origin.y + rotated[1], origin.z + rotated[2])

    @keyword
    def object_should_rest_on_platform(self, object_id='object', tolerance=0.02):
        """Fail unless the object sits on top of the ``platform`` frame."""
        px, py, pz = self.get_frame_position('platform')
        expected_z = pz + PickPlaceNode.OBJECT_SIZE / 2 + PickPlaceNode.PLACE_CLEARANCE
        self._assert_near(f'Object "{object_id}"',
                          self.get_planning_scene_object_position(object_id),
                          (px, py, expected_z), tolerance)
