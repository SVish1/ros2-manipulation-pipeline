# ROS 2 Fault-Tolerant Pick-and-Place Pipeline

A ROS 2 (Humble) manipulation pipeline that drives a **Franka Emika Panda** arm through a full pick-and-place task using **MoveIt 2**. It can locate the object from **RGB-D camera images** (colour segmentation with OpenCV and depth deprojection), passes the pose on through **TF2**, tracks it in the MoveIt planning scene while carrying it, uses straight-line moves near the object, monitors every motion with timeouts, and recovers automatically when a step fails.

The motions are packaged as reusable **robot skills exposed as ROS 2 actions**: `MoveToPose` in C++ and `Pick` / `Place` in Python, so a task is just a few skill calls.

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)
![MoveIt 2](https://img.shields.io/badge/MoveIt-2-blue)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Docker](https://img.shields.io/badge/Docker-ready-2496ED?logo=docker&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-vision-5C3EE8?logo=opencv&logoColor=white)
[![CI](https://github.com/SVish1/ros2-manipulation-pipeline/actions/workflows/ci.yml/badge.svg)](https://github.com/SVish1/ros2-manipulation-pipeline/actions/workflows/ci.yml)

<p align="center">
  <img src="docs/media/pick_and_place.gif" alt="Panda arm picking up a cube and placing it on a platform in RViz" width="640">
  <br>
  <sub>Recorded from an actual run of the single-node version (<code>pick_place_node</code>) in RViz (MoveIt 2 with ros2_control mock hardware), shown at 1.5× speed. The cube is a MoveIt collision object: <b>green</b> while it is in the world, <b>purple</b> while it is attached to the gripper. <a href="docs/media/pick_and_place.mp4">MP4 version</a></sub>
</p>

![Grasp, carry and place stages](docs/media/sequence.png)

---

## Highlights

- **End-to-end pick-and-place:** a 12-step state machine (open, approach, descend, grasp, attach, retreat, traverse, descend, release, detach, retreat, home).
- **Vision-based object localisation:** an `object_detector` node segments the object by colour, keeps only its top face using the depth image, and deprojects it with the camera intrinsics into a 3D grasp target (under 1 mm error on the synthetic camera, under 5 mm with 2 mm depth noise).
- **Perception through TF2:** object and place-target poses come from the TF tree at runtime, not from hard-coded values. The detector publishes the same `object` frame the simulated broadcaster used, so the motion code did not change.
- **Planning-scene-aware grasping:** the object is added to MoveIt's planning scene as a collision object, attached to the hand at grasp (with the fingers as allowed touch links), and detached at release. Every plan, including the moves while carrying the object, accounts for it.
- **Correct tool-centre point:** MoveIt goals are set for the flange (`panda_link8`). An explicit 10.34 cm TCP offset makes the *fingertips*, not the flange, land on the object.
- **Two planners, each where it fits:** OMPL handles large free-space moves. The **Pilz `LIN`** planner gives straight-line Cartesian descend and retreat moves next to the object. If a straight-line plan is rejected, the node automatically falls back to OMPL for the same target.
- **Monitored execution:** every motion, gripper and planning-scene call has a timeout on both goal acceptance and result. If the result times out, the goal is actively cancelled so the arm never runs unsupervised.
- **Automatic recovery:** when a motion fails, the arm returns to a safe home pose and retries. If retries run out, the sequence stops cleanly with a clear log message instead of continuing from an unknown state.
- **Tested without a robot:** 26 pytest unit tests with mocked action servers, planning-scene service and TF buffer, plus clean ament `flake8`, `pep257` and copyright checks.
- **Reusable skills as ROS 2 actions:** `MoveToPose` (C++, `rclcpp_action`), `Pick` and `Place` (Python) with feedback, cancellation that reaches MoveIt, and preconditions. See [Robot skills](#robot-skills-as-ros-2-actions).
- **Continuous integration:** GitHub Actions builds all three packages and runs the C++ and Python tests on ROS 2 Humble for every push and pull request.
- **Reproducible environment:** a Dockerfile installs ROS 2 Humble, MoveIt 2, the Panda MoveIt config and ros2_control.

## Architecture

```
┌──────────────────────┐   TF2 (world → table → platform / object)   ┌──────────────────────┐
│  scene_broadcaster   │ ──────────────────────────────────────────▶ │   pick_place_node    │
│  (stands in for      │                                             │   (state machine)    │
│   perception)        │                                             └──┬───────┬───────┬───┘
└──────────────────────┘                                                │       │       │
                       /apply_planning_scene (add / attach / detach)    │       │       │ GripperCommand action
                ┌───────────────────────────────────────────────────────┘       │       │
                │                MoveGroup action (/move_action)                │       │
                ▼                ┌──────────────────────────────────────────────┘       ▼
       ┌──────────────────────────────┐                                     ┌─────────────────┐
       │  MoveIt 2 move_group         │ ──────── ros2_control ────────────▶ │  Panda arm +    │
       │  OMPL (free space)           │                                     │  gripper        │
       │  Pilz LIN (straight lines)   │                                     └─────────────────┘
       └──────────────────────────────┘
```

### Nodes

| Node | Purpose |
|------|---------|
| [`scene_broadcaster`](src/manipulation_pipeline/manipulation_pipeline/scene_broadcaster.py) | Publishes static `table` and `platform` frames and a live `object` frame over TF2, simulating a perception system. |
| [`synthetic_camera`](src/manipulation_pipeline/manipulation_pipeline/synthetic_camera.py) | Simulated top-down RGB-D camera. Ray-casts colour and depth images of the cube (with optional depth noise) and publishes them with `CameraInfo` and the camera's TF frame, like a real camera driver. |
| [`object_detector`](src/manipulation_pipeline/manipulation_pipeline/object_detector.py) | Finds the object in the RGB-D images and broadcasts its pose as the `object` TF frame (and on `/detected_object`). |
| [`pick_place_node`](src/manipulation_pipeline/manipulation_pipeline/pick_place_node.py) | Looks up the object and platform poses, adds the object to the planning scene, then runs the monitored pick-and-place sequence through MoveIt 2 and the gripper controller. |

### Vision-based object localisation

<p align="center">
  <img src="docs/media/vision_detection.png" alt="Synthetic colour and depth images of the cube and the detected top face" width="720">
  <br>
  <sub>Generated by the code in <code>vision.py</code>: synthetic colour image, depth image with 1 mm noise, and the detection result.</sub>
</p>

The vision code lives in [`vision.py`](src/manipulation_pipeline/manipulation_pipeline/vision.py) and has no ROS dependency, so it is unit-tested directly:

1. **Segment** the object in HSV space (red needs two hue bands because it wraps around 0) and clean the mask with a morphological opening.
2. **Pick the largest blob** above a minimum area, so small specks of noise are ignored.
3. **Keep only the top face.** Seen from an angle, a box also shows a side face, which pulls the centroid sideways and makes the depth too large. Pixels more than 4 mm behind the nearest object surface are dropped.
4. **Deproject** the top-face centroid at its median depth with the pinhole model (`fx, fy, cx, cy` from `CameraInfo`). The median ignores missing (NaN or 0) depth pixels and noise.
5. **Move to the object's centre** by half its height and publish it as the `object` frame in the camera frame. TF2 turns it into the robot frame for `pick_place_node`.

```
synthetic_camera ──/camera/color/image_raw, /camera/depth/image_raw, camera_info──▶ object_detector ──TF2 "object"──▶ pick_place_node
```

Current limits: the camera is assumed to look straight down, the object is found by colour (one red object), and its yaw is not estimated.

### Pick-and-place sequence

| # | Step | Planner / interface |
|---|------|---------------------|
| 0 | add the object to the planning scene | `/apply_planning_scene` |
| 1 | `open-gripper` | GripperCommand |
| 2 | `approach-pick`: fingertips 10 cm above the object | OMPL |
| 3 | `descend-pick`: fingertips at the object's centre | Pilz LIN |
| 4 | `grasp`: close to the object's width | GripperCommand |
| 5 | `attach-object`: attach the object to `panda_hand` | `/apply_planning_scene` |
| 6 | `retreat-pick` | Pilz LIN |
| 7 | `approach-place`: move above the platform | OMPL |
| 8 | `descend-place`: object resting just above the platform | Pilz LIN |
| 9 | `release` | GripperCommand |
| 10 | `detach-object`: return the object to the world | `/apply_planning_scene` |
| 11 | `retreat-place` | Pilz LIN |
| 12 | `return-home` | OMPL |

Every motion goes through `_move_with_recovery()`: straight-line moves first fall back to OMPL, and then up to 2 attempts are made with a recovery move home in between.

<details>
<summary>Log from the recorded run</summary>

```
[INFO] [pick_place_node]: Action servers available.
[INFO] [pick_place_node]: [add-object] succeeded.
[INFO] [pick_place_node]: [open-gripper] succeeded.
[INFO] [pick_place_node]: [approach-pick] succeeded.
[INFO] [pick_place_node]: [descend-pick] succeeded.
[INFO] [pick_place_node]: [grasp] succeeded.
[INFO] [pick_place_node]: [attach-object] succeeded.
[INFO] [pick_place_node]: [retreat-pick] succeeded.
[INFO] [pick_place_node]: [approach-place] succeeded.
[INFO] [pick_place_node]: [descend-place] succeeded.
[INFO] [pick_place_node]: [release] succeeded.
[INFO] [pick_place_node]: [detach-object] succeeded.
[INFO] [pick_place_node]: [retreat-place] succeeded.
[INFO] [pick_place_node]: [return-home] succeeded.
[INFO] [pick_place_node]: Pick-and-place sequence completed successfully.
```
</details>

## Robot skills as ROS 2 actions

The first version of this project was one node with a hard-coded 12-step sequence. It worked, but nothing in it could be reused: a different task meant copying the node and editing the steps. So I split it into skills. Each skill is a ROS 2 action that any node (or `ros2 action send_goal`) can call:

| Skill | Action | Written in | What it does |
|-------|--------|------------|--------------|
| `MoveToPose` | `/skills/move_to_pose` | C++ (`rclcpp_action`) | Moves the flange to a pose through MoveIt's `move_group`. It owns the planner choice (Pilz `LIN` or OMPL), the timeout, the `LIN` → OMPL fallback and cancellation. |
| `Pick` | `/skills/pick` | Python | Looks up the object frame, adds the object to the planning scene, then opens, approaches, descends, grasps, attaches and retreats. |
| `Place` | `/skills/place` | Python | Approaches the target surface, descends, releases, detaches and retreats. |

```
                Pick / Place                     MoveToPose                      MoveGroup
task_runner ─────────────────▶ pick_place_skills ──────────▶ move_to_pose_server ──────────▶ MoveIt move_group
     │                            (Python)          ▲           (C++)
     └─────────── MoveToPose (return home) ─────────┘
                                     │ GripperCommand, /apply_planning_scene
                                     ▼
                          gripper controller, planning scene
```

The action definitions are in [`manipulation_interfaces`](src/manipulation_interfaces/action). All skills follow the same rules:

- **Feedback:** `Pick` and `Place` report the current step (for example `3/6 descend-pick`), `MoveToPose` reports its state and the elapsed time.
- **Cancellation all the way down:** cancelling `Pick` cancels the `MoveToPose` goal it is waiting on, and `MoveToPose` cancels the MoveIt goal, so the arm really stops. A cancel is only acted on once the inner goal has been accepted, so no motion can start after a skill has already returned.
- **Preconditions:** `Place` is rejected while nothing is held, `Pick` while the hand is full, and only one skill runs at a time because there is one arm. `MoveToPose` rejects goals while `move_group` isn't available.
- **Retries:** a failed move is retried once after a recovery move home. This logic now lives in one place instead of in every step.

With the skills, the whole task in [`task_runner.py`](src/manipulation_pipeline/manipulation_pipeline/task_runner.py) is three calls: pick the `object` frame, place it on the `platform` frame, move home. The step lists themselves are plain Python in [`skill_steps.py`](src/manipulation_pipeline/manipulation_pipeline/skill_steps.py) and use the same tuned heights and TCP offset as the single node.

## Engineering challenges

**1. Executor deadlock.** In an early version, action results sometimes never arrived and motions timed out even though MoveIt had finished them. The cause was *double-spinning*: `rclpy.spin_until_future_complete()` was called inside a timer callback that an outer `rclpy.spin()` was already driving, so the same node was being spun by two executors at once, which starved action responses. The fix was to remove the outer spin. A short `spin_once` loop lets the TF buffer fill up, and then the sequence runs synchronously, with each future spun to completion by its own call.

**2. Grasping with the flange instead of the fingertips.** When I recorded the first run in RViz, the gripper went *through* the object and below the table, even though every step reported success. MoveIt goals were set for `panda_link8`, the wrist flange, but the fingertips sit 10.34 cm below it, so "10 cm above the object" already put the fingers at the object. Planning didn't catch it because the object wasn't in the planning scene. The fix was an explicit TCP offset, plus making the object a real collision object.

**3. Collisions that the planning scene revealed.** Once MoveIt knew about the object, about 1 in 3 runs failed with `INVALID_MOTION_PLAN`. The contact reports showed two causes:
- A 2 cm goal tolerance was too loose next to a 4 cm cube.
- OMPL plans in joint space, so its "vertical" descents swept the fingers sideways into the cube.

I tightened the tolerance to 5 mm and switched the moves next to the object to Pilz `LIN` straight lines. Pilz then sometimes rejected its own paths for exceeding joint acceleration limits (it reported 1.88 against a limit of 1.875). I gave straight-line moves a separate, lower speed scaling and an automatic OMPL fallback. **Result: 10 out of 10 consecutive runs completed, with zero collisions** (one needed a single retry right after a cold start).

**4. Waiting inside an action server.** I fixed the deadlock in challenge 1 by never spinning inside a callback. But an action server's execute callback *is* a callback, so the skills can't use `spin_until_future_complete()` at all. The skill server runs on a `MultiThreadedExecutor` with a reentrant callback group, and the execute callback simply waits: [`waiting.py`](src/manipulation_pipeline/manipulation_pipeline/waiting.py) polls the future with a timeout and checks for cancel requests, while another executor thread delivers the responses. In C++, each `MoveToPose` goal runs in its own thread and waits on the `rclcpp_action` futures while the executor keeps spinning.

## Testing

[`test_pick_place_node.py`](src/manipulation_pipeline/test/test_pick_place_node.py) contains 26 unit tests:

| Area | What's verified |
|------|-----------------|
| Pose and constraint helpers | Pose construction, TCP offset, tight default goal tolerance, end-effector link in the constraints |
| Planner selection | Straight-line moves use Pilz `LIN` with lower scaling; free-space moves use the default pipeline |
| TF2 lookup | Successful lookup; safe `None` return on `TransformException` |
| Execution monitor (`_send_and_wait`) | Success, rejected goal, timeout on acceptance, timeout on result with **goal cancellation** |
| Planning scene | Collision object geometry and pose, attach/detach to the hand with touch links, service rejected or unavailable |
| Retry and recovery | Success on first try, one retry then success, giving up after `MAX_ATTEMPTS`, LIN → OMPL fallback without a home recovery |
| Sequencing | Full 12-step run, fingertip-height targets at pick and place, abort when TF or scene setup fails, abort in the middle of the sequence |

The action clients and service client are mocked, so the tests run without MoveIt or a simulator.

[`test_vision.py`](src/manipulation_pipeline/test/test_vision.py) and [`test_object_detector.py`](src/manipulation_pipeline/test/test_object_detector.py) add 19 tests for the vision part: camera model round trips, blob selection, top-face filtering, missing depth pixels, image-message conversion (`bgr8`, `rgb8`, `32FC1`, `16UC1`), and the estimated 3D position against ground truth for several object positions (within 3 mm), including with depth noise.

The skills have their own tests:

| File | What's verified |
|------|-----------------|
| [`test_move_to_pose_server.cpp`](src/manipulation_skills/test/test_move_to_pose_server.cpp) (gtest, 7) | Runs the C++ skill against a **fake `move_group` action server**: success, `LIN` → OMPL fallback, no fallback when it isn't allowed, cancel passed on to MoveIt, timeout cancels MoveIt, second goal rejected while the arm is busy, goal without a frame rejected |
| [`test_move_goal_builder.cpp`](src/manipulation_skills/test/test_move_goal_builder.cpp) (gtest, 5) | Planner and scaling choice, position and orientation constraints on the flange |
| [`test_skill_server.py`](src/manipulation_pipeline/test/test_skill_server.py) (15) | Preconditions, step order and feedback, flange targets and linear flags sent to `MoveToPose`, gripper width from the object size, retry with recovery home, cancel between steps and during a move, place height, held-object state |
| [`test_skill_steps.py`](src/manipulation_pipeline/test/test_skill_steps.py), [`test_waiting.py`](src/manipulation_pipeline/test/test_waiting.py) (12) | Step geometry and the future-waiting helper |

GitHub Actions ([`ci.yml`](.github/workflows/ci.yml)) builds everything in a `ros:humble-ros-base` container and runs all tests:

```
$ colcon test && colcon test-result --verbose
Summary: 89 tests, 0 errors, 0 failures, 1 skipped
```

## Getting started

### 1. Build the Docker image

```bash
docker build -t ros2-manipulation .
docker run -it --rm -v $(pwd):/workspace ros2-manipulation
```

### 2. Build the workspace (inside the container)

```bash
cd /workspace
colcon build
source install/setup.bash
```

### 3. Launch MoveIt 2 with the Panda demo

```bash
ros2 launch moveit_resources_panda_moveit_config demo.launch.py
```

### 4. Run the pipeline (in separate terminals)

```bash
ros2 run manipulation_pipeline scene_broadcaster
ros2 run manipulation_pipeline pick_place_node
```

The object appears in RViz's planning-scene display and is carried to the platform.

**With vision-based localisation** (the object pose comes from the camera instead of the broadcaster):

```bash
ros2 run manipulation_pipeline scene_broadcaster --ros-args -p publish_object:=false
ros2 run manipulation_pipeline synthetic_camera
ros2 run manipulation_pipeline object_detector
ros2 run manipulation_pipeline pick_place_node
```

Add an *Image* display for `/camera/color/image_raw` in RViz to see the camera view. `synthetic_camera` takes `object_xyz`, `camera_xyz` and `depth_noise_std` parameters, so the cube can be moved without touching the detector.

### 5. Or run it with the skills

```bash
ros2 launch manipulation_pipeline skills.launch.py        # add use_vision:=true for the camera
ros2 run manipulation_pipeline task_runner
```

A skill can also be called on its own:

```bash
ros2 action send_goal --feedback /skills/pick manipulation_interfaces/action/Pick "{object_frame: object}"
ros2 action send_goal --feedback /skills/place manipulation_interfaces/action/Place "{target_frame: platform}"
```

### 6. Run the tests

```bash
colcon test
colcon test-result --verbose
```

## Tech stack

**ROS 2 Humble** · **C++17 / rclcpp_action** · **OpenCV** · **NumPy** · **MoveIt 2** (OMPL, Pilz industrial motion planner, planning scene) · **TF2** · **ros2_control** · **rclpy action and service clients** · **Python 3** · **pytest / unittest.mock** · **GoogleTest** · **GitHub Actions** · **Docker** · **colcon / ament_python**

## Project structure

```
ros2-manipulation-pipeline/
├── Dockerfile
├── .github/workflows/ci.yml        # build and test on ROS 2 Humble
├── docs/media/                     # demo GIF/MP4 and stills
├── src/manipulation_interfaces/    # MoveToPose, Pick, Place action definitions
├── src/manipulation_skills/        # C++ MoveToPose skill server + gtests
│   ├── src/move_to_pose_server.cpp
│   ├── src/move_goal_builder.cpp
│   └── test/
└── src/manipulation_pipeline/
    ├── launch/skills.launch.py     # skill servers + scene (+ camera with use_vision:=true)
    ├── manipulation_pipeline/
    │   ├── skill_server.py         # Pick and Place action servers
    │   ├── skill_steps.py          # step lists and grasp geometry
    │   ├── task_runner.py          # pick, place, home as skill calls
    │   ├── waiting.py              # wait for futures inside execute callbacks
    │   ├── scene.py                # planning-scene messages
    │   ├── pick_place_node.py      # single-node version: state machine, recovery
    │   ├── scene_broadcaster.py    # TF2 scene (table, platform, optional simulated object)
    │   ├── vision.py               # segmentation, top-face filter, deprojection, RGB-D renderer
    │   ├── synthetic_camera.py     # simulated RGB-D camera node
    │   └── object_detector.py      # vision node, publishes the object frame
    ├── test/
    │   ├── test_skill_server.py    # skill tests with mocked action clients
    │   ├── test_pick_place_node.py # unit tests with mocked MoveIt interfaces
    │   ├── test_vision.py          # detection and 3D localisation accuracy
    │   ├── test_object_detector.py # image message conversion
    │   └── conftest.py             # rclpy context fixture
    ├── package.xml
    └── setup.py
```

## Possible extensions

- Run the detector on a real RGB-D camera (for example an Intel RealSense) with hand-eye calibration
- Learned detection (for example YOLO) for objects that can't be found by colour, and yaw estimation for oriented grasps
- Add the table and platform as collision objects too
- Run on physics-based simulation (Gazebo or Isaac Sim) so the grasp is simulated physically, not just in the planning scene
- Add a launch file that starts MoveIt, the scene and the pick-and-place node together

## License

[MIT](LICENSE) © 2026 Shamita Nalamutt
