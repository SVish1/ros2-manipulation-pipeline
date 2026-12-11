# ROS 2 Fault-Tolerant Pick-and-Place Pipeline

A ROS 2 (Humble) manipulation pipeline that drives a **Franka Emika Panda** arm through a full pick-and-place task using **MoveIt 2**. It can locate the object from **RGB-D camera images** (colour segmentation with OpenCV and depth deprojection), passes the pose on through **TF2**, tracks it in the MoveIt planning scene while carrying it, uses straight-line moves near the object, monitors every motion with timeouts, and recovers automatically when a step fails.

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)
![MoveIt 2](https://img.shields.io/badge/MoveIt-2-blue)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![Docker](https://img.shields.io/badge/Docker-ready-2496ED?logo=docker&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-vision-5C3EE8?logo=opencv&logoColor=white)
[![tests](https://github.com/SVish1/ros2-manipulation-pipeline/actions/workflows/tests.yml/badge.svg)](https://github.com/SVish1/ros2-manipulation-pipeline/actions/workflows/tests.yml)
![Unit tests](https://img.shields.io/badge/unit_tests-45_%2B_lint-brightgreen?logo=pytest&logoColor=white)
![Robot Framework](https://img.shields.io/badge/Robot_Framework-7_system_tests-000000?logo=robotframework&logoColor=white)

<p align="center">
  <img src="docs/media/pick_and_place.gif" alt="Panda arm picking up a cube and placing it on a platform in RViz" width="640">
  <br>
  <sub>Recorded from an actual run of this pipeline in RViz (MoveIt 2 with ros2_control mock hardware), shown at 1.5× speed. The cube is a MoveIt collision object: <b>green</b> while it is in the world, <b>purple</b> while it is attached to the gripper. <a href="docs/media/pick_and_place.mp4">MP4 version</a></sub>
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
- **Tested without a robot:** 45 pytest unit tests with mocked action servers, planning-scene service and TF buffer, plus clean ament `flake8`, `pep257` and copyright checks.
- **System-tested in simulation:** a Robot Framework suite with my own Python keyword library starts the real MoveIt stack, injects faults (stalled and rejected goals, an unreachable target) and checks timeouts, recovery, perception accuracy and where the object ends up. Runs in Docker on every push via GitHub Actions.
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

## Engineering challenges

**1. Executor deadlock.** In an early version, action results sometimes never arrived and motions timed out even though MoveIt had finished them. The cause was *double-spinning*: `rclpy.spin_until_future_complete()` was called inside a timer callback that an outer `rclpy.spin()` was already driving, so the same node was being spun by two executors at once, which starved action responses. The fix was to remove the outer spin. A short `spin_once` loop lets the TF buffer fill up, and then the sequence runs synchronously, with each future spun to completion by its own call.

**2. Grasping with the flange instead of the fingertips.** When I recorded the first run in RViz, the gripper went *through* the object and below the table, even though every step reported success. MoveIt goals were set for `panda_link8`, the wrist flange, but the fingertips sit 10.34 cm below it, so "10 cm above the object" already put the fingers at the object. Planning didn't catch it because the object wasn't in the planning scene. The fix was an explicit TCP offset, plus making the object a real collision object.

**3. Collisions that the planning scene revealed.** Once MoveIt knew about the object, about 1 in 3 runs failed with `INVALID_MOTION_PLAN`. The contact reports showed two causes:
- A 2 cm goal tolerance was too loose next to a 4 cm cube.
- OMPL plans in joint space, so its "vertical" descents swept the fingers sideways into the cube.

I tightened the tolerance to 5 mm and switched the moves next to the object to Pilz `LIN` straight lines. Pilz then sometimes rejected its own paths for exceeding joint acceleration limits (it reported 1.88 against a limit of 1.875). I gave straight-line moves a separate, lower speed scaling and an automatic OMPL fallback. **Result: 10 out of 10 consecutive runs completed, with zero collisions** (one needed a single retry right after a cold start).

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

```
$ colcon test --packages-select manipulation_pipeline && colcon test-result --verbose
Summary: 48 tests, 0 errors, 0 failures, 1 skipped
```

### System tests with Robot Framework

The unit tests mock MoveIt. The [Robot Framework suite](robot/pick_and_place.robot) does not: it launches the real MoveIt 2 + ros2_control simulation headless and runs the pipeline's nodes as real ROS processes. The keywords come from [`ManipulationLibrary.py`](robot/ManipulationLibrary.py), a Python library I wrote on top of `rclpy` (start a node, send a MoveIt or gripper goal, start a faulty action server, look up a TF frame, read MoveIt's planning scene).

| Test | What it checks | Measured in the last run |
|------|----------------|--------------------------|
| Simulation accepts goals | Arm reaches a target, gripper opens | MoveIt `SUCCESS` |
| Monitor cancels a goal that never finishes | A fake server accepts the goal and never answers; the node must time out and cancel it | Gave up after 2.00 s, cancel received |
| Monitor fails fast on a rejected goal | No waiting for a timeout when a goal is rejected | Failed immediately |
| Failed motion recovers to home | Unreachable target (1.5 m): exactly one move home, one retry, then failure | Arm 3 mm from home |
| Missing object frame aborts | No perception running → exit code 1 before any motion | Exit 1, no motion sent |
| Perception localises the object | Camera + detector `object` frame vs ground truth | 0.1 mm error |
| Full pick and place | Exit code 0, **and** MoveIt's planning scene shows the object on the platform | 0.0 mm from target |

The timeout and recovery tests call the node's own `_send_and_wait()` and `_move_with_recovery()` in-process, against real action servers over DDS. CI ([`tests.yml`](.github/workflows/tests.yml)) builds the Docker image, runs the unit tests and this suite on every push, and keeps `log.html`, `report.html` and every node's log as the `robot-results` artifact.

**What I learned**

- **Check the world, not the log.** My first demo logged "succeeded" for every step while the gripper went through the table. The end-to-end test therefore reads the object's final pose from MoveIt's planning scene instead of trusting the log line.
- **Make sure a test can fail.** I deleted the line that cancels a timed-out goal and reran the suite: the timeout test failed with "The stalled goal was never cancelled". Without that check, a green run proves very little.
- **Real middleware shows what mocks hide.** Against a real action server, the node's cancel arrives, but the server warns that its reply is never received: the node sends the cancel and moves on without confirming it. That's acceptable here, but it is the first thing I would change before running on hardware.
- **CI needs a headless setup.** The stock MoveIt demo always starts RViz, so I added a [`sim.launch.py`](src/manipulation_pipeline/launch/sim.launch.py) with an `rviz:=false` option. The container runs as the host user and builds into `/tmp`, so test runs don't leave root-owned files in the repository.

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

### 3. Launch MoveIt 2 with the Panda

```bash
ros2 launch manipulation_pipeline sim.launch.py            # add rviz:=false to run headless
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

### 5. Run the tests

```bash
# unit tests and lint (inside the container)
colcon test --packages-select manipulation_pipeline
colcon test-result --verbose

# Robot Framework system tests (from the host; starts its own container)
IMAGE=ros2-manipulation robot/run_tests_docker.sh
# reports: results/report.html and results/log.html; filter with e.g. --include timeout
```

## Tech stack

**ROS 2 Humble** · **OpenCV** · **NumPy** · **MoveIt 2** (OMPL, Pilz industrial motion planner, planning scene) · **TF2** · **ros2_control** · **rclpy action and service clients** · **Python 3** · **pytest / unittest.mock** · **Robot Framework** · **Docker** · **GitHub Actions** · **colcon / ament_python**

## Project structure

```
ros2-manipulation-pipeline/
├── Dockerfile
├── .github/workflows/tests.yml     # CI: unit tests + Robot Framework suite on every push
├── docs/media/                     # demo GIF/MP4 and stills
├── robot/
│   ├── ManipulationLibrary.py      # Robot Framework keyword library (rclpy)
│   ├── pick_and_place.robot        # system tests against the MoveIt simulation
│   ├── run_tests_docker.sh         # run the suite in the Docker image (host / CI)
│   └── run_in_container.sh         # build + run inside the container
└── src/manipulation_pipeline/
    ├── manipulation_pipeline/
    │   ├── pick_place_node.py      # state machine, MoveIt goals, planning scene, recovery
    │   ├── scene_broadcaster.py    # TF2 scene (table, platform, optional simulated object)
    │   ├── vision.py               # segmentation, top-face filter, deprojection, RGB-D renderer
    │   ├── synthetic_camera.py     # simulated RGB-D camera node
    │   └── object_detector.py      # vision node, publishes the object frame
    ├── launch/sim.launch.py        # MoveIt 2 + ros2_control simulation, optional RViz
    ├── test/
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
- Extend `sim.launch.py` to also start the scene, perception and pick-and-place nodes

## License

[MIT](LICENSE) © 2026 Shamita Nalamutt
