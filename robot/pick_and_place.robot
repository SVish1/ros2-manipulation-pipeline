*** Settings ***
Documentation       System tests for the ROS 2 pick-and-place pipeline.
...
...                 Runs against the real MoveIt 2 + ros2_control simulation (mock
...                 hardware, headless). Keywords come from ManipulationLibrary.py,
...                 a Python library built on rclpy. Tests run in order and share
...                 one simulation; the last test moves the object onto the platform.
Library             ManipulationLibrary.py    log_dir=${OUTPUT DIR}/ros_logs
Suite Setup         Start Simulation
Suite Teardown      Stop All Processes
Test Tags           simulation


*** Variables ***
# Ground truth used by scene_broadcaster and synthetic_camera (panda_link0 frame).
${OBJECT_X}         0.60
${OBJECT_Y}         0.05
${OBJECT_Z}         0.02
${UNREACHABLE_X}    1.50    # the Panda reaches about 0.85 m


*** Test Cases ***
Simulation Accepts Motion And Gripper Goals
    [Documentation]    Smoke test: the arm moves to a reachable target and the gripper opens.
    [Tags]    smoke
    Move Should Succeed    0.45    0.20    0.30
    ${ok}=    Send Gripper Goal    0.04
    Should Be True    ${ok}    Gripper goal failed

Monitor Cancels A Goal That Never Finishes
    [Documentation]    A server accepts the goal but never answers. The node's monitor must
    ...    give up after its timeout and actively cancel the goal, not wait forever.
    [Tags]    timeout    fault-injection
    Start Faulty Gripper Server    /robot_test/stalling_gripper    mode=stall
    ${ok}=    Send Goal Through Node Monitor    /robot_test/stalling_gripper    timeout_sec=2
    Should Not Be True    ${ok}    Monitor reported success for a goal that never finished
    Last Goal Should Have Taken Between    2    4
    Faulty Server Should Have Received Cancel
    [Teardown]    Stop Faulty Gripper Server

Monitor Fails Fast When A Goal Is Rejected
    [Documentation]    A rejected goal must fail at once instead of waiting for a timeout.
    [Tags]    timeout    fault-injection
    Start Faulty Gripper Server    /robot_test/rejecting_gripper    mode=reject
    ${ok}=    Send Goal Through Node Monitor    /robot_test/rejecting_gripper    timeout_sec=5
    Should Not Be True    ${ok}    Monitor reported success for a rejected goal
    Last Goal Should Have Taken Between    0    1
    [Teardown]    Stop Faulty Gripper Server

Failed Motion Recovers To Home And Retries
    [Documentation]    An unreachable target makes MoveIt fail. The node must move the arm
    ...    back to its home pose, retry once, then report failure instead of continuing.
    [Tags]    recovery    fault-injection
    Move Should Succeed    0.45    -0.20    0.30
    ${ok}=    Move With Recovery To    ${UNREACHABLE_X}    0.0    0.3
    Should Not Be True    ${ok}    Unreachable target reported as reached
    Recovery Count Should Be    1
    Arm Should Be At Home

Missing Object Frame Aborts Before Any Motion
    [Documentation]    With no perception running there is no `object` frame. The full
    ...    pipeline must exit with an error before sending a single motion.
    [Tags]    recovery
    ${rc}=    Run Node To Completion    pick_place_node    timeout=60
    Should Be Equal As Integers    ${rc}    1
    Last Run Output Should Contain    required TF frame(s) unavailable
    Last Run Output Should Not Contain    approach-pick

Perception Localises The Object Within 1 cm
    [Documentation]    The simulated RGB-D camera and the object detector replace the
    ...    hard-coded object pose; the detected `object` frame must match ground truth.
    [Tags]    perception
    Start Node    scene_broadcaster    publish_object:=false
    Start Node    synthetic_camera
    Start Node    object_detector
    Wait For TF Frame    object    timeout=30
    Frame Should Be Near    object    ${OBJECT_X}    ${OBJECT_Y}    ${OBJECT_Z}    tolerance=0.01
    Process Should Be Running    object_detector

Full Pick And Place Puts The Object On The Platform
    [Documentation]    End to end with perception: the node must finish successfully and
    ...    MoveIt's planning scene must show the object resting on the platform.
    [Tags]    end-to-end
    ${rc}=    Run Node To Completion    pick_place_node    timeout=180
    Should Be Equal As Integers    ${rc}    0
    Last Run Output Should Contain    Pick-and-place sequence completed successfully
    Object Should Rest On Platform
