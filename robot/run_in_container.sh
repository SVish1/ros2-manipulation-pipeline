#!/usr/bin/env bash
# Build the workspace and run the Robot Framework suite. Runs INSIDE the Docker
# image (see run_tests_docker.sh). Build output goes to /tmp so the mounted
# repository is not touched; reports go to ./results.
set -eo pipefail
cd /workspace
source /opt/ros/humble/setup.bash
export COLCON_LOG_PATH=/tmp/colcon_log

colcon build --base-paths src --build-base /tmp/build --install-base /tmp/install \
    --event-handlers console_cohesion- 2>&1 | tail -n 3
source /tmp/install/setup.bash

export ROS_LOG_DIR=/workspace/results/ros_logs/ros
export PYTHONUNBUFFERED=1
mkdir -p results

robot --outputdir results --loglevel DEBUG:INFO "$@" robot/
