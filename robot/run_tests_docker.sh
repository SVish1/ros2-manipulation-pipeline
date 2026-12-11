#!/usr/bin/env bash
# Run the Robot Framework system tests in the project's Docker image.
#
#   robot/run_tests_docker.sh                     # all tests
#   robot/run_tests_docker.sh --include timeout   # extra arguments go to `robot`
#
# IMAGE defaults to ros2-manipulation:latest (docker build -t ros2-manipulation .).
# Reports: results/report.html, results/log.html, node logs in results/ros_logs/.
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE="${IMAGE:-ros2-manipulation:latest}"
mkdir -p results

docker run --rm \
    --user "$(id -u):$(id -g)" \
    -e HOME=/tmp \
    -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}" \
    -v "$PWD":/workspace \
    "$IMAGE" \
    bash robot/run_in_container.sh "$@"
