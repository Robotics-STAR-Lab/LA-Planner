#!/bin/bash
# Starts the flights of docker/run_trials.py in the built workspace; see the Dockerfile header.
set -eo pipefail
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
exec python3 /catkin_ws/docker/run_trials.py
