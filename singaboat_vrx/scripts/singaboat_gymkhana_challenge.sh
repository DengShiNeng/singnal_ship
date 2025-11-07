#!/bin/bash
set -e

# Setup ROS environment
source /opt/ros/humble/setup.bash
source /home/VRX_Workspace/install/setup.bash

# Launch SINGABOAT-VRX solution(s) for VRX Competition
ros2 launch singaboat_vrx singaboat_gymkhana_challenge.launch
