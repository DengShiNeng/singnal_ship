#!/bin/bash
set -e

# Setup ROS environment
source /opt/ros/humble/setup.bash
source /home/VRX_Workspace/install/setup.bash

# Launch SINGABOAT-VRX solution(s) for VRX Competition
roslaunch singaboat_vrx singaboat_semantic_navigation.launch
