#!/bin/bash
set -e

# Setup ROS environment
source /opt/ros/humble/setup.bash
source /home/VRX_Workspace/install/setup.bash

# Launch VNC server
x11vnc -forever -usepw -create & /bin/bash
