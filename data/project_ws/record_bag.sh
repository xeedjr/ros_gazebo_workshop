#!/bin/bash
# Record every topic (and service) on the ROS 2 graph to a rosbag2.
# Run this inside the ros2_gazebo container while the system is up, e.g. from the host:
#   docker compose -f compose.sim.yaml exec ros2_gazebo bash /root/data/project_ws/record_bag.sh
# Press Ctrl+C (SIGINT) to stop cleanly; the bag is finalized automatically.
# Note: no `set -u` — ROS setup.bash references unset vars (e.g. AMENT_TRACE_SETUP_FILES).
set -eo pipefail

cd /root/data/project_ws

source /opt/ros/jazzy/setup.bash
. ./install/setup.sh
export LD_LIBRARY_PATH=/opt/opencv-cuda/lib:$LD_LIBRARY_PATH

BAG_DIR=/root/data/project_ws/bags
mkdir -p "$BAG_DIR"

BAG_NAME="bag_$(date +%Y%m%d_%H%M%S)"
echo "Recording everything to $BAG_DIR/$BAG_NAME (Ctrl+C to stop)"

ros2 bag record -a -o "$BAG_DIR/$BAG_NAME"
echo "Bag saved to $BAG_DIR/$BAG_NAME"
