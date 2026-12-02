#!/bin/bash

cd /root/data/project_ws

# RTAB-Map sources: built from source so they link the CUDA-enabled OpenCV
# at /opt/opencv-cuda (built in the Dockerfile). Cloned once if missing.
if [ ! -d src/rtabmap ]; then
    git clone --depth 1 --branch 0.23.14-jazzy https://github.com/introlab/rtabmap.git src/rtabmap
fi
if [ ! -d src/rtabmap_ros ]; then
    git clone --depth 1 --branch 0.23.13-jazzy https://github.com/introlab/rtabmap_ros.git src/rtabmap_ros
fi

apt update
source /opt/ros/jazzy/setup.bash
rosdep init
rosdep update
rosdep install --from-paths src --ignore-src -r -i -y --rosdistro jazzy

# simple_pid has no rosdep key; install it via pip (used by the FPV control nodes).
# --break-system-packages: the image's Python is PEP-668 externally-managed.
python3 -m pip install --break-system-packages --quiet simple_pid

source /opt/ros/jazzy/setup.bash

# -DOpenCV_DIR: make from-source rtabmap link the CUDA-enabled OpenCV
# (built in the Dockerfile, same 4.6.0 as the distro so sonames match).
colcon build --cmake-args -DBUILD_TESTING=ON -DOpenCV_DIR=/opt/opencv-cuda/lib/cmake/opencv4

. ./install/setup.sh

# The from-source rtabmap binaries link the CUDA-enabled OpenCV at
# /opt/opencv-cuda; its lib dir is not on the default loader path, so the
# rtabmap/stereo_odometry nodes die with "libopencv_cudafeatures2d.so.406:
# cannot open shared object file" unless it is exported before launch.
export LD_LIBRARY_PATH=/opt/opencv-cuda/lib:$LD_LIBRARY_PATH

ros2 launch ros_gz_example_bringup fpv.launch.py