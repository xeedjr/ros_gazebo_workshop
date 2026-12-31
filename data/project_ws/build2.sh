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

# Local fix: rtabmap aborts (UASSERT "loopIter!=sLoop->getLinks().end()") when a
# loop closure is rejected during graph optimization and its link is removed from
# the loop. Guard the lookup so a rejected loop closure skips the statistics
# instead of crashing the whole node. Idempotent: only applied when the source is
# still pristine (marker comment absent), e.g. after a fresh re-clone of rtabmap.
RTABMAP_CPP=src/rtabmap/corelib/src/Rtabmap.cpp
RTABMAP_PATCH=patches/rtabmap-loop-closure-crash.patch
if [ -f "$RTABMAP_CPP" ] && [ -f "$RTABMAP_PATCH" ]; then
    if grep -q "loop-closure-rejection-crash-fix" "$RTABMAP_CPP"; then
        echo "[build2] rtabmap loop-closure crash fix: already applied"
    else
        echo "[build2] applying rtabmap loop-closure crash fix..."
        ( cd src/rtabmap && patch -p1 -f --no-backup-if-mismatch < "../../$RTABMAP_PATCH" ) \
            || echo "[build2] WARNING: could not apply $RTABMAP_PATCH; rtabmap may abort on rejected loop closures"
    fi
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

# ArduPilot SITL FPV bringup. Defaults = Phase 1 (SITL flight control +
# RTAB-Map SLAM). Pass launch args to opt into more, e.g.:
#   rtabmap_gps:=true   Phase 2: inject RTAB-Map map position as SITL GPS
#   mavlink_node:=false free TCP 5760 for a manual MAVProxy GCS
#   virtual_joy:=false  fly from the real HW stick instead of the GUI joy
# Launch args can also be given via the SIM_LAUNCH_ARGS environment variable
# (word-split); compose.sim.yaml defaults it to rtabmap_gps:=true so the
# normal entrypoint runs Phase 2 (SLAM position as SITL GPS). Disable with:
#   SIM_LAUNCH_ARGS="" ./start_sim.sh
echo "[build2-debug] argc=$# argv=[$*] SIM=[${SIM_LAUNCH_ARGS:-}]"
ros2 launch ros_gz_example_bringup ardupilot.launch.py ${SIM_LAUNCH_ARGS:-} "$@"
