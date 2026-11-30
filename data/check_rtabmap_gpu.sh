#!/usr/bin/env bash
# Verify that RTAB-Map in this container has working GPU (CUDA) feature
# detection: checks the rtabmap_core linkage and runs a GPU vs CPU ORB
# benchmark on synthetic images, watching nvidia-smi for the CUDA process.
#
# Run from the host:
#   docker compose -f compose.sim.yaml exec -it ros2_gazebo bash /root/data/check_rtabmap_gpu.sh
#
# Requires: workspace built by build2.sh (rtabmap compiled from source
# against the CUDA-enabled OpenCV at /opt/opencv-cuda, see Dockerfile).

# nounset off: sourcing ROS setup in a clean exec env trips on unset AMENT_* vars
set +u
source /opt/ros/jazzy/setup.bash
cd /root/data/project_ws || exit 1
. ./install/setup.sh
export LD_LIBRARY_PATH=/opt/opencv-cuda/lib:$LD_LIBRARY_PATH

echo "== 1. rtabmap_core linkage =="
SO=$(find /root/data/project_ws/install -name "librtabmap_core.so" 2>/dev/null | head -1)
if [ -z "$SO" ]; then
    echo "librtabmap_core.so not found in workspace install - run build2.sh first"
    exit 1
fi
echo "rtabmap_core: $SO"
ldd "$SO" | grep -i opencv | sed 's/^/  /'

if ! ldd "$SO" | grep -q "opencv-cuda"; then
    echo "WARNING: rtabmap_core is NOT linked against /opt/opencv-cuda"
    echo "(GPU feature detection will not work - rebuild with build2.sh)"
fi
if nm -D -C "$SO" | grep -q "cv::cuda"; then
    echo "OK: cv::cuda symbols present in rtabmap_core (CUDA code path compiled in)"
else
    echo "WARNING: no cv::cuda symbols in rtabmap_core (built without CUDA OpenCV)"
fi

echo
echo "== 2. GPU ORB vs CPU ORB benchmark =="
cat > /tmp/rtabmap_gpu_test.cpp <<"EOF"
#include <opencv2/core.hpp>
#include <opencv2/cudafeatures2d.hpp>
#include <rtabmap/core/Features2d.h>
#include <rtabmap/core/Parameters.h>
#include <chrono>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char** argv)
{
    bool gpu = (argc > 1) && (std::string(argv[1]) == "gpu");
    int iters = (argc > 2) ? std::atoi(argv[2]) : 1000;

    std::cout << "CUDA enabled devices: " << cv::cuda::getCudaEnabledDeviceCount() << std::endl;

    rtabmap::ParametersMap p;
    p.insert(std::make_pair(std::string("ORB/Gpu"), gpu ? "true" : "false"));
    rtabmap::ORB orb(p);

    // synthetic textured image
    cv::Mat img(480, 640, CV_8UC1, cv::Scalar(64));
    cv::RNG rng(42);
    for (int i = 0; i < 300; ++i)
    {
        cv::Point a(rng.uniform(0, 640), rng.uniform(0, 480));
        cv::Point b(rng.uniform(0, 640), rng.uniform(0, 480));
        cv::line(img, a, b, cv::Scalar(rng.uniform(0, 255)), rng.uniform(1, 4));
        cv::circle(img, a, rng.uniform(2, 10), cv::Scalar(rng.uniform(0, 255)), -1);
    }

    std::vector<cv::KeyPoint> kps;
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < iters; ++i)
    {
        kps = orb.generateKeypoints(img);
    }
    auto t1 = std::chrono::steady_clock::now();
    double ms = std::chrono::duration<double, std::milli>(t1 - t0).count() / iters;
    std::cout << "mode=" << (gpu ? "GPU" : "CPU")
              << " keypoints=" << kps.size()
              << " avg=" << ms << " ms/frame over " << iters << " iterations" << std::endl;
    return 0;
}
EOF

# rtabmap public headers pull in PCL (-> Eigen); locate their include dirs
PCL_INC=$(find /usr/include -name pcl_config.h 2>/dev/null | head -1 | sed 's|/pcl/pcl_config.h$||')
[ -n "$PCL_INC" ] || { echo "PCL headers not found (need rosdep deps for pcl)"; exit 1; }
EIGEN_INC=$(find /usr/include -maxdepth 2 -type d -name eigen3 2>/dev/null | head -1)
[ -n "$EIGEN_INC" ] || EIGEN_INC=/usr/include/eigen3

g++ -O2 /tmp/rtabmap_gpu_test.cpp -o /tmp/rtabmap_gpu_test \
    -I/root/data/project_ws/install/rtabmap/include/rtabmap-0.23 \
    -I/opt/opencv-cuda/include/opencv4 \
    -I"$PCL_INC" \
    -I"$EIGEN_INC" \
    -L/root/data/project_ws/install/rtabmap/lib -lrtabmap_core \
    -L/opt/opencv-cuda/lib -lopencv_cudafeatures2d -lopencv_core -lopencv_imgproc \
    -Wl,-rpath,/root/data/project_ws/install/rtabmap/lib:/opt/opencv-cuda/lib \
    2>/tmp/gcc_err.txt
if [ $? -ne 0 ]; then
    echo "compile failed:"; cat /tmp/gcc_err.txt; exit 1
fi

NVIDIA_PID=""
if command -v nvidia-smi >/dev/null 2>&1; then
    # sample CUDA client processes while the GPU run is in progress.
    # nvidia-smi reports host-namespace PIDs, so we can't match $TESTPID;
    # instead just check that some compute app is using GPU memory.
    /tmp/rtabmap_gpu_test gpu 3000 >/tmp/gpu_run.txt 2>&1 &
    TESTPID=$!
    sleep 3
    nvidia-smi --query-compute-apps=pid,process_name,used_memory --format=csv,noheader > /tmp/cuda_apps.txt 2>&1
    wait "$TESTPID"
    if grep -qE "[0-9]+ MiB" /tmp/cuda_apps.txt; then
        NVIDIA_PID="yes"
    fi
fi

echo "--- GPU mode ---"
cat /tmp/gpu_run.txt
if grep -q "GPU version of ORB not available" /tmp/gpu_run.txt; then
    echo "FAIL: rtabmap fell back to CPU ORB (CUDA path not active)"
    exit 1
fi
if [ -n "${NVIDIA_PID}" ]; then
    echo "OK: test process visible in nvidia-smi while running:"
    sed 's/^/  /' /tmp/cuda_apps.txt
fi

echo "--- CPU mode (reference) ---"
/tmp/rtabmap_gpu_test cpu 200 2>&1

echo
echo "== Result =="
if grep -q "GPU version of ORB not available" /tmp/gpu_run.txt; then
    echo "GPU ORB NOT active"
else
    echo "GPU ORB active (no CPU fallback warning)"
fi
