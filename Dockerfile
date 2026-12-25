# FROM ubuntu:24.04

#FROM nvidia/opengl:1.0-glvnd-devel-ubuntu24.04
#FROM my/nvidia/opengl:1.2-devel-ubuntu24.04
FROM kinetica/nvidia-opengl:ubuntu24.04

LABEL versio=test

ENV LANG en_US.UTF-8

ENV __NV_PRIME_RENDER_OFFLOAD=1
ENV __GLX_VENDOR_LIBRARY_NAME=nvidia
ENV NVIDIA_DRIVER_CAPABILITIES ${NVIDIA_DRIVER_CAPABILITIES},display
ENV DEBIAN_FRONTEND noninteractive
ENV GZ_VERSION harmonic
ENV ROS_DISTRO jazzy

RUN apt-get update
RUN DEBIAN_FRONTEND=noninteractive TZ=Etc/UTC 
RUN apt-get -y install tzdata

# Update package lists and install pre-requisites
RUN apt update && DEBIAN_FRONTEND=noninteractive && apt install -y \
    locales \
    lsb-release \
    wget \
    gnupg \
    curl \
    tzdata

RUN sed -i -e 's/# en_US.UTF-8 UTF-8/en_US.UTF-8 UTF-8/' /etc/locale.gen && \
    dpkg-reconfigure --frontend=noninteractive locales && \
    update-locale LANG=en_US.UTF-8

# Install ROS and Gazebo keys and repositories
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
RUN echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null

RUN wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
RUN echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

# Install ROS, Gazebo, and development tools
RUN apt update && apt install -y \
    gz-harmonic \
    ros-dev-tools \
    ros-jazzy-desktop \
    ros-jazzy-ros-gz \
    python3-vcstool \
    git \
    python3-pip \
    mc \
    terminator

RUN apt install -y glmark2 mc
RUN apt install -y ros-jazzy-slam-toolbox ros-jazzy-rplidar-ros ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-v4l2-camera ros-jazzy-hardware-interface ros-jazzy-gz-ros2-control ros-jazzy-joint-state-broadcaster ros-jazzy-velocity-controllers ros-jazzy-diff-drive-controller ros-jazzy-foxglove-bridge ros-jazzy-stereo-image-proc

# --- RTAB-Map GPU acceleration ---------------------------------------------
# CUDA toolkit (nvcc). The nvidia container runtime only provides the driver
# (libcuda), so the toolkit is needed to build CUDA code.
RUN apt update && apt install -y --no-install-recommends \
    nvidia-cuda-toolkit \
    g++-12 \
    build-essential cmake wget ca-certificates patch \
    libgtk-3-dev \
    libavcodec-dev libavformat-dev libswscale-dev \
    libjpeg-dev libpng-dev libtiff-dev libopenexr-dev libwebp-dev \
    pkg-config

# OpenCV built WITH CUDA (cudafeatures2d, cudaoptflow, cudaimgproc).
# The CUDA modules need the 'cudev' module, which lives in opencv_contrib,
# so the matching contrib release is downloaded alongside the main sources.
# Same version as the ROS distro OpenCV (4.6.0) so the libopencv_*.so.406
# sonames match and both can safely coexist in one process (cv_bridge links
# the distro one, rtabmap_core links this one).
# CUDA_ARCH_BIN=89 -> RTX 4060 Laptop GPU (Ada, sm_89).
# CUDA_HOST_COMPILER (OpenCV's FindCUDA var, NOT CMAKE_CUDA_HOST_COMPILER):
# OpenCV 4.6 compiles .cu files directly with nvcc, whose default host
# compiler c++ (gcc-13) is rejected by CUDA 12.0; g++-12 (installed with
# nvidia-cuda-toolkit) is the last supported host compiler.
#
# CUDA 12 compatibility: the legacy texture API (texture<T>, textureReference,
# cudaBindTexture2D, cudaUnbindTexture, untyped tex2D) was removed in CUDA
# 12.0, and OpenCV 4.6.0 still uses it in its CUDA modules (fixed upstream
# only in 4.8.0). The patches/ directory converts the affected files to the
# texture-object API (cudaCreateTextureObject / typed tex2D<T>), which is
# what the code already does on its Compute-30+ "cc30" code paths, so the
# removed branches are dead code for an sm_89-only build.
# WITH_FFMPEG=OFF: OpenCV 4.6's videoio does not compile against noble's
# FFmpeg 6.1 (CODEC_ID_* macros removed); the distro OpenCV is likewise
# built without it. videoio still gets the V4L2 backend.
ENV OPENCV_VERSION 4.6.0
COPY patches/ /tmp/patches/
RUN wget -q https://github.com/opencv/opencv/archive/refs/tags/${OPENCV_VERSION}.tar.gz -O /tmp/opencv.tar.gz && \
    tar xzf /tmp/opencv.tar.gz -C /tmp && rm /tmp/opencv.tar.gz && \
    wget -q https://github.com/opencv/opencv_contrib/archive/refs/tags/${OPENCV_VERSION}.tar.gz -O /tmp/opencv_contrib.tar.gz && \
    tar xzf /tmp/opencv_contrib.tar.gz -C /tmp && rm /tmp/opencv_contrib.tar.gz && \
    patch -d /tmp/opencv-${OPENCV_VERSION} -p1 < /tmp/patches/opencv-4.6.0-cuda12.patch && \
    patch -d /tmp/opencv_contrib-${OPENCV_VERSION} -p1 < /tmp/patches/opencv-contrib-4.6.0-cuda12.patch && \
    cmake -S /tmp/opencv-${OPENCV_VERSION} -B /tmp/opencv-build \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/opt/opencv-cuda \
        -DCUDA_HOST_COMPILER=/usr/bin/g++-12 \
        -DOPENCV_EXTRA_MODULES_PATH=/tmp/opencv_contrib-${OPENCV_VERSION}/modules \
        -DBUILD_LIST=core,flann,imgproc,features2d,cudev,cudacore,cudaarithm,cudaimgproc,cudafeatures2d,cudaoptflow,calib3d,stitching,photo,video,videoio,highgui,objdetect,aruco \
        -DWITH_CUDA=ON \
        -DWITH_CUDNN=OFF \
        -DWITH_FFMPEG=OFF \
        -DWITH_OPENCL=OFF \
        -DWITH_IPP=OFF \
        -DWITH_TBB=OFF \
        -DWITH_CUDA_FAST_MATH=ON \
        -DCUDA_ARCH_BIN=89 \
        -DBUILD_opencv_python3=OFF \
        -DBUILD_TESTS=OFF \
        -DBUILD_PERF_TESTS=OFF \
        -DBUILD_EXAMPLES=OFF \
        -DBUILD_JAVA=OFF \
        -DBUILD_opencv_apps=OFF && \
    cmake --build /tmp/opencv-build -j"$(nproc)" && \
    cmake --install /tmp/opencv-build && \
    rm -rf /tmp/opencv-${OPENCV_VERSION} /tmp/opencv_contrib-${OPENCV_VERSION} /tmp/opencv-build

# Binary RTAB-Map stack: guarantees PCL/VTK/Qt and other system deps needed
# by the from-source rtabmap build in the workspace (which overlays these).
RUN apt update && apt install -y --no-install-recommends \
    ros-jazzy-rtabmap \
    ros-jazzy-rtabmap-ros \
    ros-jazzy-rtabmap-odom \
    ros-jazzy-rtabmap-slam \
    ros-jazzy-rtabmap-viz \
    ros-jazzy-rtabmap-msgs \
    ros-jazzy-rtabmap-conversions && \
    apt clean && rm -rf /var/lib/apt/lists/*

# RViz plugins for displaying the RTAB-Map octomap (/octomap_binary) in RViz.
# Placed after the OpenCV-CUDA layer so adding it does not invalidate that
# expensive build cache.
#
# The deb's liboctomap_rviz_plugins.so is missing its DT_NEEDED entry for
# liboctomap (build-farm packaging quirk), so dlopen fails at RViz startup
# with "undefined symbol: ...OcTreeStamped" even though the system
# liboctomap 1.9 provides all required symbols. Add the NEEDED entry.
RUN apt update && apt install -y --no-install-recommends \
        ros-jazzy-octomap-rviz-plugins \
        patchelf && \
    patchelf --add-needed /usr/lib/x86_64-linux-gnu/liboctomap.so.1.9 \
        /opt/ros/jazzy/lib/liboctomap_rviz_plugins.so

# Install ROS dependencies (ideally after ROS installation)
RUN pip3 install --break-system-packages -U rosdep colcon-common-extensions

RUN pip3 install --break-system-packages -U RPI.GPIO adafruit-circuitpython-bno08x adafruit-circuitpython-busdevice

# --- ArduPilot SITL + ArduPilot Gazebo plugin deps --------------------------
# Gstreamer dev + runtime: ardupilot_gazebo's GstCameraPlugin needs the
# gstreamer dev headers at build time (pkg_check_modules GST REQUIRED). The
# runtime plugins are installed too so the plugin is usable if ever enabled.
# rosdep resolves all of these via #apt, but baking them into the image keeps
# the ardupilot_gazebo build self-contained and makes rosdep a no-op at start.
RUN apt update && apt install -y --no-install-recommends \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-bad \
    gstreamer1.0-plugins-ugly \
    gstreamer1.0-libav \
    gstreamer1.0-gl && \
    apt clean && rm -rf /var/lib/apt/lists/*

# Python deps for the ArduPilot SITL stack. Installed BEFORE the ArduPilot
# build because pexpect is required there:
#  - pexpect: imported at top level by Tools/AP_Periph/wscript (waf loads every
#    wscript during build setup and sys.exit(1)s if it is missing), and by
#    Tools/autotest/sim_vehicle.py (via pysim.util) at launch time.
#  - ptyprocess: pexpect's required runtime dependency (pexpect.spawn imports
#    it). Listed explicitly because --no-deps would skip it, making
#    `import pexpect` raise ModuleNotFoundError and abort the waf build.
#  - pymavlink (+ minimal deps): for the fpv_ardupilot mavlink_cmd_node.
#    --no-deps so mavproxy is NOT pulled in (it fails to import without its
#    full dep tree); MAVProxy is intentionally absent from the image. For a
#    manual GCS: stop mavlink_cmd_node (mavlink_node:=false), then
#    pip3 install --break-system-packages mavproxy and run mavproxy.py.
RUN pip3 install --break-system-packages --no-deps \
        pexpect ptyprocess pymavlink pyserial defusedxml pynmeagps packaging

# ArduPilot Copter-4.7.3 (SITL board), cloned with submodules (shallow) and
# built with waf. The flight-controller binary lands at
# /root/ardupilot/build/sitl/bin/arducopter and is launched by
# ardupilot.launch.py via Tools/autotest/sim_vehicle.py
# (-f gazebo-iris --model JSON --no-mavproxy). SITL uses the JSON FDM
# (state JSON <-> servo packets) through the vendored ArduPilotPlugin, and its
# serial0 MAVLink stream is tcp:127.0.0.1:5760 (single client; the
# fpv_ardupilot mavlink_cmd_node is that client).
RUN git clone --recurse-submodules --shallow-submodules --depth 1 \
        --branch Copter-4.7.3 https://github.com/ArduPilot/ardupilot.git /root/ardupilot && \
    cd /root/ardupilot && \
    ./waf configure --board sitl && \
    ./waf copter -j"$(nproc)" && \
    test -x build/sitl/bin/arducopter && \
    echo "ArduPilot SITL build OK"

# Environment setup
RUN echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc

# Clean up (optional)
RUN apt clean && rm -rf /var/lib/apt/lists/*

