# LAMM (RA-L 2025, "Large-Scale Multi-Session Point-Cloud Map Merging") headless replication image.
#
# ROS 1 Noetic / Ubuntu 20.04 (the authors' tested setup): Eigen 3.3.7 (focal), GTSAM 4.0.3 (borglab PPA),
# Ceres 2.1.0 (source), libtbb 2020.1, Livox-SDK v2.3.0 (for the vendored livox_ros_driver, which M-detector
# needs at build time). Builds the three catkin packages: btc_loop (map merging), m_detector (moving-object
# removal) and livox_ros_driver. CPU only.
# Fixes: backward.hpp missing from the repo (fetched, backward-cpp v1.6); M-detector's message headers are
# generated before its node (missing add_dependencies); TBBBuild.cmake stub (see below).
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/hku-mars__lamm:demo .
# Data: the authors' test_data.zip on Google Drive is 10.5 GB; docker/fetch_test_data.py pulls only a subset with
# HTTP range requests (every 4th scan of the three KITTI00 sessions + the 500-scan HeLiPR moving-object sample,
# ~1.9 GB compressed / ~4.6 GB on disk):
#   python3 docker/fetch_test_data.py ./lamm_data --step 4
# Run (headless; map merging of the 3 sessions, ATE vs. KITTI00 GT, then M-detector on HeLiPR;
# prints "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --name osrr_lamm -e ROS_DOMAIN_ID=215 -v $PWD/lamm_data/test_data:/data osrr/hku-mars__lamm:demo
# Options: -e DEMO_PARTS="merge" or "mdet" to run one part only.
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget ca-certificates software-properties-common \
        libeigen3-dev libgoogle-glog-dev libgflags-dev libatlas-base-dev libsuitesparse-dev \
        libtbb-dev libgsl-dev libdw-dev libboost-all-dev python3-dev python3-numpy \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge \
        ros-noetic-tf ros-noetic-tf-conversions ros-noetic-eigen-conversions \
        ros-noetic-rosbag ros-noetic-visualization-msgs ros-noetic-nav-msgs \
    && add-apt-repository -y ppa:borglab/gtsam-release-4.0 \
    && apt-get update && apt-get install -y --no-install-recommends libgtsam-dev libgtsam-unstable-dev \
    && rm -rf /var/lib/apt/lists/*

# Ceres >= 2.1 (focal ships 1.14)
RUN git clone --depth 1 -b 2.1.0 https://github.com/ceres-solver/ceres-solver.git /tmp/ceres \
    && cmake -S /tmp/ceres -B /tmp/ceres/build -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF \
    && make -C /tmp/ceres/build -j3 install && rm -rf /tmp/ceres

# Livox-SDK v1 (static lib needed by livox_ros_driver)
RUN git clone --depth 1 -b v2.3.0 https://github.com/Livox-SDK/Livox-SDK.git /tmp/livox \
    && cmake -S /tmp/livox -B /tmp/livox/build && make -C /tmp/livox/build -j3 install && rm -rf /tmp/livox

# M-detector's CMakeLists includes /usr/share/cmake/Modules/TBBBuild.cmake and calls tbb_build() (from a TBB
# source tree installed per the README's TBB guide). Debian's libtbb-dev already provides TBBConfig.cmake, so a
# no-op tbb_build() is enough.
RUN mkdir -p /usr/share/cmake/Modules && echo 'function(tbb_build)' > /usr/share/cmake/Modules/TBBBuild.cmake \
    && echo 'endfunction()' >> /usr/share/cmake/Modules/TBBBuild.cmake

# backward.hpp (backward-cpp, used with BACKWARD_HAS_DW by both packages) is not in the repository
RUN wget -q -O /usr/local/include/backward.hpp https://raw.githubusercontent.com/bombela/backward-cpp/v1.6/backward.hpp

COPY . /root/catkin_ws/src/LAMM
RUN rm -rf /root/catkin_ws/src/LAMM/*.pdf /root/catkin_ws/src/LAMM/.git \
    && source /opt/ros/noetic/setup.bash && cd /root/catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3 m_detector_generate_messages_cpp \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3

ENV LD_LIBRARY_PATH=/usr/local/lib:/usr/lib
COPY docker/run_demo.sh docker/eval_merge.py docker/*.launch /root/demo/
RUN chmod +x /root/demo/run_demo.sh
CMD ["/root/demo/run_demo.sh"]
