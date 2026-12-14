# Pagor: Pyramid Semantic Graph-based Global Point Cloud Registration with Low Overlap (IROS 2023),
# headless replication image.
#
# ROS 1 Noetic / Ubuntu 20.04 (catkin build as in the README), PCL 1.10, Eigen 3.3.7, glog, yaml-cpp, TBB,
# GTSAM 4.1.1 built from source (pagor/ uses gtsam::GncOptimizer, which first appears in GTSAM 4.1; the
# borglab 4.0 PPA lacks it). CPU only, no GPU, no neural network: the semantic labels are the authors'
# released SalsaNext predictions.
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/hkust-aerial-robotics__pagor:demo .
#
# Data: KITTI odometry laid out as <data>/SS/{velodyne/*.bin,labels_salsanext/*.label,calib.txt,poses.txt}
# for SS in 00 05 06 07 08 (the benchmark loads all five pose files). The authors' kitti_labels.zip
# (OneDrive link in the README, 107 MB) holds labels_salsanext, calib.txt and poses.txt for these sequences;
# docker/fetch_kitti_frames.py fetches only the velodyne scans that the selected pairs need from KITTI's
# official S3 zip with HTTP range requests.
#
# Run (default: the paper's KITTI "hard" split, 10-15 m apart pairs, every DOWNSAMPLE-th pair of each
# sequence; prints the per-sequence success rate (RE < 5 deg, TE < 2 m) and "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 --name osrr_pagor -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=42 \
#     -v <data>:/data osrr/hkust-aerial-robotics__pagor:demo
# Options: -e SEQS="00 05 06 07 08" (sequences to evaluate), -e DOWNSAMPLE=100 (keep every N-th pair; 1 = all
# 48026 pairs), -e CONFIG=pagor.yaml (or segregator.yaml for the Segregator baseline), -e MIN_SUCC=0.5
# (PASS threshold on the overall success rate), -e OUT_DIR=<dir> (log copy; default: a temporary directory).
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates python3 \
        libeigen3-dev libboost-all-dev libgoogle-glog-dev libyaml-cpp-dev libtbb-dev libpcl-dev \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-eigen-conversions \
        ros-noetic-nav-msgs ros-noetic-sensor-msgs ros-noetic-geometry-msgs ros-noetic-message-generation \
    && rm -rf /var/lib/apt/lists/*

# GTSAM 4.1.1 (GncOptimizer), system Eigen to match PCL, no -march=native so the image is portable.
RUN git clone --depth 1 -b 4.1.1 https://github.com/borglab/gtsam.git /tmp/gtsam \
    && cmake -S /tmp/gtsam -B /tmp/gtsam/build -DCMAKE_BUILD_TYPE=Release \
        -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_WITH_TBB=OFF \
        -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=OFF \
    && make -C /tmp/gtsam/build -j3 install && rm -rf /tmp/gtsam && ldconfig

COPY . /catkin_ws/src/Pagor
RUN source /opt/ros/noetic/setup.bash && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3 \
    && test -x devel/lib/pagor/kitti_bm

# Non-root runtime user; glog writes to <package>/Log, so that folder is made writable.
RUN useradd -m -u 1000 pagor && mkdir -p /catkin_ws/src/Pagor/Log && chown pagor /catkin_ws/src/Pagor/Log \
    && chmod +x /catkin_ws/src/Pagor/docker/*.sh
ENV LD_LIBRARY_PATH=/usr/local/lib
USER pagor
WORKDIR /catkin_ws
CMD ["/catkin_ws/src/Pagor/docker/run_demo.sh"]
