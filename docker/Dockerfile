# ORB-SLAM2 (T-RO 2017): monocular, stereo and RGB-D SLAM, without a display, on the CPU.
#
# Build (from the repository root; docker/Dockerfile.dockerignore leaves .git out of the image):
#   docker build -t orb_slam2 -f docker/Dockerfile .
# Short check without data (synthetic stereo room):
#   docker run --rm orb_slam2
# The sequences of Tables II and III that are found in <data>, 5 runs each (see docker/orbslam2_demo.py):
#   docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data:ro -v <out>:/out orb_slam2 \
#     python3 docker/orbslam2_demo.py --runs 5
#   <data>/euroc/MH_01_easy/mav0/{cam0,cam1,state_groundtruth_estimate0}   EuRoC MAV, ASL format
#   <data>/tum/rgbd_dataset_freiburg1_desk/{rgb,depth,groundtruth.txt}     TUM RGB-D
#   Create <out> first, so that it belongs to you.
#
# Ubuntu 16.04 is one of the systems named in the README: the authors' code compiles there unchanged
# (GCC 5.4, OpenCV 2.4.9, Eigen 3.3). The code uses -march=native: an image built on one computer may not start
# on another one, so build it where you run it.
FROM ubuntu:16.04

ARG JOBS=3
ARG PANGOLIN_TAG=v0.5

RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential ca-certificates cmake git \
      libeigen3-dev libgl1-mesa-dev libgl1-mesa-dri libglew-dev libopencv-dev \
      python3 python3-numpy xauth xvfb \
    && rm -rf /var/lib/apt/lists/*

RUN git clone --depth 1 -b ${PANGOLIN_TAG} https://github.com/stevenlovegrove/Pangolin.git /opt/Pangolin \
    && mkdir /opt/Pangolin/build && cd /opt/Pangolin/build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF \
    && make -j${JOBS} install && ldconfig && rm -rf /opt/Pangolin/build

WORKDIR /opt/ORB_SLAM2
COPY . .

# The steps of build.sh, with a limited number of jobs (build.sh calls "make -j").
RUN for part in Thirdparty/DBoW2 Thirdparty/g2o .; do \
      mkdir -p "/opt/ORB_SLAM2/$part/build" && cd "/opt/ORB_SLAM2/$part/build" \
      && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j${JOBS} || exit 1; \
    done \
    && cd /opt/ORB_SLAM2/Vocabulary && tar -xf ORBvoc.txt.tar.gz

# Copies of the examples without the viewer and with a count of late frames, in docker/bin.
RUN sh docker/build_headless.sh

RUN useradd -m -u 1000 demo && mkdir -p /out && chown demo /out && chmod 1777 /out
ENV OUT_DIR=/out
USER demo
CMD ["python3", "docker/orbslam2_demo.py"]
