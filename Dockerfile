# ConFusion (RAL 2019) -- ROS 1 Melodic catkin build + headless TagTracker demo.
#
# Build:   docker build --progress=plain -t osrr/tsandy__confusion:demo .
#
# Run the full headless demo (gtest unit tests, then the AprilTag+IMU TagTracker
# example on the bundled example/vi_test.bag for several MHE window sizes, a batch
# (full smoothing) problem triggered at the end of each run, and an MHE-vs-batch
# evaluation; prints "[demo] RESULT: PASS|FAIL"):
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=342 --name osrr_confusion \
#              -v $PWD/results:/results osrr/tsandy__confusion:demo
#
# Options (env vars): BATCH_SIZES="5 2 10 20 40" (MHE window sizes; 5 is the shipped
#          config), TCI=150218|shipped|050119 (camera-IMU extrinsic block of the config;
#          the shipped 250619 one belongs to a newer rig than the 2018 bag),
#          FIX_CORNERS=1|0 (reorder the bag's TL,TR,BL,BR tag corners to ConFusion's cyclic
#          order, see docker/fix_bag.py), RUN_TESTS=1, PLAY_RATE=1.0,
#          ROS_MASTER_PORT (default 11300+ROS_DOMAIN_ID).
# Reproduce the upstream-as-shipped behaviour (estimator diverges):
#          docker run --rm --cpus=3 -e ROS_DOMAIN_ID=342 -e TCI=shipped -e FIX_CORNERS=0 \
#              -e BATCH_SIZES=5 -e RUN_TESTS=0 osrr/tsandy__confusion:demo
# Only the unit tests:
#          docker run --rm osrr/tsandy__confusion:demo /confusion_docker/run_tests.bash
#
# No GPU and no display needed (rviz is not started).

FROM osrf/ros:melodic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        libceres-dev libsuitesparse-dev libgoogle-glog-dev python-numpy \
    && rm -rf /var/lib/apt/lists/*

# Copy the package sources (docker/ is copied last so script edits keep the build cache)
WORKDIR /catkin_ws/src/confusion
COPY CMakeLists.txt package.xml license.txt ./
COPY include include
COPY src src
COPY msg msg
COPY test test
COPY example example
COPY matlab matlab
COPY docker/patch_timing.py /tmp/patch_timing.py
# Patch the *container copy* of the example node so it prints the per-update wall
# time and the current number of states in the MHE window (upstream computes
# t_iter but never prints it).
RUN python /tmp/patch_timing.py \
        /catkin_ws/src/confusion/example/confusion_example/impl/TagTrackerRos.h \
    && mkdir -p /catkin_ws/src/confusion/data \
    && cp /catkin_ws/src/confusion/example/tagtracker_config.cfg /confusion_default_config.cfg

WORKDIR /catkin_ws
RUN /bin/bash -c "source /opt/ros/melodic/setup.bash && \
      catkin_make -DCMAKE_BUILD_TYPE=Release -j3 && \
      catkin_make tests -DCMAKE_BUILD_TYPE=Release -j3"

COPY docker /catkin_ws/src/confusion/docker
RUN ln -s /catkin_ws/src/confusion/docker /confusion_docker \
    && chmod +x /confusion_docker/*.bash
CMD ["/confusion_docker/run_demo.bash"]
