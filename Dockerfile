# 4DRadarSLAM (Zhang, Zhuge et al., ICRA 2023) on ROS 1 Noetic / Ubuntu 20.04, CPU only, headless.
#
# Data:    docker/fetch_data.sh <data>     (authors' car park bag, 3.7 GB, and ground truth; public Google Drive)
# Build:   docker build -t osrr/zhuge2333__4dradarslam:demo .
# Demo:    docker run --rm -v <data>:/data:ro osrr/zhuge2333__4dradarslam:demo
#          Plays the bag in real time (no frame is lost with 3 CPUs) into the three nodelets with the parameters of
#          radar_graph_slam.launch, for APDGICP and GICP with and without loop closure (about 33 minutes),
#          evaluates with rpg_trajectory_evaluation and prints "[demo] RESULT: PASS|FAIL".
#          env: RUNS (default 1; medians are compared), RATE (1; upstream uses 3), OUT (results dir; mount it to keep them),
#               CONFIGS ("FAST_APDGICP FAST_APDGICP+LC FAST_GICP FAST_GICP+LC"; also NDT_OMP, FAST_VGICP, ICP)
FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive
# The image's ROS apt source (snapshots.ros.org) answers 403: use packages.ros.org with the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates git patch \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -rf /var/lib/apt/lists/*
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-geodesy ros-noetic-nmea-msgs ros-noetic-libg2o ros-noetic-gtsam ros-noetic-interactive-markers \
        ros-noetic-tf-conversions \
        python3-numpy python3-scipy python3-yaml python3-colorama python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

# Pinned dependencies: the authors' two packages, ndt_omp and the evaluation tool.
RUN mkdir -p /catkin_ws/src && cd /catkin_ws/src \
    && git clone https://github.com/zhuge2333/fast_apdgicp && git -C fast_apdgicp checkout -q 8d1e118 \
    && git clone https://github.com/zhuge2333/barometer_bmp388 && git -C barometer_bmp388 checkout -q 769411c \
    && git clone https://github.com/koide3/ndt_omp && git -C ndt_omp checkout -q 5495fd9 \
    && git clone https://github.com/uzh-rpg/rpg_trajectory_evaluation /opt/rpg_trajectory_evaluation \
    && git -C /opt/rpg_trajectory_evaluation checkout -q 8c8ceec
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws && catkin_make -j2

COPY CMakeLists.txt package.xml nodelet_plugins.xml setup.py LICENSE /catkin_ws/src/4DRadarSLAM/
COPY apps /catkin_ws/src/4DRadarSLAM/apps
COPY cmake /catkin_ws/src/4DRadarSLAM/cmake
COPY config /catkin_ws/src/4DRadarSLAM/config
COPY include /catkin_ws/src/4DRadarSLAM/include
COPY launch /catkin_ws/src/4DRadarSLAM/launch
COPY msg /catkin_ws/src/4DRadarSLAM/msg
COPY srv /catkin_ws/src/4DRadarSLAM/srv
COPY src /catkin_ws/src/4DRadarSLAM/src
COPY docker/patches /catkin_ws/src/4DRadarSLAM/docker/patches
# Two open upstream pull requests by yi-wang-ai: #19 (KeyFrame symbol missing in the odometry library; it is
# only found if the back-end nodelet is loaded too) and #18 (uninitialised IMU buffer indices).
RUN cd /catkin_ws/src/4DRadarSLAM && patch -p1 < docker/patches/link_and_init.patch \
    && . /opt/ros/noetic/setup.sh && cd /catkin_ws && catkin_make -j2
COPY docker/demo /catkin_ws/src/4DRadarSLAM/docker/demo
RUN cd /catkin_ws/src/4DRadarSLAM \
    && python3 docker/demo/make_launch.py launch/radar_graph_slam.launch /catkin_ws/headless.launch

# The back-end writes its trajectory to a path under /home/zhuge fixed in the source.
RUN useradd -m -u 1000 zhuge
ENV HEADLESS_LAUNCH=/catkin_ws/headless.launch ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1 OMP_NUM_THREADS=3
USER zhuge
CMD ["/catkin_ws/src/4DRadarSLAM/docker/demo/run_demo.sh"]
