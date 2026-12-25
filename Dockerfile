# LA-Planner (Yu, Lu, Mei, Zhou, "Perception-aware Planning for Quadrotor Flight in Unknown and
# Feature-limited Environments", IROS 2025) on ROS 1 Noetic / Ubuntu 20.04, CPU only, headless.
#
# Build:   docker build -t laplanner:demo .
#
# Demo:    flies the three released scenes (run_map1/2/3.launch, no RViz, automatic trigger) in the
#          bundled simulator, reads the planner's own verdict of each flight ("Task Success!!!" or
#          "Task failed!!!") and its own planning times, and compares success rate, navigation time and
#          algorithm runtime with Table I of the paper. It prints the result of every criterion; the exit code
#          only tells whether the working parts work (map1 and map2 reach the goal; map3 flies until the planner
#          gives its verdict). STRICT=1: exit code 0 only if every criterion is met.
#          One flight per scene (about 5 minutes; it needs about 3 free CPU cores, no GPU):
#            docker run --rm laplanner:demo
#          The longer comparison (about 90 minutes), results kept in <out> (writable by uid 1000):
#            docker run --rm -e TRIALS="20 20 30" -e START_RETRIES=0 -e LA_OUT=/out \
#              -v <out>:/out laplanner:demo
#          env: TRIALS        flights in map1, map2, map3 (default "1 1 1")
#               STRICT        1 = the exit code asks for every criterion (default 0, see above)
#               PAPER_PARAMS  1 = a_max 1.5 m/s^2 and t_f 0.35 s, the values printed in the paper;
#                             0 (default) = the values of the released launch files (2.25 and 0.45)
#               START_RETRIES new launches allowed per map when the planner stays in its INIT state and
#                             never takes off (default 2; 0 counts such a launch as a failure). It was seen
#                             when the scene cloud was read more slowly than the planner started.
#               SPEED         ROS clock relative to real time (default 1). With 0.5 all nodes run on a /clock at
#                             half speed, so a slow or busy computer has twice the time for every step
#               LA_OUT        results directory (default: a fresh temporary directory)
#
# All nodes run in wall-clock time, so a slow or busy computer changes the result, above all in map3, the scene
# in which not every flight succeeds (92 of 100 in the paper). The demo prints the real-time factor of every
# flight. On a busy computer use SPEED=0.5.

FROM ros:noetic-perception-focal

ENV DEBIAN_FRONTEND=noninteractive

# The image's ROS apt source (snapshots.ros.org) answers 403 Forbidden: use packages.ros.org.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get -o Acquire::Retries=5 update \
    && apt-get -o Acquire::Retries=5 install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get -o Acquire::Retries=5 update \
    && apt-get -o Acquire::Retries=5 install -y --no-install-recommends \
        build-essential cmake libarmadillo-dev libdw-dev libtbb-dev python3-numpy python3-scipy \
        ros-noetic-cmake-modules ros-noetic-dynamic-reconfigure ros-noetic-laser-geometry \
        ros-noetic-nodelet ros-noetic-tf ros-noetic-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*

# nlopt 2.7.1, the version of the README
RUN curl -fsSL --retry 5 https://github.com/stevengj/nlopt/archive/refs/tags/v2.7.1.tar.gz | tar xz -C /usr/src \
    && cmake -S /usr/src/nlopt-2.7.1 -B /usr/src/nlopt-build -DCMAKE_BUILD_TYPE=Release \
       -DNLOPT_PYTHON=OFF -DNLOPT_OCTAVE=OFF -DNLOPT_MATLAB=OFF -DNLOPT_GUILE=OFF -DNLOPT_SWIG=OFF \
    && cmake --build /usr/src/nlopt-build -j3 --target install \
    && ldconfig && rm -rf /usr/src/nlopt-build

COPY perception_aware_planner /catkin_ws/src/LA-Planner/perception_aware_planner
COPY uav_simulator /catkin_ws/src/LA-Planner/uav_simulator
# exploration_manager/CMakeLists.txt line 7 sets CMAKE_BUILD_TYPE to Debug whatever the command line says, so
# the main node (state machine, failure detector) is compiled without optimisation and uses about 15 % more CPU
# time (docker/REPLICATION_LOG.md). NODE_FLAGS replaces the flags of that build type;
# "--build-arg NODE_FLAGS=-g" gives the build of the repository as it is.
ARG NODE_FLAGS="-g -O3"
# rviz_plugins (Qt, display only) is the one package left out
RUN . /opt/ros/noetic/setup.sh \
    && cd /catkin_ws && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_DEBUG="$NODE_FLAGS" \
       -DCATKIN_BLACKLIST_PACKAGES=rviz_plugins

COPY docker /catkin_ws/docker
RUN chmod +x /catkin_ws/docker/*.sh /catkin_ws/docker/*.py && useradd -m -u 1000 planner
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER planner
CMD ["/catkin_ws/docker/run_demo.sh"]
