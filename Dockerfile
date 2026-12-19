# Headless demo image for EVA-Planner (ICRA 2021, "EVA-Planner: Environmental Adaptive
# Quadrotor Planning").
#
# The repository's simulation (random-forest map, SO3 quadrotor simulator and
# controller, CPU point-cloud sensing, adaptive_planner_node) runs without rviz.
# docker/demo/run_demo.bash sends a goal across a 40 x 5 m random forest, as in the
# paper's benchmark (Table II), and docker/demo/flight_monitor.py records the flight
# (time, path length, mean/max speed, minimum obstacle clearance, speed near vs. far
# from obstacles) and prints "[demo] RESULT: PASS|FAIL".
# CPU only: local_sensing is built in its default CPU (point cloud) mode.
#
# Build (from the repository root):
#   docker build -t eva-planner:demo .
# Run the default trial (40 x 5 m forest in a 40 x 10 m map, 0.16 obs/m2, about 1 minute):
#   docker run --rm eva-planner:demo
# Table II-style sweep over obstacle densities (cylinders per 200 m2 of forest):
#   docker run --rm -e DEMO_DENSITIES="d0.04:8 d0.16:32 d0.28:56 d0.40:80" \
#     -e DEMO_TRIALS=3 eva-planner:demo
# Other options: DEMO_TIMEOUT (s per trial), DEMO_OUT_DIR (per-trial JSON and launch
# logs; mount a volume there to keep them).
# Interactive use with rviz is unchanged: catkin workspace in /ws, see README.md.
FROM osrf/ros:noetic-desktop-full

ARG MAKE_JOBS=3
ARG NLOPT_VERSION=2.7.1
ENV DEBIAN_FRONTEND=noninteractive
# The image's ROS apt source (snapshots.ros.org/noetic/final) answers 403; only Ubuntu
# packages are needed here, so that source is dropped before apt-get update.
RUN rm -f /etc/apt/sources.list.d/ros*.list \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
       libarmadillo-dev python3-scipy python3-numpy cmake curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# NLopt from source: path_searching links the hard-coded /usr/local/lib/libnlopt.so.
RUN curl -fsSL "https://github.com/stevengj/nlopt/archive/refs/tags/v${NLOPT_VERSION}.tar.gz" \
       -o /tmp/nlopt.tar.gz \
    && tar -xzf /tmp/nlopt.tar.gz -C /tmp \
    && cmake -S "/tmp/nlopt-${NLOPT_VERSION}" -B /tmp/nlopt-build -DCMAKE_BUILD_TYPE=Release \
       -DNLOPT_PYTHON=OFF -DNLOPT_OCTAVE=OFF -DNLOPT_MATLAB=OFF -DNLOPT_GUILE=OFF -DNLOPT_SWIG=OFF \
    && cmake --build /tmp/nlopt-build -j "${MAKE_JOBS}" \
    && cmake --install /tmp/nlopt-build \
    && ldconfig \
    && rm -rf /tmp/nlopt.tar.gz "/tmp/nlopt-${NLOPT_VERSION}" /tmp/nlopt-build

WORKDIR /ws
COPY src /ws/src
# src/CMakeLists.txt is a dangling symlink to /opt/ros/melodic; catkin_make recreates it.
# The packages force -std=c++11, but Noetic's PCL 1.10 needs C++14: the flag is raised in
# the image's copy of the sources only.
RUN rm -f /ws/src/CMakeLists.txt \
    && grep -rl --include=CMakeLists.txt -e '-std=c++11' /ws/src \
       | xargs sed -i 's/-std=c++11/-std=c++14/g' \
    && . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j"${MAKE_JOBS}" -l"${MAKE_JOBS}"

COPY docker/demo /ws/docker/demo
RUN useradd -m -u 1000 eva && chmod +x /ws/docker/demo/run_demo.bash
USER eva
ENV WS_DIR=/ws
CMD ["/ws/docker/demo/run_demo.bash"]
