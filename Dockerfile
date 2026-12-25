# CERLAB UAV Autonomy Framework: exploration demo (HIRE planner)
# Xu, Suzuki, Zhan, Shimada, "Heuristic-based Incremental Probabilistic Roadmap for Efficient UAV
# Exploration in Dynamic Environments", ICRA 2024 (arXiv 2309.09121).
# ROS 1 Noetic + Gazebo 11 on Ubuntu 20.04, headless (Xvfb), CPU only by default.
#
# Build:  docker build -t cerlab:demo .
#
# Demo:   one exploration of the paper's Office world, about 5 simulated minutes (7 real minutes):
#         docker run --rm --cpus=3 cerlab:demo
#
# Paper comparison (3 worlds, 3 runs each; results kept in <out>, which must be writable by uid 1000):
#         docker run --rm --cpus=3 -e WORLDS="corridor office maze" -e RUNS=3 -e OUT_DIR=/out \
#             -v <out>:/out cerlab:demo
#
# The demo prints each criterion with its fixed limits. The exit code only covers the working parts
# (every run finishes, and the whole-map volume reaches its limit C3); STRICT=1 asks for all criteria.
#
# Environment: WORLDS (corridor, office, maze, office_dynamic), RUNS, SETTINGS (paper = Table I of the
#         paper, repo = the repository's own parameters), SPEED (upper limit of the simulation speed
#         relative to real time), OUT_DIR (default: a new temporary directory), STRICT.
#
# The submodule folders are empty in a plain clone, so the sources are fetched here at the commits the
# main repository points to. Only autonomous_flight differs: the main repository points to its px4 branch,
# and the README asks for the "simulation" branch for these demos.

FROM osrf/ros:noetic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive

# snapshots.ros.org answers 403: use packages.ros.org with the current ROS key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get -o Acquire::Retries=8 update \
    && apt-get -o Acquire::Retries=8 install -y --no-install-recommends curl ca-certificates git xvfb \
    && curl -fsSL --retry 8 --retry-connrefused https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list

RUN apt-get -o Acquire::Retries=8 update \
    && apt-get -o Acquire::Retries=8 install -y --no-install-recommends \
       ros-noetic-octomap-ros ros-noetic-octomap-msgs ros-noetic-mavros ros-noetic-mavros-msgs \
       ros-noetic-vision-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY docker/fetch_modules.sh docker/modules.txt /opt/demo/
RUN bash /opt/demo/fetch_modules.sh /opt/demo/modules.txt /catkin_ws/src

# tracking_controller and flightBase divide by the time since the last timer event, which can be 0 with a
# simulated clock; the NaN command then destroys the simulated drone's state. See the two small patches.
COPY docker/patches /opt/demo/patches
RUN cd /catkin_ws/src \
    && git -C tracking_controller apply /opt/demo/patches/tracking_controller.patch \
    && git -C autonomous_flight apply /opt/demo/patches/autonomous_flight.patch

ARG JOBS=2
RUN . /opt/ros/noetic/setup.sh && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j${JOBS}

COPY docker/*.py docker/*.sh docker/*.launch docker/*.yaml /opt/demo/

RUN useradd -m -u 1000 uav
ENV PYTHONUNBUFFERED=1 ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONDONTWRITEBYTECODE=1
USER uav
WORKDIR /home/uav
CMD ["bash", "/opt/demo/run_demo.sh"]
