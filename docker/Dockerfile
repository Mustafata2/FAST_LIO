# FAST-LIO (this repository, branch subt: upstream ROS2 with our changes) and fastlio_manager, which
# starts and stops FAST-LIO through ROS services. Built from the repository root:
#   cd docker && docker compose build
FROM ros:jazzy

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-colcon-common-extensions python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws

# The whole repository is FAST-LIO (ikd-Tree included: clone with --recursive). Its docker/ folder
# also holds two packages, moved next to it: colcon does not look for packages inside a package.
COPY . src/FAST_LIO
RUN mv src/FAST_LIO/docker/fastlio_manager src/FAST_LIO/docker/livox_ros_driver2 src/ \
    && test -f src/FAST_LIO/include/ikd-Tree/ikd_Tree.cpp \
       || (echo "include/ikd-Tree is empty: clone with --recursive" && exit 1)

RUN apt-get update \
    && (rosdep update --rosdistro jazzy || true) \
    && rosdep install --from-paths src --ignore-src -y --rosdistro jazzy \
    && rm -rf /var/lib/apt/lists/*

RUN source /opt/ros/jazzy/setup.bash \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && rm -rf build log

COPY docker/entrypoint.sh /entrypoint.sh
ENTRYPOINT ["/entrypoint.sh"]
# FAST-LIO stays off until /fastlio/start. The manager itself, not "ros2 run": the command is PID 1,
# and "ros2 run" would neither handle docker stop's SIGTERM nor pass it on (FAST-LIO killed, not stopped).
CMD ["/ws/install/fastlio_manager/lib/fastlio_manager/manager", "--ros-args", "--params-file", "/config/manager.yaml"]
