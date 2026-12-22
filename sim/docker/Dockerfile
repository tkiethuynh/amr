FROM osrf/ros:jazzy-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ENV LANG=C.UTF-8
ENV LC_ALL=C.UTF-8

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-pip \
    python3-venv \
    ros-jazzy-ackermann-steering-controller \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-laser-filters \
    ros-jazzy-nav2-bringup \
    ros-jazzy-navigation2 \
    ros-jazzy-robot-localization \
    ros-jazzy-ros-gz \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-slam-toolbox \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-xacro \
    && rm -rf /var/lib/apt/lists/*

# Isolated MuJoCo Python environment (keeps ROS 2 system Python untouched)
RUN python3 -m venv /opt/mujoco-venv \
    && /opt/mujoco-venv/bin/pip install --no-cache-dir --upgrade pip \
    && /opt/mujoco-venv/bin/pip install --no-cache-dir mujoco numpy

COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

WORKDIR /ws
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
