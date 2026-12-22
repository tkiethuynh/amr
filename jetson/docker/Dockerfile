FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-humble-foxglove-bridge \
    ros-humble-rplidar-ros \
    ros-humble-robot-state-publisher \
    ros-humble-joint-state-publisher \
    ros-humble-xacro \
    ros-humble-slam-toolbox \
    ros-humble-rmw-cyclonedds-cpp \
    python3-colcon-common-extensions \
    git \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws
RUN git clone --depth 1 -b ros2 https://github.com/MAPIRlab/rf2o_laser_odometry.git /ros2_ws/src/rf2o_laser_odometry
COPY urdf /ros2_ws/src/amr_description

ARG COLCON_JOBS=2
RUN bash -c "source /opt/ros/humble/setup.bash && MAKEFLAGS=\"-j${COLCON_JOBS}\" colcon build --symlink-install --packages-select amr_description rf2o_laser_odometry --parallel-workers ${COLCON_JOBS}"

COPY ros2_ws/src/amr_bringup /ros2_ws/src/amr_bringup
RUN bash -c "source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && colcon build --symlink-install --packages-select amr_bringup"

RUN printf '#!/bin/bash\nset -e\nsource /opt/ros/humble/setup.bash\nif [ -f /ros2_ws/install/setup.bash ]; then source /ros2_ws/install/setup.bash; fi\nexec "$@"\n' > /ros_entrypoint.sh \
    && chmod +x /ros_entrypoint.sh

ENTRYPOINT ["/ros_entrypoint.sh"]
CMD ["ros2", "launch", "amr_bringup", "sensors.launch.py"]
