# AMR Simulation Stack (MuJoCo + Gazebo Harmonic / ROS 2 Jazzy)

Reproducible simulation stack for the **v3.1 Cleanup Sculpted Open Exo-Cage** Ackermann AMR (`0.137 m` wheelbase, `0.15485 m` rear track, `0.116 m` kingpin track, `0.35 m` minimum turning radius, `1.570 kg` loaded mass).

Both simulators consume the exact same physical datums and CAD STL meshes from `urdf/` without modifying the `sim2real` contract.

## Layout

- `sim/mujoco/` — Hand-tuned MJCF (`amr.xml`), matching worlds (`scene_empty.xml`, `scene_indoor_room.xml`), exact Ackermann helper (`ackermann.py`), automated physics check suite (`check_physics.py`), and interactive viewer (`viewer.py`).
- `sim/gazebo/` — ROS 2 `ament_cmake` package (`amr_gazebo`) with matching SDF worlds (`empty.sdf`, `indoor_room.sdf`), `ros_gz_bridge`, `laser_filters` (masks `~6.4°` rear TP-Link Wi-Fi whip shadow), `robot_localization` EKF, `slam_toolbox`, Nav2 (`SmacPlannerHybrid` + `RegulatedPurePursuitController`, `TwistStamped`), launch files, and RViz2 config.
- `sim/docker/` — Docker + NVIDIA Container Toolkit setup (`Dockerfile`, `compose.yaml`, `entrypoint.sh`) packaging ROS 2 Jazzy, Gazebo Harmonic, Nav2, SLAM Toolbox, and an isolated `/opt/mujoco-venv`.

## Quickstart (on `msi-ubuntu` with RTX 3070)

### 1. Build the container image
```bash
mkdir -p ~/.cache/amr-colcon
docker compose -f sim/docker/compose.yaml build
```

### 2. Run the MuJoCo physics check suite
```bash
docker compose -f sim/docker/compose.yaml run --rm sim \
  /opt/mujoco-venv/bin/python /ws/src/amr/sim/mujoco/check_physics.py
```

Interactive MuJoCo viewer (requires X11 forwarding / `xhost +local:docker`):
```bash
xhost +local:docker
docker compose -f sim/docker/compose.yaml run --rm sim \
  /opt/mujoco-venv/bin/python /ws/src/amr/sim/mujoco/viewer.py --scene indoor_room
```

### 3. Build ROS 2 packages (`amr_description` + `amr_gazebo`)
```bash
docker compose -f sim/docker/compose.yaml run --rm sim \
  colcon --log-base /ws/colcon/log build \
    --base-paths /ws/src/amr/urdf /ws/src/amr/sim/gazebo \
    --build-base /ws/colcon/build \
    --install-base /ws/colcon/install
```

### 4. Launch Gazebo Harmonic simulation
Full GUI + RViz2 in the ~4×4 m indoor room:
```bash
xhost +local:docker
docker compose -f sim/docker/compose.yaml run --rm sim \
  ros2 launch amr_gazebo sim.launch.py world:=indoor_room camera_mode:=pi_cam_v2
```

Headless server smoke test:
```bash
docker compose -f sim/docker/compose.yaml run --rm sim \
  ros2 launch amr_gazebo sim.launch.py world:=indoor_room headless:=true rviz:=false
```

### 5. Launch SLAM & Nav2 (in extra shells attached to `amr-sim`)
```bash
docker exec -it amr-sim /usr/local/bin/entrypoint.sh ros2 launch amr_gazebo slam.launch.py
docker exec -it amr-sim /usr/local/bin/entrypoint.sh ros2 launch amr_gazebo nav2.launch.py
```

### 6. Keyboard teleop (`TwistStamped`)
```bash
docker exec -it amr-sim /usr/local/bin/entrypoint.sh \
  ros2 run teleop_twist_keyboard teleop_twist_keyboard \
    --ros-args -p stamped:=true -r cmd_vel:=/ackermann_steering_controller/reference
```
