# AGENTS.md

## Cursor Cloud specific instructions

### Environment overview

This is a ROS 2 Humble workspace for an autonomous Ackermann-steering car. The host VM runs Ubuntu 24.04, but ROS 2 Humble requires Ubuntu 22.04, so the development environment runs inside a Docker container (`nav2-humble-dev`) based on `ros:humble`.

### Docker container

- **Image name:** `nav2-humble-dev` (built from `/workspace/Dockerfile.dev`)
- **Container name:** `nav2-dev`
- The workspace is bind-mounted at `/ws` inside the container.
- All ROS 2, colcon, and Gazebo commands must be run inside the container:
  ```bash
  sudo docker exec nav2-dev bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && <COMMAND>"
  ```

### Starting the environment

1. **Start Docker daemon** (if not running):
   ```bash
   sudo dockerd &>/tmp/dockerd.log &
   sleep 5
   ```

2. **Start the container** (if not running):
   ```bash
   sudo docker start nav2-dev 2>/dev/null || \
   sudo docker run -d --name nav2-dev --privileged \
     -v /workspace:/ws -e DISPLAY=:99 --network host \
     nav2-humble-dev tail -f /dev/null
   ```

3. **Start Xvfb** (needed for Gazebo's Qt dependency):
   ```bash
   sudo docker exec -d nav2-dev bash -c "Xvfb :99 -screen 0 1024x768x24 &>/dev/null &"
   ```

### Building the workspace

```bash
sudo docker exec nav2-dev bash -c "source /opt/ros/humble/setup.bash && cd /ws && colcon build --symlink-install"
```

All 5 packages: `ackermann_car_description`, `nav2_ackermann`, `f1_racing`, `gps_util`, `vehicle_velocity`.

### Running the simulation

Launch Gazebo headless (no RViz) inside the container:
```bash
sudo docker exec -d nav2-dev bash -c "export DISPLAY=:99 && export IGN_GAZEBO_HEADLESS_RENDERING=1 && source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && ros2 launch ackermann_car_description gazebo_sim.launch.py use_rviz:=false"
```

Wait ~15 seconds for all bridges to initialize. Verify with:
```bash
sudo docker exec nav2-dev bash -c "source /opt/ros/humble/setup.bash && source /ws/install/setup.bash && ros2 topic list"
```

Expected topics: `/clock`, `/cmd_vel`, `/fix`, `/imu`, `/joint_states`, `/odom`, `/scan`, `/tf`, `/tf_static`.

### Gotchas and caveats

- **GPU-dependent sensors** (`/scan`, `/imu`) may not publish data without a GPU. The lidar uses `GpuLidar` plugin. Odometry, joint states, TF, and clock all work without GPU.
- **Gazebo requires Xvfb** even in headless mode because its Qt-based process needs a display to initialize. Always start Xvfb before launching Gazebo.
- **`--symlink-install`** means Python and config file changes take effect without rebuilding, but CMake/URDF changes require a rebuild.
- **Timing:** The simulation launch has timed actions: spawn at t=4s, sensor bridge at t=7s, RViz at t=8s. Wait at least 15s before checking topics.
- The `ign gazebo` command (not `gz sim`) is used — this is Ignition Fortress (v6), the version matched to ROS 2 Humble.
- For launch recipes (F1 racing, SLAM, Nav2, GPS util), see `WORKSPACE.md` and `SIM_LAUNCH_AND_TEST.md`.
