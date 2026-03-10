# Sim launch and test instructions

Use this file to launch the workspace in simulation and run tests. All commands assume you are on Linux with ROS2 Humble and the workspace at `nav2_ws`.

---

## One-time setup (build)

```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

---

## 1. Gazebo sim only — drive with keyboard

**Terminal 1 — start sim:**
```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch ackermann_car_description gazebo_sim.launch.py
```

Wait until Gazebo and RViz are up (car in outdoor world, lidar visible).

**Terminal 2 — teleop:**
```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/cmd_vel
```

**Test:** Drive with keyboard; in RViz you should see the robot and `/scan`. Optional: `ros2 topic hz /fix` to confirm GPS at ~10 Hz.

---

## 2. F1 racing (full stack: Gazebo + racing line + controller + lap timer)

Single launch brings up Gazebo, racing line, controller, and RViz. No separate teleop — car follows the track automatically.

```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch f1_racing racing.launch.py
```

- **Timing:** Racing line at ~10 s, controller + lap timer at ~11 s, RViz at ~12 s. Give it a few seconds after Gazebo loads.
- **Test:** Car should drive the oval; in RViz check `/racing_line`, `/racing/markers` (carrot + speed bars), and terminal for lap times and speed.
- **Optional:** `ros2 launch f1_racing racing.launch.py throttle_gain:=1.0` for full speed; `optimise:=false` for faster startup.

---

## 3. F1 racing + GPS pose

Same as F1 racing, but also run the GPS pose publisher so you can see `/gps_pose` in RViz.

**Terminal 1 — F1 racing (includes Gazebo):**
```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch f1_racing racing.launch.py
```

**Terminal 2 — GPS pose (start after sim is up, e.g. after ~15 s):**
```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch gps_util gps_util.launch.py
```

**Test:** In RViz add a **Pose** display, set topic to `/gps_pose`, frame `map`. You should see a pose that tracks the car (GPS-derived position in map frame).

---

## 4. SLAM — build a map

Starts Gazebo + SLAM; you drive to build the map, then save it.

```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch nav2_ackermann slam.launch.py
```

- **Timing:** SLAM at ~10 s, RViz at ~12 s.
- **Test:** In a second terminal run teleop and drive around; map should build in RViz. When done, save the map:

```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run nav2_map_server map_saver_cli -f src/nav2_ackermann/maps/outdoor_map
```

This creates `outdoor_map.pgm` and `outdoor_map.yaml` in `src/nav2_ackermann/maps/`.

---

## 5. Nav2 — autonomous navigation (needs a saved map)

Use after you have a map from section 4. Replace the `map:=` path if your map is elsewhere.

```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch nav2_ackermann nav2.launch.py map:=/home/akr/nav2_ws/src/nav2_ackermann/maps/outdoor_map.yaml
```

- **Timing:** Localisation at ~10 s, Nav2 at ~12 s, RViz at ~13 s.
- **Test:** In RViz use **2D Pose Estimate** to set the robot’s pose on the map, then **Nav2 Goal** to send a goal; the car should plan and drive.

---

## 6. GPS waypoint recording (with any running sim)

Start this when Gazebo + sensor bridge are already running (e.g. after launching F1 racing or Gazebo-only).

**Terminal 1 — sim (e.g. F1 or Gazebo-only):**
```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch f1_racing racing.launch.py
# or: ros2 launch ackermann_car_description gazebo_sim.launch.py
```

**Terminal 2 — GPS util with recorder:**
```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch gps_util gps_util.launch.py record:=true
```

**Terminal 3 — drive and record:**  
Drive with teleop (if you used Gazebo-only), or let F1 run. Each time you want to record the current position as a waypoint:

```bash
ros2 service call /record_waypoint std_srvs/srv/Trigger {}
```

**Test:** Recorder logs each waypoint in the terminal. To save to a file, run the recorder with an output file, e.g. create a config or pass params (see `gps_util` package for `output_file` parameter).

---

## Quick sanity checks (any sim running)

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 topic list
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /fix
ros2 topic echo /gps_pose --once   # only after launching gps_util
```

---

## Paths summary

| Item | Path |
|------|------|
| Workspace | `/home/akr/nav2_ws` |
| Map (example) | `/home/akr/nav2_ws/src/nav2_ackermann/maps/outdoor_map.yaml` |
| Example track | `src/f1_racing/config/example_track.yaml` |
