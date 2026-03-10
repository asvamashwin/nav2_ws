# nav2_ws — Ackermann Car Autonomous Racing Workspace

**ROS2 Distro:** Humble  
**Simulator:** Ignition Gazebo Fortress (v6.17.1)  
**Platform:** Ubuntu 22.04, ThinkPad P1 Gen 7

---

## Workspace Structure

```
nav2_ws/
├── src/
│   ├── ackermann_car_description/   # Robot URDF, Gazebo sim, sensor bridges
│   ├── nav2_ackermann/              # Nav2 stack (SLAM + autonomous navigation)
│   ├── f1_racing/                   # F1-style racing stack (max-speed racing)
│   ├── gps_util/                    # GPS: ENU conversion, pose publisher, waypoint recording
│   └── vehicle_velocity/            # Speed from wheel + 6-axis IMU fusion (encoder: 12 ticks/shaft, 8 shaft/wheel)
└── WORKSPACE.md                     # ← this file
```

---

## Infrastructure Overview

| Layer | Description | Packages / Topics |
|-------|-------------|--------------------|
| **Sensors** | 2D lidar (RPLidar A2), odometry, IMU, **GPS** | `ackermann_car_description`: `/scan`, `/odom`, `/imu`, `/fix` |
| **F1 algorithms** | Waypoint-based racing: min-curvature line, velocity profile, pure-pursuit | `f1_racing`: `/racing_line`, `/cmd_vel` |
| **Waypoint-based 2D lidar** | SLAM, Nav2 (planner + controller + waypoint follower) | `nav2_ackermann`: `/map`, `/goal_pose`, waypoint lists |
| **GPS features** | Global position, ENU conversion, waypoint recording | `gps_util`: `/fix` → `/gps_pose`, waypoint YAML in lat/lon |
| **Speed/velocity** | Wheel encoder (or joint_states) + 6-axis IMU fusion | `vehicle_velocity`: `/vehicle/speed` used by F1 racing controller |

- **F1 stack**: Track defined as list of (x, y) waypoints (YAML); racing line optimiser and velocity profiler run on that path; controller follows it using odometry.
- **Nav2 stack**: Map from 2D lidar (SLAM or pre-built); navigation and waypoint following use `/scan`, `/odom`, and `/tf`.
- **GPS**: Raw fix on `/fix` (sensor_msgs/NavSatFix). The `gps_util` package provides conversion from lat/lon to local ENU (using the same origin as Gazebo’s spherical_coordinates), a **GPS pose publisher** for visualization/fusion, and **waypoint recording** in GPS coordinates for real-world tracks.

---

## Package 1 — `ackermann_car_description`

### Robot specs (single source of truth: `urdf/ackermann_car.urdf.xacro`)

| Property | Value |
|---|---|
| Chassis | 0.40 × 0.25 × 0.15 m, 5 kg |
| Wheelbase | 0.28 m |
| Track | 0.25 m |
| Wheel radius | 0.05 m |
| Drive | Rear-wheel drive via 24 000 RPM motor → differential → both rear wheels |
| Steering | Front Ackermann (max ±0.52 rad → min turning radius ≈ 0.49 m) |
| Min turning radius | 0.49 m (= wheelbase / tan(max\_steer)) |
| Lidar | RPLidar A2 — 360°, 12 m range, 720 samples, 10 Hz |
| IMU | MPU-9250 style — 100 Hz |
| GPS | u-blox NEO-M8N — 10 Hz, ~0.5 m CEP |

### Sensors (Gazebo → ROS bridges, `config/gz_bridge.yaml`)

| ROS topic | Type | Direction |
|---|---|---|
| `/tf` | `tf2_msgs/TFMessage` | GZ → ROS (odom→base\_footprint) |
| `/cmd_vel` | `geometry_msgs/Twist` | ROS → GZ |
| `/odom` | `nav_msgs/Odometry` | GZ → ROS |
| `/joint_states` | `sensor_msgs/JointState` | GZ → ROS |
| `/imu` | `sensor_msgs/Imu` | GZ → ROS |
| `/scan` | `sensor_msgs/LaserScan` | GZ → ROS |
| `/fix` | `sensor_msgs/NavSatFix` | GZ → ROS |

### GPS Origin — Peckham, London SE15 6JG
```
latitude:  51.4777 °N
longitude: −0.0756 °W
elevation: 15.0 m
```
When the car is at (0, 0) in Gazebo, `/fix` reports ≈ 51.4777°N, −0.0756°W.

### TF tree
```
map
 └── odom                  (published by Gazebo OdometryPublisher plugin → /tf bridge)
      └── base_footprint   (ground-plane projection, Nav2 root link)
           └── base_link   (chassis centre, z = 0.175 m above ground)
                ├── rear_left_wheel / rear_right_wheel
                ├── front_left_steer → front_left_wheel
                ├── front_right_steer → front_right_wheel
                ├── imu_link
                ├── lidar_link
                └── gps_link
```

### Gazebo Plugins in URDF

| Plugin | Purpose |
|---|---|
| `JointStatePublisher` | Publishes all joint positions/velocities |
| `AckermannSteering` | Drives rear wheels + steers front wheels from `/cmd_vel` |
| `OdometryPublisher` | Ground-truth odometry + odom→base\_footprint TF |
| IMU sensor | 100 Hz IMU data |
| GPU Lidar | RPLidar A2 simulation |
| NavSat sensor | GPS simulation |

### Key files

```
ackermann_car_description/
├── urdf/ackermann_car.urdf.xacro    # Robot description (single source of truth)
├── config/outdoor_world.sdf         # Gazebo outdoor world (Peckham SE15 6JG origin)
├── config/gz_bridge.yaml            # ROS ↔ Gazebo topic bridges
├── config/ackermann_world.sdf       # (legacy, unused — replaced by outdoor_world.sdf)
├── launch/gazebo_sim.launch.py      # Main simulation launch
├── launch/robot_bringup.launch.py   # RViz-only (no Gazebo)
└── rviz/display.rviz                # Basic RViz config
```

### Timing in `gazebo_sim.launch.py`

| t (s) | Event |
|---|---|
| 0 | Gazebo starts + clock bridge + robot\_state\_publisher |
| 4 | Robot spawned into Gazebo |
| 7 | Sensor bridge (IMU, lidar, GPS, joint\_states, odom, TF) |
| 8 | RViz2 (if use\_rviz:=true) |

---

## Package 2 — `nav2_ackermann`

Nav2 stack tuned for the Ackermann car with 2D lidar.

### Architecture

```
/scan (lidar) ──────────────────────────────────┐
/odom (odometry) ────────────────────────────────┤
/tf   (odom→base_footprint) ─────────────────────┤
/clock ──────────────────────────────────────────┤
                                                  ▼
                              ┌─────────────────────────────┐
                              │  Localisation lifecycle      │
                              │  map_server → AMCL           │
                              └──────────────┬──────────────┘
                                             │ /map, /amcl_pose
                              ┌──────────────▼──────────────┐
                              │  Navigation lifecycle        │
                              │  SmacHybridA* planner        │
                              │  RegulatedPurePursuit ctrl   │
                              │  behavior_server             │
                              │  bt_navigator                │
                              └──────────────┬──────────────┘
                                             │
                                      /cmd_vel (Twist)
                                             │
                              ┌──────────────▼──────────────┐
                              │  Gazebo AckermannSteering    │
                              │  plugin → rear wheels        │
                              └─────────────────────────────┘
```

### Key design choices

| Decision | Value | Reason |
|---|---|---|
| Planner | `SmacPlannerHybrid` (Hybrid-A\*) | Only planner that respects Ackermann turning radius |
| Motion model | `REEDS_SHEPP` | Allows forward + reverse |
| Min turning radius | 0.50 m | From URDF: wheelbase/tan(max\_steer) |
| Controller | `RegulatedPurePursuitController` | Works with non-holonomic Ackermann |
| `use_rotate_to_heading` | `false` | Ackermann cannot spin in place |
| Recovery | `backup` + `drive_on_heading` | `spin` removed — incompatible with Ackermann |
| Localisation | AMCL + `DifferentialMotionModel` | Matches rear-wheel odometry source |

### Key files

```
nav2_ackermann/
├── config/nav2_params.yaml      # Full Nav2 stack configuration
├── config/slam_params.yaml      # SLAM Toolbox configuration
├── launch/slam.launch.py        # Step 1: build a map
├── launch/nav2.launch.py        # Step 2: autonomous navigation
├── rviz/nav2.rviz               # RViz with Map + costmaps + plans + Nav2Panel
└── maps/                        # Place saved maps here
```

---

## Package 3 — `f1_racing`

F1-inspired racing stack — car always tries to run at maximum speed.

### Algorithm overview

```
Track centreline waypoints (YAML)
         │
         ▼
┌─────────────────────────────┐
│  racing_line.py             │
│  Minimum-curvature          │  ← offline, runs once at startup
│  racing line optimisation   │
└──────────────┬──────────────┘
               │ racing line (N waypoints)
               ▼
┌─────────────────────────────┐
│  velocity_profiler.py       │
│                             │
│  Pass 1: v[i] = √(a_lat/κ) │  ← corner speed from lateral g-limit
│  Pass 2: forward accel →→   │  ← how fast can we reach each point?
│  Pass 3: backward braking ←←│  ← can we slow in time for the next corner?
└──────────────┬──────────────┘
               │ velocity profile v[i] per waypoint
               ▼
┌─────────────────────────────┐   /odom
│  racing_controller_node.py  │ ◄────────
│                             │
│  1. Find closest waypoint   │
│  2. Adaptive lookahead:     │
│     L = 0.4 + 0.5 × v      │
│  3. Pure Pursuit steering   │
│  4. Target v from profile   │
└──────────────┬──────────────┘
               │ /cmd_vel (Twist)
               ▼
        Gazebo AckermannSteering
```

### F1 velocity profile formula

```
v_corner(i) = min(v_max, √(a_lat_max / κ(i)))

where:
  κ(i)      = Menger curvature at waypoint i  (4·Area / |AB|·|BC|·|CA|)
  a_lat_max = 4.9 m/s²  (0.5 g — lateral grip limit)
  v_max     = 3.0 m/s   (Gazebo plugin limit)
```

### Vehicle limits (`config/racing_params.yaml`)

| Parameter | Value | Notes |
|---|---|---|
| `v_max` | 3.0 m/s | Must match Gazebo AckermannSteering `<max_velocity>` |
| `a_lat_max` | 4.9 m/s² | 0.5 g — increase carefully as trust builds |
| `a_accel` | 1.5 m/s² | Longitudinal acceleration |
| `a_brake` | 3.0 m/s² | Braking deceleration |
| `lookahead_base` | 0.40 m | Pure Pursuit base lookahead |
| `lookahead_speed_gain` | 0.50 s | Lookahead grows with speed |
| `throttle_gain` | 0.85 | Safety margin (1.0 = full F1 mode) |

### Key files

```
f1_racing/
├── f1_racing/
│   ├── velocity_profiler.py        # 3-pass speed profile (pure math, no ROS)
│   ├── racing_line.py              # Min-curvature optimiser (pure math, no ROS)
│   ├── racing_controller_node.py   # Real-time pure-pursuit control loop
│   ├── racing_line_node.py         # Loads track YAML, optimises, publishes /racing_line
│   └── lap_timer_node.py           # Lap detection + telemetry logging
├── config/
│   ├── racing_params.yaml          # All tunable parameters
│   └── example_track.yaml          # Example track waypoints
└── launch/
    └── racing.launch.py
```

### RViz visualisation topics

| Topic | Display | Meaning |
|---|---|---|
| `/racing_line` | Yellow path | Optimised racing line |
| `/centre_line` | White path | Original centreline (comparison) |
| `/racing/markers` (speed\_profile ns) | Colour cylinders | Blue=slow corner, Red=full speed |
| `/racing/markers` (carrot ns) | Green sphere | Current lookahead target |
| `/racing/current_speed` | Float32 | Live speed (m/s) |
| `/racing/lap_time` | Float32 | Last lap time (s) |

---

## Package 4 — `gps_util`

GPS features: convert WGS84 lat/lon to local ENU (matching Gazebo spherical_coordinates), publish pose from GPS, and record waypoints in GPS coordinates.

### Components

| Component | Purpose |
|-----------|--------|
| `llh_to_enu` / `enu_to_llh` | WGS84 ↔ local ENU conversion (same origin as outdoor_world.sdf) |
| `gps_pose_publisher_node` | Subscribes to `/fix`, publishes `PoseStamped` on `/gps_pose` (frame_id = map) |
| `gps_waypoint_recorder_node` | Service `record_waypoint` appends current GPS to list; optional auto-save to YAML |

### Topics and services

| Topic / Service | Type | Description |
|-----------------|------|-------------|
| `/fix` (sub) | `sensor_msgs/NavSatFix` | GPS fix from bridge |
| `/gps_pose` (pub) | `geometry_msgs/PoseStamped` | Robot pose in map frame from GPS |
| `/record_waypoint` (srv) | `std_srvs/Trigger` | Record current lat/lon/alt to list and optionally save |

### Config

- `config/gps_origin.yaml` — origin (latitude_deg, longitude_deg, elevation). Default: Peckham SE15 6JG.

### Usage

```bash
# With simulation (after Gazebo + bridge are running): publish /gps_pose from /fix
ros2 launch gps_util gps_util.launch.py

# Include waypoint recorder (save waypoints when you call the service)
ros2 launch gps_util gps_util.launch.py record:=true
ros2 service call /record_waypoint std_srvs/srv/Trigger {}
```

Recorded waypoint YAML format (when `output_file` is set): `waypoints_gps` list of `{latitude, longitude, altitude}` plus `origin` for ENU conversion.

---

## Package 5 — `vehicle_velocity`

Speed and velocity from **wheel encoder** (or `/joint_states`) and **6-axis IMU** fusion. Used by the racing controller for `_current_v` when `use_vehicle_velocity_estimator` is true.

### Encoder constants (for real hardware)

| Quantity | Value | Notes |
|----------|--------|------|
| Ticks per motor shaft revolution | 12 | You can update this in config when you have the exact value |
| Motor shaft revs per rear wheel rev | 8 | Gear ratio: 8 shaft revs → 1 wheel rev |
| **Ticks per wheel revolution** | **96** | 12 × 8 |
| Wheel radius | 0.05 m | From URDF |

**RPM and linear speed from ticks:**

- Wheel RPM = (ticks_per_second / 96) × 60  
- Linear speed (m/s) = (ticks_per_second / 96) × (2π × wheel_radius)

So **yes — with 12 ticks/shaft and 8 shaft revs/wheel rev you have enough information to compute rear wheel RPM and linear speed** from tick rate.

### In simulation

The node uses `/joint_states` (rear wheel angular velocity in rad/s) instead of raw ticks. Linear speed = `wheel_radius × omega_avg`; rear wheel RPM = `|omega_avg| × 60 / (2π)`.

### IMU fusion

6-axis IMU (linear acceleration + angular velocity) is fused with wheel speed via a complementary filter: wheel is primary (no drift), IMU improves short-term response. Tune `imu_blend` in `config/velocity_estimator.yaml` (e.g. 0.05–0.15).

### Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/joint_states` (sub) | `sensor_msgs/JointState` | Rear wheel velocities (sim or real) |
| `/imu` (sub) | `sensor_msgs/Imu` | 6-axis IMU |
| `/vehicle/speed` (pub) | `std_msgs/Float32` | Fused speed (m/s) — used by racing controller |
| `/vehicle/velocity_estimate` (pub) | `geometry_msgs/TwistStamped` | Same speed in Twist form |
| `/vehicle/rear_wheel_rpm` (pub) | `std_msgs/Float32` | Rear wheel RPM (average of L/R) |

### Config

- `config/velocity_estimator.yaml` — wheel_radius, encoder constants, joint names, `use_imu_fusion`, `imu_blend`.

The racing launch starts the velocity estimator at t=9 s; the racing controller subscribes to `/vehicle/speed` when `use_vehicle_velocity_estimator: true` in `racing_params.yaml`.

---

## Build

```bash
cd /home/akr/nav2_ws
source /opt/ros/humble/setup.bash

# Build all packages
colcon build --symlink-install

# Source the workspace
source install/setup.bash
```

To rebuild a single package:
```bash
colcon build --packages-select f1_racing --symlink-install
```

---

## Launch Recipes

### 1. RViz only (no Gazebo, quick model check)

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch ackermann_car_description robot_bringup.launch.py
```

Expected: RViz opens, robot model visible, joint sliders work.

---

### 2. Gazebo simulation only

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch ackermann_car_description gazebo_sim.launch.py
```

Options:
```bash
ros2 launch ackermann_car_description gazebo_sim.launch.py use_rviz:=false
```

Expected: Gazebo outdoor world loads, car spawns at origin, RViz shows robot model + lidar scan.

**Quick drive test:**
```bash
# In a second terminal
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/cmd_vel
```

---

### 3. SLAM — build a map of the environment

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch nav2_ackermann slam.launch.py
```

Drive the car around the outdoor world with teleop to build the map. When satisfied:
```bash
# In a second terminal
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/nav2_ws/src/nav2_ackermann/maps/outdoor_map
```
This writes `outdoor_map.pgm` + `outdoor_map.yaml`.

**Timing:** SLAM node starts at t=10 s, RViz at t=12 s.

---

### 4. Nav2 autonomous navigation (requires a saved map)

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch nav2_ackermann nav2.launch.py \
    map:=/home/akr/nav2_ws/src/nav2_ackermann/maps/outdoor_map.yaml
```

In RViz:
1. Use **"2D Pose Estimate"** to set the initial AMCL guess (click where the car actually is on the map).
2. Use the **Nav2 Panel → "Nav2 Goal"** button or the **"Nav2 Goal"** toolbar tool to send a goal.

**Timing:** localisation stack starts at t=10 s, nav stack at t=12 s, RViz at t=13 s.

---

### 5. F1 racing — maximum speed racing

#### With the built-in oval demo (no map needed):
```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch f1_racing racing.launch.py
```

#### With a custom track YAML:
```bash
ros2 launch f1_racing racing.launch.py \
    track_file:=/home/akr/nav2_ws/src/f1_racing/config/example_track.yaml
```

#### Full throttle (remove safety margin):
```bash
ros2 launch f1_racing racing.launch.py throttle_gain:=1.0
```

#### Without racing line optimisation (faster startup):
```bash
ros2 launch f1_racing racing.launch.py optimise:=false
```

**Timing:** racing\_line\_node at t=10 s, controller + lap\_timer at t=11 s, RViz at t=12 s.

---

### 6. GPS pose and waypoint recording

Run **after** Gazebo and the sensor bridge are up (e.g. after `gazebo_sim.launch.py` or as part of racing/Nav2).

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
ros2 launch gps_util gps_util.launch.py
```

This starts the GPS pose publisher: `/fix` → `/gps_pose` (PoseStamped in `map` frame). Add the Pose display in RViz (topic `/gps_pose`) to see the GPS-derived position.

To record waypoints in GPS coordinates (e.g. for defining a real-world track):

```bash
ros2 launch gps_util gps_util.launch.py record:=true
# Drive to a waypoint, then:
ros2 service call /record_waypoint std_srvs/srv/Trigger {}
```

Set parameter `output_file` for the recorder to save the list to a YAML file.

---

## Testing & Diagnostics

### Check that all topics are alive

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash

# After launching gazebo_sim:
ros2 topic list
ros2 topic hz /scan          # expect ~10 Hz
ros2 topic hz /imu           # expect ~100 Hz
ros2 topic hz /odom          # expect ~50 Hz
ros2 topic hz /joint_states  # expect ~50 Hz
ros2 topic hz /fix           # expect ~10 Hz
ros2 topic hz /clock         # expect ~1000 Hz
ros2 topic hz /tf            # expect ~50 Hz
```

### Check TF tree

```bash
ros2 run tf2_tools view_frames
# Opens frames.pdf — verify: map → odom → base_footprint → base_link → ...
```

Or live:
```bash
ros2 run tf2_ros tf2_echo odom base_footprint
```

### Check the velocity profile (F1 mode)

```bash
# After launching racing.launch.py:
ros2 topic echo /racing/current_speed   # live speed m/s
ros2 topic echo /racing/lap_time        # seconds per lap
ros2 topic list | grep racing           # all racing topics
```

### Inspect the racing line

```bash
ros2 topic echo /racing_line --no-arr | head -30
ros2 topic echo /centre_line --no-arr | head -30
```

### Manually publish a cmd_vel to test the drive

```bash
# Drive forward at 0.5 m/s:
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.5}, angular: {z: 0.0}}' --once

# Turn left:
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist \
    '{linear: {x: 0.3}, angular: {z: 0.5}}' --once

# Stop:
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist '{}' --once
```

### Check Gazebo joint state bridge

```bash
ros2 topic echo /joint_states
# Expect: rear_left_wheel_joint, rear_right_wheel_joint,
#         front_left_steer_joint, front_right_steer_joint, etc.
```

### Kill a stale launch cleanly

```bash
# If a previous run left orphaned nodes:
pkill -f "ign gazebo"
pkill -f "robot_state_publisher"
pkill -f "parameter_bridge"
pkill -f "racing_controller"
```

---

## Tuning Guide

### Make the car faster in F1 mode

Edit `src/f1_racing/config/racing_params.yaml`:

```yaml
racing_controller:
  ros__parameters:
    a_lat_max:    7.0     # increase grip limit (0.5g → 0.7g)
    throttle_gain: 1.0   # remove safety margin
```

Rebuild is not needed with `--symlink-install` — just relaunch.

### Make Nav2 plan smoother paths

Edit `src/nav2_ackermann/config/nav2_params.yaml`, under `GridBased:`:
```yaml
minimum_turning_radius: 0.50   # increase to force wider arcs
non_straight_penalty:   1.1    # decrease to allow more curves
```

### Change GPS origin

Edit `src/ackermann_car_description/config/outdoor_world.sdf`:
```xml
<spherical_coordinates>
  <latitude_deg>YOUR_LAT</latitude_deg>
  <longitude_deg>YOUR_LON</longitude_deg>
  <elevation>YOUR_ALT</elevation>
</spherical_coordinates>
```
Current origin: **Peckham, London SE15 6JG** (51.4777°N, −0.0756°W, 15 m).

### Define a custom racing track

Create a YAML file with `[x, y]` waypoints in the `map` frame:
```yaml
waypoints:
  - [0.0, 0.0]
  - [5.0, 1.0]
  - [10.0, 0.0]
  - [10.0, -5.0]
  - [5.0, -6.0]
  - [0.0, -5.0]
  - [0.0, 0.0]
```
Then:
```bash
ros2 launch f1_racing racing.launch.py track_file:=/path/to/track.yaml
```

To record the current car position as a waypoint:
```bash
ros2 topic echo /odom --once | grep "position"
```

---

## Context for Future Sessions

### Packages and their roles

| Package | Role |
|---|---|
| `ackermann_car_description` | URDF, Gazebo world, sensor plugins, topic bridges |
| `nav2_ackermann` | SLAM (mapping) + Nav2 (goal-based navigation) |
| `f1_racing` | Maximum-speed racing with velocity profiling |

### Architecture summary

- **Drive model:** Rear-wheel differential drive (both rear wheels driven by one motor through a differential) + front Ackermann steering. The Ignition `AckermannSteering` plugin models this correctly — it drives `rear_left_wheel_joint` and `rear_right_wheel_joint` and steers `front_left_steer_joint` and `front_right_steer_joint`.
- **`/cmd_vel`** is the single control interface. All three stacks (teleop, Nav2, f1\_racing) publish to it.
- **`use_sim_time: True`** is set on all nodes. The `/clock` bridge must start before any other node.
- **`base_footprint`** is the Nav2 root link (no inertia). `base_link` is 0.175 m above ground.
- **Non-holonomic:** The car cannot strafe or rotate in place. All planners and controllers must respect the 0.49 m minimum turning radius.

### Known issues / notes

- If the robot wheels dip below ground: the spawn z-offset in `gazebo_sim.launch.py` is `0.001` m — this is intentional (`base_footprint` touches ground, `base_link` is lifted by `chassis_z = 0.175 m`).
- If `/clock` is stuck at 0.0: Gazebo may have started paused. The `-r` flag in `gz_args` forces it to start running.
- If RViz shows "No transform": wait for all bridges to start (t=8 s), then re-check.
- The `spin` recovery behaviour is disabled — Ackermann cars cannot rotate in place.
- `teleop_twist_keyboard` may need `--remap cmd_vel:=/cmd_vel` if running in a custom namespace.
