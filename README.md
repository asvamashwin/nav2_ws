# nav2_ws

ROS2 workspace containing the Ackermann car description package (xacro, launch, Gazebo sim).

## Build

From the workspace root:

```bash
cd /home/akr/nav2_ws
source /opt/ros/<distro>/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Replace `<distro>` with your ROS2 distribution (e.g. `jade`, `iron`, `humble`).

## Run

### Visualization only (no Gazebo)

```bash
ros2 launch ackermann_car_description robot_bringup.launch.py
```

- Uses `robot_state_publisher`, optional `joint_state_publisher_gui`, and RViz.
- Options: `use_gui:=false` for headless, `use_rviz:=false` to skip RViz.

### Gazebo simulation

```bash
ros2 launch ackermann_car_description gazebo_sim.launch.py
```

- Starts Gazebo (empty world), spawns the Ackermann car from the same xacro, and runs `ros_gz_bridge` for `/imu` and `/scan`.
- Requires `ros_gz_sim`, `ros_gz_bridge`, and `ros_gz_sensor_plugins` installed.
- If the Gazebo plugin library names differ on your distro (e.g. `gz-sim7` vs `gz-sim8`), edit `urdf/ackermann_car.urdf.xacro` and adjust the `<plugin filename="...">` values.

## Package: ackermann_car_description

- **urdf/ackermann_car.urdf.xacro** – Single source of truth for dimensions and mass; macros for wheel, steerable_wheel, imu_box, lidar_mount; base 0.4×0.25×0.15 m, 5 kg; Ackermann steering (rear fixed, front steerable); IMU and RPLidar A2 on top; Gazebo plugins for joint state, IMU, and GPU lidar.
- **launch/robot_bringup.launch.py** – RViz + robot_state_publisher + optional joint_state_publisher_gui.
- **launch/gazebo_sim.launch.py** – Gazebo, spawn, robot_state_publisher, robot_description publisher, bridge.
- **config/**, **rviz/**, **meshes/** – Config, RViz display, and placeholder meshes (extensible later).

## Dependencies

- ROS2 (ament_cmake, xacro, robot_state_publisher, joint_state_publisher, joint_state_publisher_gui, rviz2, ament_index_python, launch, launch_ros, rclpy, std_msgs)
- For sim: ros_gz_sim, ros_gz_bridge, ros_gz_sensor_plugins
