# Maps

Place saved maps here after running the SLAM launch.

## How to save a map

1. Launch SLAM and drive the car to build the map:
   ```bash
   ros2 launch nav2_ackermann slam.launch.py
   ```

2. In a second terminal, save the map:
   ```bash
   ros2 run nav2_map_server map_saver_cli -f ~/nav2_ws/src/nav2_ackermann/maps/outdoor_map
   ```
   This produces `outdoor_map.pgm` and `outdoor_map.yaml`.

3. Launch autonomous navigation with the saved map:
   ```bash
   ros2 launch nav2_ackermann nav2.launch.py \
       map:=$(ros2 pkg prefix nav2_ackermann)/share/nav2_ackermann/maps/outdoor_map.yaml
   ```

   Or use the full absolute path directly:
   ```bash
   ros2 launch nav2_ackermann nav2.launch.py \
       map:=/home/<user>/nav2_ws/src/nav2_ackermann/maps/outdoor_map.yaml
   ```
