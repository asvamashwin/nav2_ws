cmake_minimum_required(VERSION 3.8)
project(f1_racing)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)

# Install the f1_racing Python library (velocity_profiler, racing_line, etc.)
ament_python_install_package(${PROJECT_NAME})

# Install node executables
install(
  PROGRAMS
    f1_racing/racing_controller_node.py
    f1_racing/racing_line_node.py
    f1_racing/lap_timer_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# Install config, launch
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
