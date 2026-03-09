cmake_minimum_required(VERSION 3.8)
project(nav2_ackermann)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
