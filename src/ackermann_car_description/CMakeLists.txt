cmake_minimum_required(VERSION 3.8)
project(ackermann_car_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  urdf
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/tf_frame_remap.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
