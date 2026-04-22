cmake_minimum_required(VERSION 3.8)
project(space_rover_v2)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/mars_teleop.py
  scripts/auto_map_saver.py
  scripts/odom_to_tf.py
  scripts/bug2_navigator.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  urdf
  worlds
  config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
