cmake_minimum_required(VERSION 3.0.2)
project(robotics2026_pathfinding_project)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  message_generation
)

add_service_files(
  FILES
  Objective.srv
  MoveRequest.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS rospy std_msgs geometry_msgs nav_msgs sensor_msgs message_runtime
)

catkin_install_python(PROGRAMS
  robot_movement.py
  set_objective.py
  project_main.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
