cmake_minimum_required(VERSION 3.0.2)
project(localizacao_husky_robotica)

find_package(catkin REQUIRED COMPONENTS
  rospy
  nav_msgs
  sensor_msgs
  geometry_msgs
  tf
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

catkin_install_python(PROGRAMS
  src/gps_to_odom.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
