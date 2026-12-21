cmake_minimum_required(VERSION 3.0.2)
project(ros_multibot)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  tf
  visualization_msgs
)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS})
