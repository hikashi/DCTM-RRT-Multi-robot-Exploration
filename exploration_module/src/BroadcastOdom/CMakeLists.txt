cmake_minimum_required(VERSION 2.8.3)
project(odom-broadcast)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  nav_msgs
  roscpp
  rospy
  std_msgs
  tf
  visualization_msgs
)

catkin_package()
