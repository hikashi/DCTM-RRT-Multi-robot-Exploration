cmake_minimum_required(VERSION 2.8.3)
project(relative_transform)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  tf
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(relative_transform src/relative_transform.cpp)

target_link_libraries(relative_transform
  ${catkin_LIBRARIES}
)
