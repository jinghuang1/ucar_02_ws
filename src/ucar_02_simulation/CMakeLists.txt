cmake_minimum_required(VERSION 3.0.2)
project(ucar_02_simulation)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  gazebo_ros
)

catkin_package(
  CATKIN_DEPENDS roscpp rospy std_msgs gazebo_ros
)

include_directories(${catkin_INCLUDE_DIRS})

install(DIRECTORY worlds launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)