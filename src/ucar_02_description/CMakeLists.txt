cmake_minimum_required(VERSION 3.0.2)
project(ucar_02_description)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  urdf
  xacro
)

catkin_package(
  CATKIN_DEPENDS roscpp rospy std_msgs sensor_msgs geometry_msgs urdf xacro
)

include_directories(${catkin_INCLUDE_DIRS})

install(DIRECTORY urdf launch meshes
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)