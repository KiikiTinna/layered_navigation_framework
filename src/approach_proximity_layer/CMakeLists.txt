cmake_minimum_required(VERSION 3.0.2)
project(approach_proximity_layer)

## Compile as C++11, supported in ROS Kinetic and newer
add_compile_options(-std=c++11)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  costmap_2d
  pluginlib
  roscpp
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES approach_proximity_layer
  CATKIN_DEPENDS costmap_2d pluginlib roscpp geometry_msgs tf2 tf2_ros tf2_geometry_msgs
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## Declare a C++ library
add_library(approach_proximity_layer
  src/approach_ring_layer.cpp
 )


## Specify libraries to link a library or executable target against
target_link_libraries(approach_proximity_layer
  ${catkin_LIBRARIES}
)

target_include_directories(approach_proximity_layer PUBLIC
  ${catkin_INCLUDE_DIRS}
)

#############
## Install ##
#############

## Mark libraries for installation
## See http://docs.ros.org/melodic/api/catkin/html/howto/format1/building_libraries.html
install(TARGETS approach_proximity_layer
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

## Mark cpp header files for installation

# Install include headers
install(DIRECTORY include/approach_proximity_layer
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
## Mark other files for installation (e.g. launch and bag files, etc.)
install(FILES approach_proximity_layer_plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)


