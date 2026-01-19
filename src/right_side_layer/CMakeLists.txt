cmake_minimum_required(VERSION 3.0.2)
project(right_side_layer)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  costmap_2d
  pluginlib
  geometry_msgs
  actionlib_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  move_base_msgs
  visualization_msgs 
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES right_side_layer
  CATKIN_DEPENDS roscpp costmap_2d pluginlib geometry_msgs actionlib_msgs move_base_msgs tf2 tf2_ros tf2_geometry_msgs visualization_msgs
)


include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(right_side_layer
  src/right_side_layer.cpp
)

target_link_libraries(right_side_layer
  ${catkin_LIBRARIES}
)

install(TARGETS right_side_layer
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(FILES right_side_layer_plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)


