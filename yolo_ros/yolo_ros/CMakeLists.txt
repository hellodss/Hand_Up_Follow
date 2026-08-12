cmake_minimum_required(VERSION 3.0.2)
project(yolo_ros)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  geometry_msgs
  message_filters
  rospy
  sensor_msgs
  std_srvs
  tf2_ros
  visualization_msgs
  yolo_msgs
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS
  cv_bridge
  geometry_msgs
  message_filters
  rospy
  sensor_msgs
  std_srvs
  tf2_ros
  visualization_msgs
  yolo_msgs
)

catkin_install_python(PROGRAMS
  scripts/yolo_node
  scripts/tracking_node
  scripts/detect_3d_node
  scripts/debug_node
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
