cmake_minimum_required(VERSION 3.0.2)
project(go2_follow)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  geometry_msgs
  message_generation
  rospy
  sensor_msgs
  std_msgs
  tf2_ros
  yolo_msgs
)

add_message_files(FILES
  FollowCommand.msg
  RangeState.msg
  TargetObservation.msg
  UwbState.msg
)

generate_messages(DEPENDENCIES std_msgs)

catkin_package(CATKIN_DEPENDS
  cv_bridge
  geometry_msgs
  message_runtime
  rospy
  sensor_msgs
  std_msgs
  tf2_ros
  yolo_msgs
)

catkin_install_python(PROGRAMS
  scripts/follow_controller_node.py
  scripts/follow_decision_node.py
  scripts/range_sensor_node.py
  scripts/target_localization_node.py
  scripts/target_tracker_node.py
  scripts/uwb_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
