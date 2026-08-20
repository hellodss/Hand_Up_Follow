cmake_minimum_required(VERSION 3.0.2)
project(hand_up_follow_scan_adapter)

find_package(catkin REQUIRED COMPONENTS
  diagnostic_msgs
  geometry_msgs
  hand_up_follow
  message_generation
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  tf2_ros
)

add_message_files(FILES
  ScanGoal.msg
  ScanPlannerStatus.msg
  ScanTrajectory.msg
)

generate_messages(DEPENDENCIES
  geometry_msgs
  hand_up_follow
  std_msgs
)

catkin_package(CATKIN_DEPENDS
  diagnostic_msgs
  geometry_msgs
  hand_up_follow
  message_runtime
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  tf2_ros
)

catkin_install_python(PROGRAMS
  scripts/scan_authority_bridge_node.py
  scripts/scan_goal_bridge_node.py
  scripts/scan_shadow_demo_inputs_node.py
  scripts/scan_shadow_monitor_node.py
  scripts/scan_trajectory_observer_node.py
  scripts/scan_trajectory_tracker_node.py
  test/scan_candidate_overlay_smoke_test.py
  test/scan_overlay_smoke_test.py
  tools/scan_candidate_overlay.py
  tools/scan_overlay.py
  tools/scan_unified_workspace.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config docs launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES
  LICENSE
  README.md
  THIRD_PARTY_NOTICES.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY dependencies LICENSES patches
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

# Explicit opt-in acceptance harness. It is installed for operators but is
# deliberately not registered with CTest because the SCAN overlays are optional.
install(FILES
  test/scan_candidate_overlay_smoke.test
  test/scan_overlay_smoke.test
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/test
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest(test/scan_goal_bridge.test)
  add_rostest(test/scan_overlay_contract.test)
  add_rostest(test/scan_shadow_isolation.test)
  add_rostest(test/scan_trajectory_observer.test)
  add_rostest(test/scan_candidate_protocol.test)
  add_rostest(test/scan_candidate_isolation.test)
endif()
