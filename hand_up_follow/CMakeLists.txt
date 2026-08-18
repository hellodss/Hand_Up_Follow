cmake_minimum_required(VERSION 3.0.2)
project(hand_up_follow)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  geometry_msgs
  message_filters
  message_generation
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  tf2_ros
  tf2_geometry_msgs
  std_srvs
  yolo_msgs
)

add_message_files(FILES
  ActionStatus.msg
  FollowCommand.msg
  FollowStatus.msg
  PlannerCommand.msg
  PlannerGoal.msg
  PlannerStatus.msg
  RangeState.msg
  ReidCandidate.msg
  ReidResult.msg
  SafetyState.msg
  SelectedTarget.msg
  TaskState.msg
  TaskTarget.msg
  TargetSession.msg
  TargetObservation.msg
  TrackedTarget.msg
  UwbState.msg
)

add_service_files(FILES
  CancelTask.srv
  CompleteTask.srv
  ReleaseTargetSession.srv
  StartTask.srv
)

generate_messages(DEPENDENCIES geometry_msgs std_msgs)

catkin_package(CATKIN_DEPENDS
  cv_bridge
  geometry_msgs
  message_filters
  message_runtime
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf2_ros
  tf2_geometry_msgs
  yolo_msgs
)

catkin_install_python(PROGRAMS
  scripts/action_executor_node.py
  scripts/follow_controller_node.py
  scripts/follow_decision_node.py
  scripts/planner_router_node.py
  scripts/tracking_goal_manager_node.py
  scripts/follow_status_node.py
  scripts/behavior_manager_node.py
  scripts/range_sensor_node.py
  scripts/reid_backend_node.py
  scripts/target_localization_node.py
  scripts/target_session_manager_node.py
  scripts/target_tracker_node.py
  scripts/task_manager_node.py
  scripts/uwb_node.py
  scripts/uwb_target_adapter_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config models docs
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(FILES
  LICENSE
  README.md
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest(test/visual_range_policy.test)
  add_rostest(test/uwb_primary_policy.test)
  add_rostest(test/behavior_modes_safety.test)
  add_rostest(test/action_executor.test)
  add_rostest(test/controller_safety_race.test)
  add_rostest(test/action_task_integration.test)
  add_rostest(test/target_session_gesture.test)
  add_rostest(test/target_lock_pipeline.test)
  add_rostest(test/reid_reacquisition.test)
  add_rostest(test/reid_backend.test)
  add_rostest(test/planner_router.test)
  add_rostest(test/planner_router_goal_bound.test)
  add_rostest(test/tracking_goal_manager.test)
  add_rostest(test/tracking_goal_manager_frozen_clock.test)
endif()
