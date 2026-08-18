# Explicitly token-bound trajectory emitted by the patched SCAN planner.
# Header.stamp is the trajectory start time and frame_id is the fixed planning
# frame (odom). Header.seq is not an ordering or authority field.
std_msgs/Header header

# Random non-zero process epoch chosen by SCAN and a strictly increasing
# trajectory sequence within it.
uint64 planner_epoch
uint64 trajectory_sequence
int64 native_trajectory_id

# Exact ScanGoal envelope and nested PlannerGoal authority accepted to produce
# this trajectory. No adapter is allowed to infer or rewrite these fields.
uint64 adapter_epoch
uint64 scan_goal_sequence
uint64 manager_epoch
uint32 goal_revision
uint64 bound_goal_sequence
uint64 goal_generation

bool valid
int32 order
# Must match the duration derived from knots within the tracker tolerance.
duration duration
float64[] knots
geometry_msgs/Point[] control_points
float64[] yaw_points
float64 yaw_dt
string detail
