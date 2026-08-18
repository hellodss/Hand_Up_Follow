# Ordered liveness and execution acknowledgement from the patched SCAN
# planner. A status heartbeat grants no motion authority by itself.
uint8 STATE_WAITING=0
uint8 STATE_PLANNING=1
uint8 STATE_ACTIVE=2
uint8 STATE_STOPPED=3
uint8 STATE_ERROR=4

# Status generation time and fixed planning frame (odom).
std_msgs/Header header

# Random non-zero planner process epoch and strictly increasing heartbeat
# sequence. A restarted planner must choose a new epoch.
uint64 planner_epoch
uint64 sequence

# Exact accepted ScanGoal envelope and PlannerGoal authority. CANCEL and
# CANCEL_ALL acknowledgements retain adapter_epoch + scan_goal_sequence while
# clearing manager_epoch, goal_revision, bound_goal_sequence and
# goal_generation. The tracker reads authority only when valid + goal_active.
uint64 adapter_epoch
uint64 scan_goal_sequence
uint64 manager_epoch
uint32 goal_revision
uint64 bound_goal_sequence
uint64 goal_generation

# The active trajectory sequence in planner_epoch, or zero when none exists.
uint64 trajectory_sequence
int64 native_trajectory_id
uint8 state
bool valid
bool goal_active
bool trajectory_active
bool odom_fresh
bool sensor_fresh
string detail
