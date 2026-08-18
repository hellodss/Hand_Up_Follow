# Backend-local velocity proposal. The planner router is the only component
# allowed to translate this message into the public FollowCommand contract.
uint8 MODE_IDLE=0
uint8 MODE_FOLLOW=1
uint8 MODE_APPROACH=2
uint8 MODE_HOLD=3
uint8 MODE_ACTION=4

uint8 TARGET_NONE=0
uint8 TARGET_TRACKED=1
uint8 TARGET_COASTING=2

# Bootstrap commands preserve the original direct_p contract: every
# authority/order field below, including goal_generation, is zero. A
# goal-bound backend must fill every authority/order field with a non-zero
# value and bind it to the currently authorized PlannerGoal.
uint8 AUTHORITY_BOOTSTRAP=0
uint8 AUTHORITY_GOAL_BOUND=1

# Command generation time. frame_id names the body frame in which vx/vy/wz
# are expressed (base_link by default).
std_msgs/Header header
string backend
uint64 goal_generation
uint8 authority_mode
uint64 manager_epoch
uint32 goal_revision
uint64 bound_goal_sequence
uint64 backend_epoch
uint64 command_sequence
uint64 trajectory_sequence
bool valid
uint8 mode
bool has_target
uint8 target_state
float32 vx
float32 vy
float32 wz
float32 target_cx
float32 target_h
string detail
