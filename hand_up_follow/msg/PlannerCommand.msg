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

# Command generation time. frame_id names the body frame in which vx/vy/wz
# are expressed (base_link by default).
std_msgs/Header header
string backend
uint64 goal_generation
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
