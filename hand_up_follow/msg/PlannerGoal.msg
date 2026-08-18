# Planner-facing moving-target goal expressed in a continuous fixed frame.
# A consumer must bind authority using manager_epoch + goal_generation and
# order heartbeats using sequence; Header.seq is not an authority counter.
uint8 STATE_INVALID=0
uint8 STATE_ACTIVE=1

uint8 MODE_IDLE=0
uint8 MODE_FOLLOW=1
uint8 MODE_APPROACH=2
uint8 MODE_HOLD=3
uint8 MODE_ACTION=4

uint8 TARGET_NONE=0
uint8 TARGET_TRACKED=1
uint8 TARGET_COASTING=2

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_VISUAL_RANGE=1
uint8 SOURCE_UWB=2

# For valid goals, stamp is the target measurement time and frame_id is the
# planning frame (odom by default). Invalid heartbeats use the current ROS
# time but keep the configured planning frame.
std_msgs/Header header

# Original behavior-authority and sensor-measurement headers. They are kept
# separate so receipt/selection time cannot be mistaken for measurement time.
std_msgs/Header selection_header
std_msgs/Header target_header

uint64 manager_epoch
uint32 revision
uint64 sequence
uint64 goal_generation
uint8 state
bool valid

string policy
uint8 mode
uint8 target_state
uint8 target_source
uint32 target_track_id
uint32 task_id
uint32 task_revision

# Both poses are in header.frame_id at header.stamp.
geometry_msgs/Pose target_pose
geometry_msgs/Pose goal_pose
float32 standoff_distance
float32 target_distance
float32 position_variance
float32 target_confidence
bool goal_reached
string detail
