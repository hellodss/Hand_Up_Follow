uint8 STATE_NONE=0
uint8 STATE_TRACKED=1
uint8 STATE_COASTING=2

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_VISUAL_RANGE=1
uint8 SOURCE_UWB=2

std_msgs/Header header
uint32 track_id
geometry_msgs/Pose pose
uint8 state
uint8 source
bool valid
float32 confidence
float32 position_variance
