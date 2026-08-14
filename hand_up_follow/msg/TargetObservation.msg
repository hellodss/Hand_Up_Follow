uint8 TARGET_NONE=0
uint8 TARGET_TRACKED=1
uint8 TARGET_COASTING=2

std_msgs/Header header
uint32 track_id
uint8 state
float32 bearing
float32 confidence
float32 center_x
float32 box_height
