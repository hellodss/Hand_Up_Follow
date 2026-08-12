# Decision state and desired visual-following velocity.
uint8 MODE_FOLLOW=0
uint8 MODE_APPROACH=1
uint8 MODE_HOLD=2

uint8 TARGET_NONE=0
uint8 TARGET_TRACKED=1
uint8 TARGET_COASTING=2

uint8 mode
bool has_target
uint8 target_state
float32 vx
float32 wz
float32 target_cx
float32 target_h
