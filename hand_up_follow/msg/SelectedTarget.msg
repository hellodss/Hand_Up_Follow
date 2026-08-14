uint8 MODE_IDLE=0
uint8 MODE_FOLLOW=1
uint8 MODE_APPROACH=2
uint8 MODE_HOLD=3
uint8 MODE_ACTION=4

std_msgs/Header header
string policy
uint32 task_id
uint32 task_revision
uint8 mode
TrackedTarget target
