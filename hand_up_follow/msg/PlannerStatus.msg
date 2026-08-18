uint8 STATE_WAITING=0
uint8 STATE_ACTIVE=1
uint8 STATE_STOPPED=2
uint8 STATE_STALE=3
uint8 STATE_REJECTED=4

uint8 AUTHORITY_BOOTSTRAP=0
uint8 AUTHORITY_GOAL_BOUND=1

std_msgs/Header header
string active_backend
string shadow_backend
string selected_backend
uint64 expected_goal_generation
uint64 accepted_goal_generation
uint8 state
bool active
bool command_fresh
bool command_valid
float32 command_age
float32 source_age
string detail

# Dynamic authority and replay-order evidence. Bootstrap direct_p keeps all
# identifiers at zero, reports AUTHORITY_BOOTSTRAP, and is authority_ready.
uint8 authority_mode
bool authority_ready
bool goal_fresh
float32 goal_age
uint64 expected_manager_epoch
uint32 expected_goal_revision
uint64 expected_goal_sequence
uint64 accepted_manager_epoch
uint32 accepted_goal_revision
uint64 accepted_goal_sequence
uint64 accepted_backend_epoch
uint64 accepted_command_sequence
uint64 accepted_trajectory_sequence
