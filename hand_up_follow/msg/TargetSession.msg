uint8 STATE_IDLE=0
uint8 STATE_LOCK_PENDING=1
uint8 STATE_LOCKED=2
uint8 STATE_UNLOCK_PENDING=3
uint8 STATE_COASTING=4
uint8 STATE_RELEASED=5
uint8 STATE_REIDENTIFYING=6

uint8 GESTURE_NONE=0
uint8 GESTURE_LEFT_ONLY=1
uint8 GESTURE_RIGHT_ONLY=2
uint8 GESTURE_BOTH=3
uint8 GESTURE_AMBIGUOUS=4

# Authority heartbeat. revision changes only when the authoritative state changes.
std_msgs/Header header
# Header of the most recent accepted tracking message.
std_msgs/Header detection_header
# Random non-zero authority-process generation; changes after every restart.
uint64 manager_epoch
uint32 revision
uint32 session_id
bool active
uint8 state
string state_name
# ByteTrack IDs are opaque and valid only for the current tracker process.
string tracker_id
string candidate_tracker_id
bool detection_present
bool pose_valid
uint8 gesture
float32 gesture_confidence
uint32 gesture_frames
float32 gesture_duration
float32 session_duration

# Re-identification diagnostics.  These fields never grant motion authority.
uint64 reid_epoch
uint32 reid_gallery_revision
string reid_model_fingerprint
bool reid_gallery_ready
string reid_candidate_tracker_id
float32 reid_candidate_similarity
float32 reid_candidate_margin
uint32 reid_candidate_frames
string detail
