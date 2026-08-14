# Publication envelope from the ReID backend.
std_msgs/Header header
# Exact accepted detection frame from which candidates were extracted.
std_msgs/Header detection_header

# Random non-zero backend-process generation; changes after every restart.
uint64 reid_epoch
# Authority identity copied from TargetSession.
uint64 manager_epoch
uint32 session_id
uint32 session_revision

# Gallery identity copied from the backend enrollment state.
uint32 gallery_revision
string enrolled_tracker_id
string model_fingerprint
bool healthy
bool gallery_ready
uint32 gallery_size

ReidCandidate[] candidates
string detail
