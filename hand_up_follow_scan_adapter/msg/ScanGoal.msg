# Explicit, ordered command envelope from the adapter to the patched SCAN
# planner. The nested PlannerGoal is the authority source; Header.seq is not.
uint8 OP_CANCEL_ALL=0
uint8 OP_CANCEL=1
uint8 OP_APPLY=2

# Envelope generation time and fixed planning frame (odom).
std_msgs/Header header

# Random non-zero epoch chosen by the ScanGoal producer and a strictly
# increasing sequence within that epoch. A restarted producer must use a new
# epoch. Equal-sequence payload conflicts and sequence rollback are faults.
uint64 adapter_epoch
uint64 sequence
uint8 operation

# APPLY carries a valid active goal. CANCEL names the exact authority being
# revoked. CANCEL_ALL may carry the most recent goal for diagnostics but the
# receiver must revoke every authority owned by adapter_epoch.
hand_up_follow/PlannerGoal goal
string detail
