# Atomic point-to-point request in base_link, with both arms stopping together.
# Set geometry=PTP and positive tolerances for each goal. Both stages share
# a stage_id. Each goal can constrain orientation. External stage ACK is unsupported.
std_msgs/Header header
uint64 generation
bool waist_locked
kmpc_msgs/MotionStage left
kmpc_msgs/MotionStage right
