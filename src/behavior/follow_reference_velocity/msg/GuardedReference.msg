# Atomic envelope at the controller boundary. Canonical references are emitted only by authority.
string owner
string session_id
string token
uint64 sequence
builtin_interfaces/Time observation_stamp
bool safety_valid
geometry_msgs/PoseStamped pose
geometry_msgs/TwistStamped twist
