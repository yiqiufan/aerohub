# Fixed world frame, computation time. Never restamp a reused policy output.
std_msgs/Header header
builtin_interfaces/Time observation_stamp
string session_id
string lease_token
uint64 revision
uint64 sequence
geometry_msgs/Vector3 velocity
# Producer must have completed native safety checks; not an inference-ready flag.
bool safety_valid
