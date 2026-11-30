std_msgs/Header header
string session_id
string lease_token
uint64 revision
# Stream revoked and vehicle stopped are distinct states.
bool active
bool stopped
uint8 phase
geometry_msgs/PointStamped target
geometry_msgs/Vector3 max_speed
float64 yaw
string reason
