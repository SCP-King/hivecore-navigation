std_msgs/Header header
uint64 goal_id
int64 revision
string task_id
string phase
float64 parameter_time
float64 arc_length
float64 execution_time
bool frozen

# Short-lived failure evidence for local post-reverse validation.
uint32 reverse_attempts
bool has_blocked_hit
float64 blocked_hit_x
float64 blocked_hit_y
