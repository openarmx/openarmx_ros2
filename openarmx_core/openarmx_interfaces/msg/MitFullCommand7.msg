# Expert MIT command. Internal RNEA is bypassed. Effort is feedforward Nm.
string[7] joint_names
builtin_interfaces/Time source_stamp
uint64 sequence
bool active
float64 validity_timeout_s
float64[7] position
float64[7] velocity
float64[7] kp
float64[7] kd
float64[7] effort
