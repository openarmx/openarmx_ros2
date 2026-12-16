# Latest-value Unitree-style command. All arrays are exactly seven elements.
uint64 sequence
bool active
float64[7] position
float64[7] velocity
float64[7] effort
# Optional producer reference metadata; zero values preserve legacy semantics.
float64[7] acceleration
builtin_interfaces/Time source_stamp
float64 validity_timeout_s
uint8 solver_status
float64 pose_error_norm
string solver_id
