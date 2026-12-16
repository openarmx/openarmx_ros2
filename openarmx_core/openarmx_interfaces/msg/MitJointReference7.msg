# Versioned complete arm reference consumed by the high-rate MIT executor.
# The legacy MitJointCommand7 remains available for existing publishers.
uint64 sequence
bool active
float64[7] position
float64[7] velocity
float64[7] acceleration
float64[7] effort
builtin_interfaces/Time source_stamp
float64 validity_timeout_s
float64 interpolation_duration_s
uint8 solver_status
float64 position_error_m
float64 orientation_error_rad
string solver_id
