# Relative landing target heading from MAVLink LANDING_TARGET orientation.

uint64 timestamp		# time since system start (microseconds)
uint64 timestamp_sample		# timestamp from the source message, if available (microseconds)

bool heading_valid		# true if heading_error contains a valid relative yaw error
float32 heading_error		# relative rectangle long-axis yaw error [rad], folded to [-pi/2, pi/2]
