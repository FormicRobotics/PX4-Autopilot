# Height above ground level (AGL) from the VIO: the height of the flight controller's IMU above the ground level that the VIO filter holds.
# The Jetson's px4_bridge sends it on /fmu/in/formic_vio_agl, one per VIO pose while the VIO runs with its ground level.
# Read state first: agl, sigma and age are NaN, never 0, when state is STATE_UNKNOWN. agl is above 0 in every other state.
# Messages can be missing: the sender sends none while its clock is not locked, and it drops a height that is not above 0. A reader needs a timeout on the stream.
# The epoch is that of formic_odom.

uint64 timestamp			# time the sender published the message; the DDS client moves it onto the PX4 clock (microseconds)
uint64 pose_timestamp_sample		# time of the VIO pose the height belongs to, on the PX4 clock as the sender's pulse clock gives it, as odometry.timestamp_sample of formic_odom (microseconds). Not named timestamp_sample: the DDS client shifts a field of that name by its own clock offset

uint64 epoch				# VIO epoch (restart counter) of that pose, as in formic_odom

uint8 state				# what the VIO knows about the ground
uint8 STATE_UNKNOWN = 0			# the filter holds no ground level: agl, sigma and age are NaN
uint8 STATE_TRACKING = 1		# the filter holds a ground level and the plane fit of this pose passed the checks of the plane fit. The filter has a check of its own and may still leave this fit out, so read sigma for how well the level is known
uint8 STATE_HOLD = 2			# the filter holds a ground level and the plane fit of this pose did not pass the checks of the plane fit, or no plane is fitted

float32 agl				# height of the flight controller's IMU above the ground level (m). It is the height of the VIO's IMU, measured along the vertical, moved by the fixed distance between the two IMUs along the body z axis, so it is exact when the drone is level
float32 sigma				# standard deviation of the ground level; it does not hold the error of the height of the VIO pose (m)
float32 age				# time since the last plane fit that passed the checks of the plane fit (s); NaN when no plane is fitted
uint32 plane_id				# number of the ground level; it goes up when the filter sets the level anew from a plane fit, so a step of agl with a new number is a new surface; 0 when state is STATE_UNKNOWN
