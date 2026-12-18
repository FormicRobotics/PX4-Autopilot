# Height above ground level (AGL) from the ground plane the VIO fits to the points it triangulates.
# The Jetson's px4_bridge sends it on /fmu/in/formic_vio_agl, one per VIO pose while the VIO's ground plane estimator is on.
# The frame and the epoch are those of formic_odom.

uint64 timestamp			# time the sender published the message; the DDS client moves it onto the PX4 clock (microseconds)
uint64 pose_timestamp_sample		# time of the VIO pose the height belongs to, on the PX4 clock as the sender's pulse clock gives it, as odometry.timestamp_sample of formic_odom (microseconds). Not named timestamp_sample: the DDS client shifts a field of that name by its own clock offset

uint64 epoch				# VIO epoch (restart counter) of that pose, as in formic_odom; ground_z is in the frame of this epoch

uint8 state				# what the VIO knows about the ground
uint8 STATE_UNKNOWN = 0			# no plane: agl, ground_z, sigma and age are NaN
uint8 STATE_TRACKING = 1		# the last plane fit was accepted
uint8 STATE_HOLD = 2			# the last fit was not accepted; the plane of an earlier fit is used

float32 agl				# height of the VIO's IMU above the plane, measured at a right angle to the plane (m)
float32 ground_z			# z of the plane straight below the VIO's IMU, in the frame of formic_odom, positive down (m)
float32 sigma				# standard deviation of the plane height from the scatter of its points; it does not hold the VIO scale error (m)
float32 age				# time since the last accepted fit (s)
uint32 plane_id				# number of the tracked plane; it goes up when a new plane replaces it, so a step of agl with a new number is a new surface; 0 before the first plane
