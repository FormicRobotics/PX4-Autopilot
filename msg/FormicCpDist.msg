# Stop distance of the collision prevention, changed in flight.
# The Jetson sends it on /fmu/in/formic_cp_dist. It takes the place of the parameter CP_DIST while it arrives.
# Used only with FORMIC_CP_SPRING 1, and only while CP_DIST is above 0: the parameter still switches collision prevention on and off.
# A message counts for 1 s, then CP_DIST counts again. Send it at 2 Hz or faster.

uint64 timestamp	# time the sender published the message; the DDS client moves it onto the PX4 clock (microseconds). 0 from the sender: the time of arrival

float32 cp_dist	# distance from the centre of the vehicle to an obstacle at which it stops (m). Limited to 0.25 .. 2.0; NaN and values not above 0 are ignored
