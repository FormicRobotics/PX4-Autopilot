/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#ifndef FORMIC_ALT_HPP
#define FORMIC_ALT_HPP

#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

// Height above the arming point for the OSD, sent as
//   NAMED_VALUE_INT "ALT_DM"  dm (0.1 m), up positive, 0 while disarmed, limited to +-30000, -32768 = unknown
// An integer in dm, so that the OSD (8 bit, flash full) reads 16 bits and needs no float code.
// The height is the one of EKF2 instance 0 (estimator_local_position[0]): the instance without vision,
// so the value does not depend on the VIO and does not move at a handover or with the published frame.
// Without the selector (single EKF2) there is no estimator_local_position: vehicle_local_position is used.
// If that height is not valid the baro altitude is used, also relative to the arming point.
class MavlinkStreamFormicAlt : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamFormicAlt(mavlink); }

	static constexpr const char *get_name_static() { return "FORMIC_ALT"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_NAMED_VALUE_INT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return MAVLINK_MSG_ID_NAMED_VALUE_INT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES;
	}

private:
	explicit MavlinkStreamFormicAlt(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	static constexpr hrt_abstime DATA_TIMEOUT{1'000'000}; // us
	static constexpr int32_t ALT_UNKNOWN{-32768};
	static constexpr float ALT_LIMIT_DM{30000.f};

	uORB::Subscription _ekf_local_position_sub{ORB_ID(estimator_local_position), 0};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _vehicle_air_data_sub{ORB_ID(vehicle_air_data)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};

	float _z_ref{0.f};            ///< local z at the arming point, m (down positive)
	float _baro_ref{0.f};         ///< baro altitude at the arming point, m
	bool _z_ref_valid{false};
	bool _baro_ref_valid{false};
	uint8_t _z_reset_counter{0};

	bool send() override
	{
		vehicle_local_position_s lpos{};

		if (!_ekf_local_position_sub.copy(&lpos)) {
			_vehicle_local_position_sub.copy(&lpos);
		}

		vehicle_air_data_s air_data{};
		_vehicle_air_data_sub.copy(&air_data);

		vehicle_status_s status{};
		_vehicle_status_sub.copy(&status);

		const bool z_ok = lpos.z_valid && PX4_ISFINITE(lpos.z)
				  && (hrt_elapsed_time(&lpos.timestamp) < DATA_TIMEOUT);
		const bool baro_ok = (air_data.timestamp > 0) && PX4_ISFINITE(air_data.baro_alt_meter)
				     && (hrt_elapsed_time(&air_data.timestamp) < DATA_TIMEOUT);

		// a reset of the EKF height is not a climb: the reference moves with it
		if (_z_ref_valid && (lpos.z_reset_counter != _z_reset_counter)) {
			_z_ref += lpos.delta_z;
		}

		_z_reset_counter = lpos.z_reset_counter;

		if (status.arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
			// the references follow the vehicle until it arms
			_z_ref_valid = z_ok;
			_baro_ref_valid = baro_ok;

			if (z_ok) {
				_z_ref = lpos.z;
			}

			if (baro_ok) {
				_baro_ref = air_data.baro_alt_meter;
			}
		}

		float alt = NAN; // m

		if (z_ok && _z_ref_valid) {
			alt = -(lpos.z - _z_ref);

		} else if (baro_ok && _baro_ref_valid) {
			alt = air_data.baro_alt_meter - _baro_ref;
		}

		mavlink_named_value_int_t msg{};
		msg.time_boot_ms = hrt_absolute_time() / 1000ULL;
		strncpy(msg.name, "ALT_DM", sizeof(msg.name));
		msg.value = PX4_ISFINITE(alt)
			    ? static_cast<int32_t>(lroundf(math::constrain(alt * 10.f, -ALT_LIMIT_DM, ALT_LIMIT_DM)))
			    : ALT_UNKNOWN;

		mavlink_msg_named_value_int_send_struct(_mavlink->get_channel(), &msg);

		return true;
	}
};

#endif // FORMIC_ALT_HPP
