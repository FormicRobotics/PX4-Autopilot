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

#ifndef FORMIC_EV_FLAG_HPP
#define FORMIC_EV_FLAG_HPP

#include <uORB/topics/dds_flag.h>
#include <uORB/topics/formic_vio_est_status.h>

// Sent as NAMED_VALUE_INT "FEV_FLAG", the layout the analog OSD device already reads:
// bit0 VIO healthy (formic_vio_est_status.healthy),
// bits1-3 always 0 (ekfs_converged, heading_ok, pos_ok went away with formic_watchdog_ev),
// bit4 dds_connected (from dds_flag, same source as the msp_osd "FORMIC:V/X" ring),
// bits8-15 vision state: 0 none, 1 healthy, 2 degraded (same as the atxxxx OSD label)
class MavlinkStreamFormicEvFlag : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamFormicEvFlag(mavlink); }

	static constexpr const char *get_name_static() { return "FORMIC_EV_FLAG"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_NAMED_VALUE_INT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return (_dds_flag_sub.advertised() || _formic_vio_est_status_sub.advertised())
		       ? MAVLINK_MSG_ID_NAMED_VALUE_INT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES : 0;
	}

private:
	explicit MavlinkStreamFormicEvFlag(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _dds_flag_sub{ORB_ID(dds_flag)};
	uORB::Subscription _formic_vio_est_status_sub{ORB_ID(formic_vio_est_status)};

	bool send() override
	{
		if (!_dds_flag_sub.advertised() && !_formic_vio_est_status_sub.advertised()) {
			return false;
		}

		// dds_flag is published on connect/disconnect only: copy() keeps the last value,
		// and an uninitialised struct (never published) reads as not connected.
		dds_flag_s dds_flag{};
		_dds_flag_sub.copy(&dds_flag);

		// Same for the VIO instance: never published reads as no vision.
		formic_vio_est_status_s vio{};
		_formic_vio_est_status_sub.copy(&vio);

		uint8_t vision_state = 0;

		if (vio.healthy) {
			vision_state = (vio.vio_status == formic_vio_est_status_s::VIO_STATUS_DEGRADED) ? 2 : 1;
		}

		mavlink_named_value_int_t msg{};
		msg.time_boot_ms = hrt_absolute_time() / 1000ULL;
		strncpy(msg.name, "FEV_FLAG", sizeof(msg.name));
		msg.value = (vio.healthy ? (1 << 0) : 0)
			    | (dds_flag.dds_connected ? (1 << 4) : 0)
			    | (static_cast<int32_t>(vision_state) << 8);

		mavlink_msg_named_value_int_send_struct(_mavlink->get_channel(), &msg);

		return true;
	}
};

#endif // FORMIC_EV_FLAG_HPP
