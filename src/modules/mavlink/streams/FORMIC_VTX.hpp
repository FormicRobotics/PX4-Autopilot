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

#ifndef FORMIC_VTX_HPP
#define FORMIC_VTX_HPP

#include <uORB/topics/vtx.h>

// VTX state from the vtx driver (uORB vtx), sent as three named values:
//   NAMED_VALUE_INT   "VTX_BAND"  bits 0-7: band, 1-indexed like the VTX table (0 = frequency mode / unknown)
//                                bits 8-15: band letter as ASCII ('?' = unknown), 0 in frequency mode
//   NAMED_VALUE_INT   "VTX_CHAN"  channel, 1-indexed (0 = frequency mode / unknown)
//   NAMED_VALUE_FLOAT "VTX_PWR"   configured power in W, NaN = unknown, 0 in pit mode
// The power comes from the VTX table power label ("25" = 25 mW, "1W" = 1 W, "2.5W" = 2.5 W):
// the table power *value* is protocol specific (index, dBm or mW), the label is the only common unit.
class MavlinkStreamFormicVtx : public MavlinkStream
{
public:
	static MavlinkStream *new_instance(Mavlink *mavlink) { return new MavlinkStreamFormicVtx(mavlink); }

	static constexpr const char *get_name_static() { return "FORMIC_VTX"; }
	static constexpr uint16_t get_id_static() { return MAVLINK_MSG_ID_NAMED_VALUE_FLOAT; }

	const char *get_name() const override { return get_name_static(); }
	uint16_t get_id() override { return get_id_static(); }

	unsigned get_size() override
	{
		return _vtx_sub.advertised()
		       ? 2 * (MAVLINK_MSG_ID_NAMED_VALUE_INT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES)
		       + (MAVLINK_MSG_ID_NAMED_VALUE_FLOAT_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES) : 0;
	}

	// "25" -> 0.025, "200" -> 0.2, "1W" -> 1, "2.5W" -> 2.5, anything else -> NaN
	static float power_label_to_watt(const uint8_t *label, size_t length)
	{
		float value = 0.f;
		float scale = 0.f; // 0 while in the integer part, then 0.1, 0.01, ...
		bool has_digit = false;
		size_t i = 0;

		for (; i < length; i++) {
			const char c = label[i];

			if (c >= '0' && c <= '9') {
				has_digit = true;

				if (scale > 0.f) {
					value += (c - '0') * scale;
					scale *= 0.1f;

				} else {
					value = value * 10.f + (c - '0');
				}

			} else if (c == '.' && scale <= 0.f) {
				scale = 0.1f;

			} else {
				break;
			}
		}

		if (!has_digit) {
			return NAN;
		}

		const bool watt = (i < length) && (label[i] == 'W' || label[i] == 'w');
		return watt ? value : value * 1e-3f;
	}

private:
	explicit MavlinkStreamFormicVtx(Mavlink *mavlink) : MavlinkStream(mavlink) {}

	uORB::Subscription _vtx_sub{ORB_ID(vtx)};

	bool send() override
	{
		// vtx is published on change only: copy() keeps the last value
		vtx_s vtx;

		if (!_vtx_sub.copy(&vtx)) {
			return false;
		}

		const uint32_t time_boot_ms = hrt_absolute_time() / 1000ULL;

		mavlink_named_value_int_t band{};
		band.time_boot_ms = time_boot_ms;
		strncpy(band.name, "VTX_BAND", sizeof(band.name));
		band.value = (vtx.band >= 0) ? ((vtx.band + 1) | (static_cast<int32_t>(vtx.band_letter) << 8)) : 0;
		mavlink_msg_named_value_int_send_struct(_mavlink->get_channel(), &band);

		mavlink_named_value_int_t channel{};
		channel.time_boot_ms = time_boot_ms;
		strncpy(channel.name, "VTX_CHAN", sizeof(channel.name));
		channel.value = (vtx.channel >= 0) ? vtx.channel + 1 : 0;
		mavlink_msg_named_value_int_send_struct(_mavlink->get_channel(), &channel);

		mavlink_named_value_float_t power{};
		power.time_boot_ms = time_boot_ms;
		strncpy(power.name, "VTX_PWR", sizeof(power.name));
		power.value = (vtx.mode == vtx_s::MODE_PIT) ? 0.f : power_label_to_watt(vtx.power_label, sizeof(vtx.power_label));
		mavlink_msg_named_value_float_send_struct(_mavlink->get_channel(), &power);

		return true;
	}
};

#endif // FORMIC_VTX_HPP
