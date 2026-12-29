/****************************************************************************
 * The height above the ground of the output, from the height above ground level (AGL) of the VIO.
 *
 * The VIO sends its AGL with every pose (formic_vio_agl). This class keeps the ground level those
 * messages give, in the frame of the output, so the height follows the output at the IMU rate
 * between two messages. No PX4 types: it is tested on a PC.
 ****************************************************************************/

#pragma once

#include <cmath>
#include <cstdint>

namespace formic_vio_est
{

/// One AGL message of the VIO, with what the caller knows about it.
struct GroundSample {
	/// VIO epoch (restart counter) of the pose the message belongs to.
	uint64_t epoch{0};
	/// Number of the ground level in the VIO. A new number is a new surface.
	uint32_t plane_id{0};
	/// The VIO holds a ground level (the state of the message is not unknown).
	bool known{false};
	/// Height of the flight controller's IMU above the ground level, in m.
	float agl{NAN};
	/// Standard deviation of the ground level, in m.
	float sigma{NAN};
	/// z of the output (down, in m) at the time of the pose the message belongs to.
	float z_at_pose{NAN};
};

/// What GroundHeight gives for the dist_bottom fields of the local position.
struct GroundHeightOutput {
	/// Height above the ground, in m, never below 0. While `valid` is false: the height of the
	/// output above the place where the motors were armed.
	float dist_bottom{0.f};
	/// The height comes from a ground level of the VIO.
	bool valid{false};
	/// Variance of the height, in m^2. NaN while `valid` is false.
	float variance{NAN};
	/// Step of the height at the newest reset, in m.
	float delta{0.f};
	/// Goes up when the height steps onto a new ground level.
	uint8_t reset_counter{0};
};

/**
 * The ground level of the VIO in the frame of the output, and the height above it.
 *
 * - A message is used only when it can be trusted: the VIO holds a ground level, the numbers are
 *   finite, the height is above 0, sigma is under the limit, and the epoch is the one in use.
 * - It keeps the ground level, not the height:
 *
 *       ground_z = z_at_pose + agl
 *       dist_bottom = ground_z - z_now
 *
 * - The level is held for the hold time after the newest trusted message. After that the height
 *   is not valid.
 * - A new surface (plane_id) or a new epoch, while a level is held, is a reset: the counter goes
 *   up and `delta` is the step.
 * - A height that is not valid still holds a number, the height above the arming place. The
 *   hover thrust estimator reads the number without the valid flag.
 *
 * z is down, as in the local position. Not thread safe: one caller.
 */
class GroundHeight
{
public:
	/// Sets the largest sigma of a trusted message (m) and the hold time (us).
	void setLimits(float sigma_max, uint64_t hold_us)
	{
		_sigma_max = sigma_max;
		_hold_us = hold_us;
	}

	/**
	 * Uses one message that arrived at `now_us`. Returns false, and changes nothing, when the
	 * message is not trusted.
	 * @param epoch_in_use VIO epoch of the poses the output follows now
	 */
	bool addSample(const GroundSample &s, uint64_t epoch_in_use, uint64_t now_us)
	{
		const bool trusted = s.known && std::isfinite(s.agl) && (s.agl > 0.f) && std::isfinite(s.sigma)
				     && (s.sigma >= 0.f) && (s.sigma <= _sigma_max) && std::isfinite(s.z_at_pose)
				     && (s.epoch == epoch_in_use);

		if (!trusted) {
			return false;
		}

		const float ground_z = s.z_at_pose + s.agl;

		if (_has_level && ((s.plane_id != _plane_id) || (s.epoch != _epoch))) {
			_delta = ground_z - _ground_z;
			_reset_counter++;
		}

		_ground_z = ground_z;
		_variance = s.sigma * s.sigma;
		_plane_id = s.plane_id;
		_epoch = s.epoch;
		_last_trusted_us = now_us;
		_has_level = true;
		return true;
	}

	/// Forgets the ground level. For a jump of the output, where the level no longer fits its frame.
	void dropLevel() { _has_level = false; }

	/// The output jumped by `delta_z` (down, in m): the arming place moves with it.
	void shiftOutput(float delta_z)
	{
		if (_arm_z_set) {
			_arm_z += delta_z;
		}
	}

	/**
	 * Returns the fields for the output at `z_now` (down, in m).
	 * @param armed the motors are armed
	 */
	GroundHeightOutput update(uint64_t now_us, float z_now, bool armed)
	{
		// While disarmed the arming place follows the output, so the height above it is 0.
		if (!armed || !_arm_z_set) {
			_arm_z = z_now;
			_arm_z_set = true;
		}

		if (_has_level && (now_us > _last_trusted_us) && (now_us - _last_trusted_us > _hold_us)) {
			_has_level = false;
		}

		GroundHeightOutput out;
		out.valid = _has_level;
		out.delta = _delta;
		out.reset_counter = _reset_counter;

		const float height = (_has_level ? _ground_z : _arm_z) - z_now;
		out.dist_bottom = (height > 0.f) ? height : 0.f;

		if (_has_level) {
			out.variance = _variance;
		}

		return out;
	}

	bool hasLevel() const { return _has_level; }

private:
	float _sigma_max{0.f};
	uint64_t _hold_us{0};

	bool _has_level{false};
	float _ground_z{0.f};         ///< ground level in the frame of the output, down, m
	float _variance{NAN};         ///< m^2
	uint32_t _plane_id{0};
	uint64_t _epoch{0};
	uint64_t _last_trusted_us{0}; ///< arrival of the newest trusted message

	float _delta{0.f};
	uint8_t _reset_counter{0};

	bool _arm_z_set{false};
	float _arm_z{0.f};            ///< z of the output at arming, down, m
};

} // namespace formic_vio_est
