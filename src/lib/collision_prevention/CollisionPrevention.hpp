/****************************************************************************
 *
 *   Copyright (c) 2018-2024 PX4 Development Team. All rights reserved.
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

/**
 * @file CollisionPrevention.hpp
 * @author Tanja Baumann <tanja@auterion.com>
 * @author Claudio Chies <claudio@chies.com>
 *
 * CollisionPrevention controller.
 *
 */

#pragma once

#include <float.h>

#include <commander/px4_custom_mode.h>
#include <drivers/drv_hrt.h>
#include <mathlib/mathlib.h>
#include <matrix/matrix/math.hpp>
#include <px4_platform_common/module_params.h>
#include <systemlib/mavlink_log.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/collision_constraints.h>
#include <uORB/topics/distance_sensor.h>
#include <uORB/topics/formic_cp_dist.h>
#include <uORB/topics/mavlink_log.h>
#include <uORB/topics/obstacle_distance.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_command.h>

using namespace time_literals;

class CollisionPrevention : public ModuleParams
{
public:
	CollisionPrevention(ModuleParams *parent);
	~CollisionPrevention() override = default;

	/**
	 * Returns true if Collision Prevention is running
	 */
	bool is_active();

	/**
	 * Computes collision free setpoints
	 * @param setpoint_accel setpoint purely based on sticks, to be modified
	 * @param setpoint_vel current velocity setpoint as information to be able to stop in time, does not get changed
	 */
	void modifySetpoint(matrix::Vector2f &setpoint_accel, const matrix::Vector2f &setpoint_vel);

	/**
	 * How to move the point the vehicle holds while the stick is released, so that it is not beside an obstacle.
	 * It moves until it is FORMIC_CP_HOLD away, between two obstacles to the middle. Only with FORMIC_CP_SPRING 1.
	 * @param hold_offset, held point minus the position of the vehicle, world frame
	 * @param dt, time since the last call
	 * @return what to add to the held point, zero when it can stay
	 */
	matrix::Vector2f getHoldShift(const matrix::Vector2f &hold_offset, const float dt) const;

	static constexpr int BIN_COUNT =
		sizeof(obstacle_distance_s::distances) / sizeof(obstacle_distance_s::distances[0]); // 72
	static constexpr int BIN_SIZE = 360 / BIN_COUNT; // cannot be lower than 5 degrees, should divide 360 evenly

protected:
	/** Aggregates the sensor data into an internal obstacle map in body frame */
	void _updateObstacleMap();

	/** Updates the obstacle data based on stale data and calculates values from the map */
	void _updateObstacleData();

	/** Calculate the constrained setpoint considering the current obstacle distances, acceleration setpoint and velocity setpoint */
	void _calculateConstrainedSetpoint(matrix::Vector2f &setpoint_accel, const matrix::Vector2f &setpoint_vel);

	obstacle_distance_s _obstacle_map_body_frame{};
	bool _data_fov[BIN_COUNT] {};
	uint64_t _data_timestamps[BIN_COUNT] {};
	uint16_t _data_maxranges[BIN_COUNT] {}; /**< in cm */

	void _addDistanceSensorData(distance_sensor_s &distance_sensor, const matrix::Quatf &vehicle_attitude);

	/**
	 * Updates obstacle distance message with measurement from offboard
	 * @param obstacle, obstacle_distance message to be updated
	 */
	void _addObstacleSensorData(const obstacle_distance_s &obstacle, const float vehicle_yaw);

	/**
	 * Computes an adaption to the setpoint direction to guide towards free space
	 * @param setpoint_dir, setpoint direction before collision prevention intervention
	 * @param setpoint_index, index of the setpoint in the internal obstacle map
	 * @param vehicle_yaw_angle_rad, vehicle orientation
	 */
	void _adaptSetpointDirection(matrix::Vector2f &setpoint_dir, int &setpoint_index, float vehicle_yaw_angle_rad);

	/**
	 * Constrain the acceleration setpoint based on the distance to the obstacle
	 * The Scaling of the acceleration setpoint is linear below the min_dist_to_keep and quadratic until the scale_distance above
	 *           +1          ________ _ _
	 * ┌─┐      │           //
	 * │X│      │          //
	 * │X│      │         //
	 * │X│      │       ///
	 * │X│      │     //
	 * │X│      │/////
	 * │X│──────┼─────────────┬─────────────
	 * │X│     /│             scale_distance
	 * │X│    / │
	 * │X│   /  │
	 * │X│  /   │
	 * │X│ /    │
	 * └─┘/     │
	 *           -1
	 */
	matrix::Vector2f _constrainAccelerationSetpoint(const float &setpoint_length, const matrix::Vector2f &setpoint_vel);

	void _getVelocityCompensationAcceleration(const float vehicle_yaw_angle_rad, const matrix::Vector2f &setpoint_vel,
			const hrt_abstime now, float &vel_comp_accel, matrix::Vector2f &vel_comp_accel_dir);

	float _getObstacleDistance(const matrix::Vector2f &direction);

	float _getScale(const float &reference_distance);

	/**
	 * Determines whether a new sensor measurement is used
	 * @param map_index, index of the bin in the internal map the measurement belongs in
	 * @param sensor_range, max range of the sensor in meters
	 * @param sensor_reading, distance measurement in meters
	 */
	bool _enterData(int map_index, float sensor_range, float sensor_reading);

	bool _checkSetpointDirectionFeasability();

	// The spring (FORMIC_CP_SPRING 1). None of these is called with FORMIC_CP_SPRING 0.

	/** Measures the time since the last run. After a pause (start, other flight mode) the state of the spring starts anew. */
	void _updateSpringTime(const hrt_abstime now);

	/**
	 * The stop distance: formic_cp_dist while it arrives, else CP_DIST. A new value moves in with CP_DIST_SLEW_RATE.
	 * @return distance in meters
	 */
	float _getDistanceToKeep(const hrt_abstime now);

	/**
	 * The speed the vehicle may have toward an obstacle
	 * @param distance, distance to the obstacle in meters
	 * @param speed, current speed toward the obstacle
	 * @param stop_distance, distance at which only the creep speed is left
	 * @return speed between FORMIC_CP_CREEP and MPC_VEL_MANUAL
	 */
	float _getSpringSpeed(const float distance, const float speed, const float stop_distance) const;

	/**
	 * The speed the vehicle may have in a direction, with what is seen there.
	 * Where no sensor looks it is FORMIC_CP_BLIND or less.
	 */
	float _getDirectionSpeed(const matrix::Vector2f &direction, const matrix::Vector2f &setpoint_vel) const;

	/**
	 * The stop distance in the direction of a bin. In a passage it is not more than the middle between the obstacle there
	 * and the one on the opposite side: else the vehicle at one wall could not move away from it, because the other wall
	 * is always nearer than the stop distance.
	 * @param wanted, stop distance where there is room, in meters
	 * @param nearest, it never gets less than this, in meters
	 */
	float _getStopDistance(const int bin, const float wanted, const float nearest) const;

	int _getBin(const matrix::Vector2f &direction) const;		/**< bin of a direction in the world frame */
	matrix::Vector2f _getBinDirection(const int bin) const;		/**< direction of a bin in the world frame */
	bool _isObstacle(const int bin) const;				/**< something is seen there, not free and not without data */

	/**
	 * Less stick takes effect at once, more stick only slowly: after the obstacle was gone for FORMIC_CP_FREE, with FORMIC_CP_RISE.
	 * @param setpoint, the constrained acceleration setpoint
	 * @param stick_dir, direction of the stick before collision prevention, world frame
	 * @param setpoint_length, length of the acceleration setpoint before collision prevention
	 */
	matrix::Vector2f _limitRelease(const matrix::Vector2f &setpoint, const matrix::Vector2f &stick_dir,
				       const float setpoint_length, const hrt_abstime now);

	/**
	 * Takes away the part of the setpoint across the stick when there is no room for it, as between the frames of a door.
	 * A single flat wall does not count, so the vehicle still slides along it.
	 * The side move comes back only slowly, as the speed: close to a door the sensors lose one frame before the other.
	 */
	matrix::Vector2f _limitSidewaysToRoom(const matrix::Vector2f &setpoint, const matrix::Vector2f &setpoint_vel,
					      const hrt_abstime now);

	void _transformSetpoint(const matrix::Vector2f &setpoint);


	//Timing functions. Necessary to mock time in the tests
	virtual hrt_abstime getTime();
	virtual hrt_abstime getElapsedTime(const hrt_abstime *ptr);

private:
	bool _data_stale{true}; 		/**< states if the data is stale */
	bool _was_active{false};		/**< states if the collision prevention interferes with the user input */
	bool _obstacle_data_present{false};	/**< states if obstacle data is present */

	int _setpoint_index{};			/**< index of the setpoint*/
	matrix::Vector2f _setpoint_dir{};		/**< direction of the setpoint*/

	float _closest_dist{};			/**< closest distance to an obstacle  */
	matrix::Vector2f _closest_dist_dir{NAN, NAN};	/**< direction of the closest obstacle  */

	float _min_dist_to_keep{};

	float _spring_dt{0.f};			/**< time since the last run in s, 0 after a pause */
	hrt_abstime _spring_time{0};		/**< time of the last run */
	float _distance_to_keep{NAN};		/**< stop distance on its way to the wanted one */
	float _cp_dist_message{NAN};		/**< last valid value of formic_cp_dist */
	hrt_abstime _cp_dist_message_time{0};	/**< time that value arrived */
	float _release_part{1.f};		/**< part of the stick that is let through, 0 to 1 */
	matrix::Vector2f _release_dir{};	/**< direction of the stick when that part was last needed */
	hrt_abstime _release_time{0};		/**< time that part was last needed */
	float _side_part{1.f};			/**< part of the side move that is let through, 0 to 1 */
	hrt_abstime _side_time{0};		/**< time that part was last needed */

	orb_advert_t _mavlink_log_pub{nullptr};	 	/**< Mavlink log uORB handle */

	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	matrix::Quatf _vehicle_attitude{};
	float _vehicle_yaw{0.f};

	uORB::Publication<collision_constraints_s>	_constraints_pub{ORB_ID(collision_constraints)};		/**< constraints publication */
	uORB::Publication<obstacle_distance_s>		_obstacle_distance_fused_pub{ORB_ID(obstacle_distance_fused)};	/**< obstacle_distance publication */
	uORB::Publication<vehicle_command_s>	_vehicle_command_pub{ORB_ID(vehicle_command)};			/**< vehicle command do publication */

	uORB::SubscriptionData<obstacle_distance_s> _sub_obstacle_distance{ORB_ID(obstacle_distance)}; /**< obstacle distances received form a range sensor */
	uORB::SubscriptionMultiArray<distance_sensor_s> _distance_sensor_subs{ORB_ID::distance_sensor};
	uORB::Subscription _formic_cp_dist_sub{ORB_ID(formic_cp_dist)};	/**< stop distance changed in flight */

	static constexpr uint64_t RANGE_STREAM_TIMEOUT_US{500_ms};
	static constexpr uint64_t TIMEOUT_HOLD_US{5_s};

	static constexpr uint64_t CP_DIST_TIMEOUT_US{1_s};	/**< how long one formic_cp_dist counts */
	static constexpr float CP_DIST_MIN{0.25f};		/**< limits of formic_cp_dist in m */
	static constexpr float CP_DIST_MAX{2.f};
	static constexpr float CP_DIST_SLEW_RATE{0.5f};		/**< how fast the stop distance changes in m/s */
	static constexpr uint64_t SPRING_PAUSE_US{500_ms};	/**< a longer time without a run is a new start */
	static constexpr uint64_t SIDE_FREE_US{500_ms};		/**< time without the other frame of a door before the side move comes back */
	static constexpr float STICK_TURN_COS{0.5f};		/**< a turn of the stick by more than 60 deg is a new direction */
	static constexpr float SIDE_BLEND{0.2f};		/**< room in m over which the side move goes from none to full */
	static constexpr int OPPOSITE_BINS{2};			/**< the opposite side is this many bins wide to each side */
	static constexpr float BLIND_CONE_COS{0.5f};		/**< beside a blind direction the obstacles up to 60 deg away can count */
	static constexpr float HOLD_TOLERANCE{0.02f};		/**< the held point stays when it is this near to the wanted place, in m */
	static constexpr float HOLD_SHIFT_SPEED{0.2f};		/**< how fast the held point moves in m/s */
	static constexpr float SIDE_AHEAD{0.3f};		/**< an obstacle this much farther ahead than the closest one still counts, in m */

	hrt_abstime	_last_timeout_warning{0};
	hrt_abstime	_time_activated{0};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::CP_DIST>) _param_cp_dist, 		/**< collision prevention keep minimum distance */
		(ParamFloat<px4::params::CP_DELAY>) _param_cp_delay, 		/**< delay of the range measurement data*/
		(ParamFloat<px4::params::CP_GUIDE_ANG>) _param_cp_guide_ang, 	/**< collision prevention change setpoint angle */
		(ParamBool<px4::params::CP_GO_NO_DATA>) _param_cp_go_no_data, 	/**< movement allowed where no data*/
		(ParamFloat<px4::params::MPC_XY_P>) _param_mpc_xy_p, 		/**< p gain from position controller*/
		(ParamFloat<px4::params::MPC_JERK_MAX>) _param_mpc_jerk_max, 	/**< vehicle maximum jerk*/
		(ParamFloat<px4::params::MPC_ACC_HOR>) _param_mpc_acc_hor, 	/**< vehicle maximum horizontal acceleration*/
		(ParamFloat<px4::params::MPC_XY_VEL_P_ACC>) _param_mpc_xy_vel_p_acc, /**< p gain from velocity controller*/
		(ParamFloat<px4::params::MPC_VEL_MANUAL>) _param_mpc_vel_manual,  /**< maximum velocity in manual flight mode*/
		(ParamBool<px4::params::FORMIC_CP_SPRING>) _param_formic_cp_spring, /**< 0: collision prevention as in PX4, 1: spring*/
		(ParamFloat<px4::params::FORMIC_CP_CREEP>) _param_formic_cp_creep, /**< speed at the stop distance and nearer*/
		(ParamFloat<px4::params::FORMIC_CP_FREE>) _param_formic_cp_free,   /**< time an obstacle must be gone*/
		(ParamFloat<px4::params::FORMIC_CP_RISE>) _param_formic_cp_rise,   /**< how fast the speed grows after that*/
		(ParamFloat<px4::params::FORMIC_CP_SIDE>) _param_formic_cp_side,   /**< half width the vehicle needs in a door*/
		(ParamFloat<px4::params::FORMIC_CP_BLIND>) _param_formic_cp_blind, /**< speed where no sensor looks*/
		(ParamFloat<px4::params::FORMIC_CP_HOLD>) _param_formic_cp_hold    /**< distance of the held point to an obstacle*/
	)

	/**
	 * Computes collision free setpoints
	 * @param setpoint, setpoint before collision prevention intervention
	 * @param curr_pos, current vehicle position
	 * @param curr_vel, current vehicle velocity
	 */
	void _calculateConstrainedSetpoint(matrix::Vector2f &setpoint, const matrix::Vector2f &curr_pos,
					   const matrix::Vector2f &curr_vel);

	/**
	 * Publishes collision_constraints message
	 * @param original_setpoint, setpoint before collision prevention intervention
	 * @param adapted_setpoint, collision prevention adaped setpoint
	 */
	void _publishConstrainedSetpoint(const matrix::Vector2f &original_setpoint, const matrix::Vector2f &adapted_setpoint);

	/**
	 * Publishes obstacle_distance message with fused data from offboard and from distance sensors
	 * @param obstacle, obstacle_distance message to be publsihed
	 */
	void _publishObstacleDistance(obstacle_distance_s &obstacle);

	/**
	 * Publishes vehicle command.
	 */
	void _publishVehicleCmdDoLoiter();

};
