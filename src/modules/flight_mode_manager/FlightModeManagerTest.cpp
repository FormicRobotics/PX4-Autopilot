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

/**
 * Flight task selection must not write MPC_POS_MODE while it falls back from one task to the next.
 *
 * The altitude branch of FlightModeManager::start_flight_task() used to reset MPC_POS_MODE to 3 and
 * the position branch resets every value but 0 and 4 to 4. With no local position estimate (bench)
 * the position task fails, both branches run in the same loop and the parameter was written twice
 * per loop, which kept the parameter autosave busy.
 */

#include <gtest/gtest.h>

#include "FlightModeManager.hpp"

#include <drivers/drv_hrt.h>
#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

class TestFlightModeManager : public FlightModeManager
{
public:
	void Run() override { FlightModeManager::Run(); }
	FlightTaskIndex currentTaskIndex() const { return FlightModeManager::currentTaskIndex(); }
};

class FlightModeManagerTest : public ::testing::Test
{
public:
	static constexpr int LOOPS = 50;

	void SetUp() override
	{
		// Disable autosaving parameters to avoid busy loop in param_set()
		param_control_autosave(false);

		_mpc_pos_mode = param_find("MPC_POS_MODE");
		ASSERT_NE(_mpc_pos_mode, PARAM_INVALID);
	}

	void setPosMode(int32_t mode)
	{
		ASSERT_EQ(param_set(_mpc_pos_mode, &mode), 0);
	}

	int32_t posMode()
	{
		int32_t mode = -1;
		param_get(_mpc_pos_mode, &mode);
		return mode;
	}

	/** number of parameter change notifications sent since boot */
	uint32_t parameterUpdateCount()
	{
		parameter_update_s parameter_update{};
		uORB::Subscription{ORB_ID(parameter_update)}.copy(&parameter_update);
		return parameter_update.instance;
	}

	void publishInputs(uint8_t nav_state, bool auto_enabled, bool position_valid)
	{
		const hrt_abstime now = hrt_absolute_time();

		vehicle_status_s vehicle_status{};
		vehicle_status.nav_state = nav_state;
		vehicle_status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
		vehicle_status.timestamp = now;
		_vehicle_status_pub.publish(vehicle_status);

		vehicle_control_mode_s vehicle_control_mode{};
		vehicle_control_mode.flag_control_auto_enabled = auto_enabled;
		vehicle_control_mode.flag_control_altitude_enabled = true;
		vehicle_control_mode.timestamp = now;
		_vehicle_control_mode_pub.publish(vehicle_control_mode);

		manual_control_setpoint_s manual_control_setpoint{};
		manual_control_setpoint.valid = true;
		manual_control_setpoint.timestamp = now;
		manual_control_setpoint.timestamp_sample = now;
		_manual_control_setpoint_pub.publish(manual_control_setpoint);

		// the topic is always published, like the estimator does before it has a position
		vehicle_local_position_s vehicle_local_position{};
		vehicle_local_position.xy_valid = position_valid;
		vehicle_local_position.v_xy_valid = position_valid;
		vehicle_local_position.z_valid = position_valid;
		vehicle_local_position.v_z_valid = position_valid;
		vehicle_local_position.z = -1.f;
		vehicle_local_position.heading = 0.f;
		vehicle_local_position.heading_good_for_control = true;
		vehicle_local_position.timestamp = now;
		vehicle_local_position.timestamp_sample = now;
		_vehicle_local_position_pub.publish(vehicle_local_position);
	}

	/** run the module loop LOOPS times, every loop on a new local position sample */
	void runLoops(TestFlightModeManager &flight_mode_manager, uint8_t nav_state, bool auto_enabled, bool position_valid)
	{
		for (int i = 0; i < LOOPS; i++) {
			publishInputs(nav_state, auto_enabled, position_valid);
			flight_mode_manager.Run();
		}
	}

	param_t _mpc_pos_mode{PARAM_INVALID};

	uORB::Publication<manual_control_setpoint_s> _manual_control_setpoint_pub{ORB_ID(manual_control_setpoint)};
	uORB::Publication<vehicle_control_mode_s> _vehicle_control_mode_pub{ORB_ID(vehicle_control_mode)};
	uORB::Publication<vehicle_local_position_s> _vehicle_local_position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_status_s> _vehicle_status_pub{ORB_ID(vehicle_status)};
};

TEST_F(FlightModeManagerTest, PositionModeWithoutPositionKeepsPosMode)
{
	// GIVEN: acceleration based position mode and no local position estimate
	setPosMode(4);
	TestFlightModeManager flight_mode_manager;
	const uint32_t parameter_updates = parameterUpdateCount();

	// WHEN: Position mode is requested, so the position and the altitude task fail one after the other
	runLoops(flight_mode_manager, vehicle_status_s::NAVIGATION_STATE_POSCTL, false, false);

	// THEN: the descend task runs and the parameter was never written
	EXPECT_EQ(flight_mode_manager.currentTaskIndex(), FlightTaskIndex::Descend);
	EXPECT_EQ(posMode(), 4);
	EXPECT_EQ(parameterUpdateCount(), parameter_updates);
}

TEST_F(FlightModeManagerTest, HoldWithoutPositionKeepsPosMode)
{
	// GIVEN: acceleration based position mode and no local position estimate
	setPosMode(4);
	TestFlightModeManager flight_mode_manager;
	const uint32_t parameter_updates = parameterUpdateCount();

	// WHEN: Hold is requested, so the auto, the position and the altitude task fail one after the other
	runLoops(flight_mode_manager, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, true, false);

	// THEN: the descend task runs and the parameter was never written
	EXPECT_EQ(flight_mode_manager.currentTaskIndex(), FlightTaskIndex::Descend);
	EXPECT_EQ(posMode(), 4);
	EXPECT_EQ(parameterUpdateCount(), parameter_updates);
}

TEST_F(FlightModeManagerTest, AltitudeModeKeepsPosMode)
{
	// GIVEN: acceleration based position mode
	setPosMode(4);
	TestFlightModeManager flight_mode_manager;
	const uint32_t parameter_updates = parameterUpdateCount();

	// WHEN: Altitude mode is requested
	runLoops(flight_mode_manager, vehicle_status_s::NAVIGATION_STATE_ALTCTL, false, true);

	// THEN: the smoothed altitude task runs and the parameter was never written
	EXPECT_EQ(flight_mode_manager.currentTaskIndex(), FlightTaskIndex::ManualAltitudeSmoothVel);
	EXPECT_EQ(posMode(), 4);
	EXPECT_EQ(parameterUpdateCount(), parameter_updates);
}

TEST_F(FlightModeManagerTest, AltitudeModeDirectVelocity)
{
	// GIVEN: direct velocity position mode
	setPosMode(0);
	TestFlightModeManager flight_mode_manager;
	const uint32_t parameter_updates = parameterUpdateCount();

	// WHEN: Altitude mode is requested
	runLoops(flight_mode_manager, vehicle_status_s::NAVIGATION_STATE_ALTCTL, false, true);

	// THEN: the direct altitude task runs and the parameter was never written
	EXPECT_EQ(flight_mode_manager.currentTaskIndex(), FlightTaskIndex::ManualAltitude);
	EXPECT_EQ(posMode(), 0);
	EXPECT_EQ(parameterUpdateCount(), parameter_updates);
}

TEST_F(FlightModeManagerTest, PositionModeWithPosition)
{
	// GIVEN: acceleration based position mode and a local position estimate
	setPosMode(4);
	TestFlightModeManager flight_mode_manager;
	const uint32_t parameter_updates = parameterUpdateCount();

	// WHEN: Position mode is requested
	runLoops(flight_mode_manager, vehicle_status_s::NAVIGATION_STATE_POSCTL, false, true);

	// THEN: the position task runs and the parameter was never written
	EXPECT_EQ(flight_mode_manager.currentTaskIndex(), FlightTaskIndex::ManualAcceleration);
	EXPECT_EQ(posMode(), 4);
	EXPECT_EQ(parameterUpdateCount(), parameter_updates);
}

TEST_F(FlightModeManagerTest, InvalidPosModeIsResetOnce)
{
	// GIVEN: a position mode that does not exist and no local position estimate
	setPosMode(3);
	TestFlightModeManager flight_mode_manager;
	const uint32_t parameter_updates = parameterUpdateCount();

	// WHEN: Position mode is requested
	runLoops(flight_mode_manager, vehicle_status_s::NAVIGATION_STATE_POSCTL, false, false);

	// THEN: the position branch resets the parameter to 4 once and it stays there
	EXPECT_EQ(flight_mode_manager.currentTaskIndex(), FlightTaskIndex::Descend);
	EXPECT_EQ(posMode(), 4);
	EXPECT_EQ(parameterUpdateCount(), parameter_updates + 1);
}
