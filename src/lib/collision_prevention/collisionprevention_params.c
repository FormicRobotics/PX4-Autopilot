/****************************************************************************
 *
 *   Copyright (c) 2018 PX4 Development Team. All rights reserved.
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
 * @file collisionprevention_params.c
 *
 * Parameters defined by the collisionprevention lib.
 *
 * @author Tanja Baumann <tanja@auterion.com>
 */

/**
 * Minimum distance the vehicle should keep to all obstacles
 *
 * Only used in Position mode. Collision avoidance is disabled by setting this parameter to a negative value
 *
 * @min -1
 * @max 15
 * @unit m
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(CP_DIST, -1.0f);

/**
 * Average delay of the range sensor message plus the tracking delay of the position controller in seconds
 *
 * Only used in Position mode.
 *
 * @min 0
 * @max 1
 * @unit s
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(CP_DELAY, 0.4f);

/**
 * Angle left/right from the commanded setpoint by which the collision prevention algorithm can choose to change the setpoint direction
 *
 * Only used in Position mode.
 *
 * @min 0
 * @max 90
 * @unit deg
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(CP_GUIDE_ANG, 30.f);

/**
 * Boolean to allow moving into directions where there is no sensor data (outside FOV)
 *
 * Only used in Position mode.
 *
 * @boolean
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(CP_GO_NO_DATA, 0);

/**
 * Collision prevention: slow down like a spring, creep at the obstacle
 *
 * 0: the collision prevention of PX4, unchanged.
 * 1: the distance to the obstacle and the flight speed set the allowed speed. CP_DIST is the stop distance:
 *    there and nearer the vehicle goes on at FORMIC_CP_CREEP while the stick is pushed, and it is not pushed back.
 *    The message formic_cp_dist can change CP_DIST in flight.
 *
 * Only used in Position mode.
 *
 * @boolean
 * @group Multicopter Position Control
 */
PARAM_DEFINE_INT32(FORMIC_CP_SPRING, 0);

/**
 * Speed toward an obstacle at the stop distance and nearer
 *
 * At full stick, half stick gives half of it. With 0 the vehicle stops at CP_DIST.
 * Above 0 it touches the obstacle when the pilot keeps pushing. Used with FORMIC_CP_SPRING 1.
 *
 * @min 0
 * @max 0.5
 * @unit m/s
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(FORMIC_CP_CREEP, 0.1f);

/**
 * Time an obstacle must be gone before the vehicle gets faster again
 *
 * Holds the speed over short holes in the sensor data. 0 takes away the wait, not the slow rise. Used with FORMIC_CP_SPRING 1.
 *
 * @min 0
 * @max 3
 * @unit s
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(FORMIC_CP_FREE, 0.2f);

/**
 * How fast the speed grows after an obstacle is gone
 *
 * At full stick. Used with FORMIC_CP_SPRING 1.
 *
 * @min 0.1
 * @max 10
 * @unit m/s^2
 * @decimal 1
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(FORMIC_CP_RISE, 1.0f);

/**
 * Half of the width the vehicle needs in a door
 *
 * The collision prevention moves the vehicle to the side only when more room than this is left there,
 * measured from its centre. Used with FORMIC_CP_SPRING 1.
 *
 * @min 0
 * @max 2
 * @unit m
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(FORMIC_CP_SIDE, 0.3f);

/**
 * Speed in a direction where no sensor looks
 *
 * At full stick. Obstacles seen beside that direction make it slower when the vehicle would touch them.
 * With CP_GO_NO_DATA 0 the vehicle does not move there. Used with FORMIC_CP_SPRING 1.
 *
 * @min 0
 * @max 2
 * @unit m/s
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(FORMIC_CP_BLIND, 0.3f);

/**
 * Distance to an obstacle while the stick is released
 *
 * When the vehicle holds its position nearer than this, the held point moves away slowly.
 * Between two obstacles it moves to the middle. Measured from the centre of the vehicle.
 * 0: the held point stays where it is. Used with FORMIC_CP_SPRING 1.
 *
 * @min 0
 * @max 2
 * @unit m
 * @decimal 2
 * @group Multicopter Position Control
 */
PARAM_DEFINE_FLOAT(FORMIC_CP_HOLD, 0.4f);
