/*
 * This file is part of Wingflight.
 *
 * Wingflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Wingflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "pg/reverse_flight.h"

// Below this |factor| a loop holds its I-term: the actuator has too little
// (or uncertain) authority for the integrated error to mean anything.
#define REVERSE_FLIGHT_ITERM_HOLD   0.5f

typedef enum {
    REVERSE_STATE_OFF = 0,          // throttle_mode NORMAL, factors are 1
    REVERSE_STATE_DISARMED,         // factors 1, so bench checks behave as always
    REVERSE_STATE_GROUND,           // armed, not yet airborne: gyro at full authority in the latched direction
    REVERSE_STATE_MOTOR_STOPPED,    // airborne, motor command zero (in the deadband or failsafe)
    REVERSE_STATE_FORWARD,          // thrust and motion forward
    REVERSE_STATE_HANDOVER,         // thrust reversed, aircraft still moving the old way: surface gyro off, or following the measured motion
    REVERSE_STATE_REVERSE,          // thrust and motion backwards
} reverseFlightState_e;

void reverseFlightInit(const reverseFlightConfig_t *config);
void reverseFlightReset(void);

bool reverseFlightIsEnabled(void);

// Stick stage, at RC rate. offsetUs is the throttle channel's distance from
// the neutral point. Returns the signed thrust command -1..1 (0 inside the
// deadband, and between the deadband and the flip point on the side the
// direction latch is not on). Updates the stick direction latch.
float reverseFlightMapStick(float offsetUs, float halfRangeUs);
bool  reverseFlightStickInDeadband(float offsetUs);

// The measured motion for the control stage, before each reverseFlightUpdate():
// noseUp is the nose-up component of the body X axis (rMat[2][0], 1 = straight up),
// vario the climb rate in m/s, valid whether there is an altitude estimate behind it.
void reverseFlightSetMotion(float noseUp, float vario, bool valid);

// Control stage, once per PID cycle before the PID loops. stickThrottle is the
// signed command from reverseFlightMapStick() (0 in failsafe).
void reverseFlightUpdate(float stickThrottle, bool armed, bool airborne, float dT);

float reverseFlightGetThrottle(void);        // motor command -1..1, after the reversal dwell

// Keeps a bidirectional motor's mixer output on the side of the motor command: 0..1
// forward, -1..0 reverse, 0 while the command is zero (deadband, dwell, failsafe). A
// differential thrust mix adds the yaw correction to each motor; without this it spins
// the motors at neutral and pushes one through zero into the other direction. Returns
// the output unchanged with normal throttle.
float reverseFlightClampMotor(float output);
float reverseFlightGetSurfaceFactor(void);   // scales the main loop's gyro correction
float reverseFlightGetAxisFactor(int axis);  // the main loop's factor for one axis, from its reverse_*_gyro mode
float reverseFlightGetCoupledFactor(void);   // the THRUST mode's factor
float reverseFlightGetVectorFactor(void);    // scales the thrust vector loop's gyro correction

// By default the stick keeps moving every surface and the gimbal the same way in both
// directions; only the gyro correction reverses. The PID loops get that by turning the
// stick's rate command into the aircraft's frame with the stick signs (the sign of the
// factor, holding the last non-zero one) and scaling the whole loop by the factor: the
// stick part then cancels out, and what the factor fades is the gyro correction alone
// (see pid.c). With reverse_*_stick ON the stick sign is 1: the stick already is a
// command in the aircraft's frame, and reverses with the gyro.
int8_t reverseFlightGetAxisSign(int axis);   // sign of reverseFlightGetAxisFactor(axis)
int8_t reverseFlightGetVectorSign(void);     // sign of reverseFlightGetVectorFactor()
int8_t reverseFlightGetStickSign(int axis);        // turns the stick into the main loop's frame
int8_t reverseFlightGetVectorStickSign(int axis);  // turns the stick into the TV loop's frame
int8_t reverseFlightGetManualSign(int axis);       // MANUAL: -1 where the stick reverses and the surfaces work reversed
int8_t reverseFlightGetManualVectorSign(int axis); // MANUAL: the same for the gimbal
bool  reverseFlightJustReversed(void);       // true for the one cycle the motor direction flipped
int8_t reverseFlightGetDirection(void);      // +1 forward, -1 reverse (motor direction latch)
float reverseFlightGetThrustEstimate(void);  // estimated real thrust -1..1
float reverseFlightGetSpeedEstimate(void);   // estimated speed, normalised to steady-state thrust
reverseFlightState_e reverseFlightGetState(void);

// True while the surfaces work the normal way round at more than half authority.
// Captures that average surface positions (autotrim) only make sense then.
bool  reverseFlightSurfacesForward(void);
