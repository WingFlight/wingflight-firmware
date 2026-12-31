/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include "drivers/time.h"

#include "fc/rc_controls.h"
#include "fc/rc_rates.h"
#include "fc/rc_modes.h"

#include "flight/setpoint.h"

#define PRIMARY_CHANNEL_COUNT 4

enum {
    ROLL = 0,
    PITCH,
    YAW,
    THROTTLE,
    AUX1,
    AUX2,
    AUX3,
    AUX4,
    AUX5,
    AUX6,
    AUX7,
    AUX8,
    AUX9,
    AUX10,
    AUX11,
    AUX12,
    AUX13
};

// Legacy RC command -500..500
extern float rcCommand[];

void initRcProcessing(void);
void updateRcCommands(void);

float getRcDeflection(int axis);

// True while the receiver channels can be treated as pilot input (valid link data, no
// switch-induced failsafe). Used to force pilot demand to zero during failsafe without losing
// the aircraft trim surface offset.
bool isRcPilotDemandValid(void);

// Deflection of a channel offset in us from rc_center, with the same deadband and range as
// getRcDeflection(). Zero for a non-stick channel or an invalid axis.
float rcOffsetDeflection(int axis, float offsetUs);

// Channel trim offset captured by flight/trim_capture.c, in deflection units (same sign as
// getRcDeflection()).
float getRcTrimDeflection(int axis);

// Stick deflection with the captured trim offset removed: what the control law (setpoint,
// snap/iterm stick checks, gain curve) uses, so a radio trim is not read as a stick command.
// Zero while pilot demand is not valid (failsafe).
float getRcControlDeflection(int axis);

float getThrottle(void);         // 0..1 (the magnitude in BIDIRECTIONAL mode)
float getThrottleSigned(void);   // -1..1 in BIDIRECTIONAL mode, else same as getThrottle()
bool isThrottleBidirectional(void);
uint16_t getThrottleNeutral(void);

static inline float getThrottleCommand(void) { return getThrottle() * 1000; }
static inline uint8_t getThrottlePercent(void) { return lrintf(getThrottle() * 100); }

bool isThrottleOff(void);

uint16_t getFailsafeThrottle(void);
uint16_t getFailsafeCenter(void);

uint getCurrentRxRefreshRate(void);
float getAverageRxRefreshRate(void);

void updateRcRefreshRate(timeUs_t currentTimeUs);
