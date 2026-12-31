/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once

#include "types.h"
#include "platform.h"

#include "pg/pg.h"
#include "pg/pg_ids.h"


#define MAX_RATE_PROFILE_NAME_LENGTH 8

typedef struct controlRateConfig_s {
    char profileName[MAX_RATE_PROFILE_NAME_LENGTH + 1];

    uint8_t rcRates[3];                     // rate % (1..200): 100 % = 500 deg/s at full stick
    uint8_t rcExpo[3];                      // expo %, shared by the rate curve and the throws

    uint8_t levelExpo[2];                   // roll/pitch level mode expo

    uint8_t response_time[3];
    uint16_t accel_limit[3];

    uint8_t setpoint_boost_gain[3];
    uint8_t setpoint_boost_cutoff[3];

    uint8_t yaw_dynamic_ceiling_gain;
    uint8_t yaw_dynamic_deadband_gain;
    uint8_t yaw_dynamic_deadband_cutoff;
    uint8_t yaw_dynamic_deadband_filter;

} controlRateConfig_t;

PG_DECLARE_ARRAY(controlRateConfig_t, CONTROL_RATE_PROFILE_COUNT, controlRateProfiles);

#define STICK_THROW_MIN         10
#define STICK_THROW_MAX         100

// Throws, one per rate profile, in their own storage so adding them resets no rates. The stick
// path of DAMPED and MANUAL: full stick moves the surface stick_throw % of the PASSTHROUGH throw,
// shaped by the shared axis expo in controlRateConfig_t (rcExpo), whatever the gains (see
// getThrowSetpoint()). The rate loop takes its feedforward from the same throw (see pidApplyMode1()).
typedef struct {
    uint8_t stick_throw[3];     // percent of the PASSTHROUGH throw at full stick, roll/pitch/yaw
} throwConfig_t;

PG_DECLARE_ARRAY(throwConfig_t, CONTROL_RATE_PROFILE_COUNT, throwConfigs);
