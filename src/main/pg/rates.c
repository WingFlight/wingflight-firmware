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

#include "types.h"
#include "platform.h"

#include "common/axis.h"

#include "pg/rates.h"

#include "config/config_reset.h"


// v7->v8: default pitch rate 250 -> 200 deg/s and yaw 350 -> 150 deg/s. Logs of
// a 3D airframe asked for 500 deg/s on every axis reached about 400 on pitch
// and 115-230 on yaw with the surface pinned, so yaw at 350 was unreachable.
// v8->v9: Shape (sRates) removed; rcExpo is the one cubic expo for the rate curve and the throws.
PG_REGISTER_ARRAY_WITH_RESET_FN(controlRateConfig_t, CONTROL_RATE_PROFILE_COUNT, controlRateProfiles, PG_CONTROL_RATE_PROFILES, 9);

// The defaults are the full-stick MANUAL travel before throws existed, at the default rates and F
// (65): 0.000025 x 65 x 250/200/150 deg/s = 41/33/24 %, with yaw raised to the old 30 % floor
// (MANUAL_MIN_THROW), so a fresh setup keeps the travel it had in MANUAL.
// v0->v1: throw_expo removed; the throws share the axis expo (rcExpo).
PG_REGISTER_ARRAY_WITH_RESET_FN(throwConfig_t, CONTROL_RATE_PROFILE_COUNT, throwConfigs, PG_THROW_CONFIG, 1);

void pgResetFn_throwConfigs(throwConfig_t *throwConfig)
{
    for (int i = 0; i < CONTROL_RATE_PROFILE_COUNT; i++) {
        RESET_CONFIG(throwConfig_t, &throwConfig[i],
            .stick_throw = { 41, 33, 30 },
        );
    }
}

void pgResetFn_controlRateProfiles(controlRateConfig_t *controlRateConfig)
{
    for (int i = 0; i < CONTROL_RATE_PROFILE_COUNT; i++) {
        RESET_CONFIG(controlRateConfig_t, &controlRateConfig[i],
            .profileName = INIT_ZERO,
            .rcRates[FD_ROLL] = 50,
            .rcRates[FD_PITCH] = 40,
            .rcRates[FD_YAW] = 30,
            .rcExpo[FD_ROLL] = 30,
            .rcExpo[FD_PITCH] = 30,
            .rcExpo[FD_YAW] = 30,
            .levelExpo[FD_ROLL] = 0,
            .levelExpo[FD_PITCH] = 0,
            .response_time[FD_ROLL] = 0,
            .response_time[FD_PITCH] = 0,
            .response_time[FD_YAW] = 0,
            .accel_limit[FD_ROLL] = 0,
            .accel_limit[FD_PITCH] = 0,
            .accel_limit[FD_YAW] = 0,
            .setpoint_boost_gain[FD_ROLL] = 0,
            .setpoint_boost_gain[FD_PITCH] = 0,
            .setpoint_boost_gain[FD_YAW] = 0,
            .setpoint_boost_cutoff[FD_ROLL] = 15,
            .setpoint_boost_cutoff[FD_PITCH] = 15,
            .setpoint_boost_cutoff[FD_YAW] = 90,
            .yaw_dynamic_ceiling_gain = 0,
            .yaw_dynamic_deadband_gain = 10,
            .yaw_dynamic_deadband_cutoff = 50,
            .yaw_dynamic_deadband_filter = 60,
        );
    }
}
