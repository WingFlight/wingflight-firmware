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

#include "pg/adjustments.h"
#include "pg/pid.h"

// DAMPED lock -- see damped_lock.c.

void dampedLockInit(const dampedLockConfig_t *config);

// Call every PID loop: false while the stabilisation is bypassed (PASSTHROUGH, MANUAL), where
// the attitude drifts away from anything held; the lock starts again from the current attitude.
void dampedLockSetState(bool enabled);

// Call once per axis per PID loop, roll first (the shared work is done on the roll call). weight
// is how far the axis is flown on plain DAMPED, 1 - P's setpoint weight: 0 where RATE, leveling
// or a hold closes the loop, which lets the held attitude follow the aircraft on that axis.
// Returns the lock's surface correction, in the PID output's units (1.0 = full travel).
float dampedLockApply(int axis, float weight);

ADJFUN_DECLARE(DAMPED_LOCK)
