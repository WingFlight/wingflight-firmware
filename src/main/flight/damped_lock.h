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

// Called by processRxModes: false while the stabilisation is bypassed (PASSTHROUGH, MANUAL), where
// the attitude drifts away from anything held; the lock starts again from the current attitude.
void dampedLockSetState(bool enabled);

// Once before summing any axis. Rates are filtered body gyro readings in deg/s, or NULL to reset.
// commanded is the part of them the stick explains, which the held attitude follows.
void dampedLockUpdate(const float rate[3], const float commanded[3], bool damped, float rollRelease);
float dampedLockApply(int axis);

typedef struct {
    int32_t surface[3], error[3], authority[3], letGo[3];
    uint16_t flags, strength;
} dampedLockLog_t;

void dampedLockGetLog(dampedLockLog_t *log);

// The lock knob (adjustment 126, continuous): 0 to 100 % of the profile strength over the
// receiver span. Released, the profile strength applies in full.
void dampedLockSetKnob(int pulse);
void dampedLockReleaseKnob(void);

ADJFUN_DECLARE(DAMPED_LOCK)
