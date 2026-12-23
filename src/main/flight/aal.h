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

#include "pg/pid.h"

// Adaptive Attitude Lock -- see aal.c.

void aalInit(const aalConfig_t *config);

// Call every PID loop with the desired engaged state. A rising edge starts the reference from the
// current attitude and fades the spring in over capture_time; a falling edge discards all state.
void aalSetState(bool state);

// True while the lock is engaged (the mode is on and nothing preempts it).
bool aalIsActive(void);

// Call once per axis per PID loop, roll first (the shared work is done on the roll call). Returns
// the pilot's rate setpoint plus the spring's correction rate.
float aalApply(int axis, float pidSetpoint);
