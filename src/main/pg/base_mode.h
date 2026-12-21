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

// Base mode: what the aircraft flies with no MANUAL, PASSTHROUGH or leveling mode active.
// DAMPED unless RATE is selected (or rate_default is on and RATE is not selected). See
// flight/base_mode.c.
typedef struct {
    uint8_t rate_default;       // 0: DAMPED unless the RATE switch is on; 1: RATE unless it is on
} baseModeConfig_t;

PG_DECLARE(baseModeConfig_t, baseModeConfig);
