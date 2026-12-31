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

#include <stdint.h>

#include "types.h"
#include "platform.h"

#include "common/axis.h"

#include "pg/pg.h"

// Largest saved trim offset the CLI takes, in us. A ground save never stores more than the
// capture limit (0.30 of full stick, about 150 us with the default stick travel).
#define TRIM_CAPTURE_SAVED_MAX_US   250

// The trim a ground save stored (flight/trim_capture.c): the roll, pitch and yaw stick channel
// offsets from rc_center, in us. Applied from start-up until an in-flight capture replaces it in
// RAM. Zero, the default, is no trim.
typedef struct {
    int16_t offset[XYZ_AXIS_COUNT];
} trimCaptureConfig_t;

PG_DECLARE(trimCaptureConfig_t, trimCaptureConfig);
