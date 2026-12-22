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

#include <stdbool.h>

#include "common/time.h"

// Reported in telemetry (TELEM_STATUS_TRIM_CAPTURE_SHIFT): the radio Lua decodes these values.
typedef enum {
    TRIM_CAPTURE_IDLE = 0,
    TRIM_CAPTURE_CAPTURING = 1,
    TRIM_CAPTURE_CAPTURED = 2,
    TRIM_CAPTURE_REFUSED = 3,       // a switch request came while a capture was not allowed
} trimCaptureState_e;

// In-flight trim capture, run once per RX frame after updateRcCommands()/baseModeUpdate().
void trimCaptureUpdate(timeUs_t currentTimeUs);

trimCaptureState_e trimCaptureGetState(void);

// True while CAPTURED is reported for a ground save (the trim was written to EEPROM).
bool trimCaptureSaved(void);

// Ground save asked for over MSP: the same capture as the switch disarmed (sticks still for 1 s,
// within 5 s, 0.30 limit), then written to EEPROM. False, and REFUSED reported, when armed, without
// a link, in failsafe or with the CLI open; false with no report while a capture is running.
bool trimCaptureRequestSave(timeUs_t currentTimeUs);

// Clears the saved trim (and an in-flight capture still in RAM) and writes EEPROM. Disarmed only.
bool trimCaptureClearSaved(void);

// True while an in-flight capture (RAM) is in use instead of the saved trim.
bool trimCaptureFlightActive(void);

// Trim offset for an axis in RC channel microseconds, relative to rc_center: the last in-flight
// capture (RAM only, cleared by a restart), or else the ground-saved trim (zero if none).
float trimCaptureGetChannelOffsetUs(int axis);
