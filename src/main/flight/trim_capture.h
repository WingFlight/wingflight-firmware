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
    TRIM_CAPTURE_REFUSED = 3,       // request not allowed, or the captured trim was too large
} trimCaptureState_e;

// Why the last request was refused (REFUSED) or ended without a trim (CAPTURING back to IDLE),
// in MSP2_WING_TRIM_CAPTURE. NONE after a trim was taken, and before any request. The radio Lua
// decodes these values: add new ones at the end.
typedef enum {
    TRIM_CAPTURE_REASON_NONE = 0,
    TRIM_CAPTURE_REASON_NOT_STILL = 1,          // the sticks did not stay still for 1 s within 5 s
    TRIM_CAPTURE_REASON_TOO_FAR = 2,            // a stick more than 0.30 of its travel from centre
    TRIM_CAPTURE_REASON_SWITCH_RELEASED = 3,    // the switch went off before the capture finished
    TRIM_CAPTURE_REASON_ARMED = 4,              // ground save: armed
    TRIM_CAPTURE_REASON_DISARMED = 5,           // in-flight capture: disarmed
    TRIM_CAPTURE_REASON_NOT_AIRBORNE = 6,       // armed, not yet flying
    TRIM_CAPTURE_REASON_NO_LINK = 7,            // no receiver signal
    TRIM_CAPTURE_REASON_FAILSAFE = 8,
    TRIM_CAPTURE_REASON_MODE = 9,               // not MANUAL or DAMPED
    TRIM_CAPTURE_REASON_CLI = 10,               // the CLI is open
    TRIM_CAPTURE_REASON_CONFIGURATOR = 11,      // ground save from the switch: Configurator connected
    TRIM_CAPTURE_REASON_REVERSE = 12,           // bidirectional (4D) throttle: not flying forward
    TRIM_CAPTURE_REASON_MOVING = 13,            // the aircraft was still rotating during the capture
} trimCaptureReason_e;

trimCaptureReason_e trimCaptureGetReason(void);

// In-flight trim capture, run once per RX frame after updateRcCommands().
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

// Increments whenever the effective trim offset changes (capture, save or clear), so layers
// whose output depends on pilot deflection can fade across the change instead of stepping.
uint32_t trimCaptureGetRevision(void);
