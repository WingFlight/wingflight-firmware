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

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#ifdef USE_SERVOS

#include "build/build_config.h"

#include "common/axis.h"
#include "common/maths.h"
#include "common/time.h"
#include "common/utils.h"

#include "config/config.h"

#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/airborne.h"
#include "flight/failsafe.h"
#include "flight/mixer.h"
#include "flight/reverse_flight.h"

#include "pg/rx.h"
#include "pg/trim_capture.h"

#include "rx/rx.h"
#include "sensors/gyro.h"

#include "trim_capture.h"

// In-flight trim take-over. With the radio trims moved so the model flies straight in MANUAL or
// DAMPED, holding the TRIM CAPTURE switch captures the axis channel offsets as a RAM-only trim
// offset. The control law subtracts that offset (so ANGLE, ATT HOLD, LOITER, RTH and the other
// stabilised modes do not read the radio trim as a stick command), while the radio's own channel
// values still reach the surface as before.
//
// The switch is requested exactly as AegisV2's centre switch: off for 0.2 s, then on for 1.0 s.
// The capture then needs all three stick channels still within 10 us for 1.0 s, the aircraft not
// rotating faster than TRIM_MAX_GYRO_RATE_DPS, and has to finish within 5.0 s of the request. It
// is dropped as soon as the switch, mode or link no longer allows it. A capture larger than 0.30
// of full stick travel on any axis is refused (state REFUSED, reason TOO_FAR) and the previous
// trim is kept. The offset stays in RAM until a restart or a later capture replaces it.
//
// Ground save: the same switch request made disarmed, with the link up and no Configurator or CLI
// session, runs the same capture on the ground and writes the result to EEPROM (trimCaptureConfig).
// The saved trim applies from start-up whenever no in-flight capture has replaced it, so a restart
// no longer loses the trim. A ground save can also be asked for over MSP
// (MSP2_WING_SET_TRIM_CAPTURE, trimCaptureRequestSave()): the same capture, without the switch.

#define TRIM_SWITCH_OFF_TIME_US   200000u   // off before a request
#define TRIM_SWITCH_ON_TIME_US   1000000u   // on for a request
#define TRIM_CAPTURE_TIME_US     1000000u   // sticks still for this long
#define TRIM_CAPTURE_RUN_US      5000000u   // request has to complete within this
#define TRIM_STORED_TIME_US      3000000u   // "captured" or "refused" status shown for this long
#define TRIM_HOLD_STILL_US           10.0f  // channel movement that restarts the window
#define TRIM_LIMIT_DEFLECTION         0.30f // largest captured |deflection| per axis
#define TRIM_MAX_GYRO_RATE_DPS       20.0f  // the aircraft must not be rotating faster than this

typedef enum {
    TRIM_REQUEST_FLIGHT,            // the switch, armed and flying
    TRIM_REQUEST_GROUND,            // the switch, disarmed: a ground save
    TRIM_REQUEST_MSP,               // MSP, disarmed: a ground save without the switch
} trimRequestSource_e;

typedef struct {
    trimCaptureState_e state;

    bool        switchOn;
    timeUs_t    levelChangedUs;
    bool        switchArmed;
    bool        capturing;
    timeUs_t    captureStartUs;

    bool        windowActive;
    timeUs_t    windowStartUs;
    int         windowCount;
    float       ref[XYZ_AXIS_COUNT];
    float       sum[XYZ_AXIS_COUNT];

    trimRequestSource_e source;     // what started the capture running
    trimCaptureReason_e reason;     // why the last request was refused or ended without a trim
    bool        saved;              // the CAPTURED being reported was a ground save

    bool        trimmed;
    float       channelOffsetUs[XYZ_AXIS_COUNT];
    uint32_t    revision;           // bumped whenever the effective trim changes
    timeUs_t    reportedUs;         // when CAPTURED or REFUSED was set
} trimCapture_t;

static FAST_DATA_ZERO_INIT trimCapture_t trimCapture;

// MANUAL and DAMPED only: a leveling/hold layer or failsafe takes over the surfaces.
// PASSTHROUGH is a raw bail-out, not a mode to trim in.
static bool trimModeActive(void)
{
    if (IS_RC_MODE_ACTIVE(BOXPASSTHROUGH))
        return false;

    if (IS_RC_MODE_ACTIVE(BOXMANUAL))
        return true;

    if (FLIGHT_MODE(ANGLE_MODE | ATTHOLD_MODE | TRAINER_MODE | GPS_RESCUE_MODE |
                    FAILSAFE_MODE | LOITER_MODE | RTH_MODE))
        return false;

    return true;
}

// Each returns TRIM_CAPTURE_REASON_NONE when that kind of request is allowed, or the first
// condition that blocks it.

// In flight: armed, airborne, link, no failsafe, MANUAL or DAMPED.
static trimCaptureReason_e flightBlock(void)
{
    if (!ARMING_FLAG(ARMED))
        return TRIM_CAPTURE_REASON_DISARMED;
    if (!isAirborne())
        return TRIM_CAPTURE_REASON_NOT_AIRBORNE;
    if (!rxIsReceivingSignal())
        return TRIM_CAPTURE_REASON_NO_LINK;
    if (failsafeIsActive())
        return TRIM_CAPTURE_REASON_FAILSAFE;
    if (!trimModeActive())
        return TRIM_CAPTURE_REASON_MODE;
    // Bidirectional (4D) throttle: the stick that trims reverse flight or a hang on the prop
    // is not the trim of forward flight.
    if (reverseFlightIsEnabled() && !reverseFlightSurfacesForward())
        return TRIM_CAPTURE_REASON_REVERSE;
    return TRIM_CAPTURE_REASON_NONE;
}

// Ground save from the switch: disarmed with the radio in control. Not with the Configurator or
// the CLI connected: they hold their own copy of the settings, and a bench switch test should not
// write the EEPROM. The MSP save (mspSave = true) comes from the connected client, so a
// Configurator session does not block it; the CLI still does (it holds the settings it will save).
static trimCaptureReason_e groundBlock(bool mspSave)
{
    if (ARMING_FLAG(ARMED))
        return TRIM_CAPTURE_REASON_ARMED;
    if (!rxIsReceivingSignal())
        return TRIM_CAPTURE_REASON_NO_LINK;
    if (failsafeIsActive())
        return TRIM_CAPTURE_REASON_FAILSAFE;
    if (getArmingDisableFlags() & ARMING_DISABLED_CLI)
        return TRIM_CAPTURE_REASON_CLI;
    if (!mspSave && (getArmingDisableFlags() & ARMING_DISABLED_MSP))
        return TRIM_CAPTURE_REASON_CONFIGURATOR;
    return TRIM_CAPTURE_REASON_NONE;
}

static trimCaptureReason_e requestBlock(trimRequestSource_e source)
{
    switch (source) {
        case TRIM_REQUEST_FLIGHT: return flightBlock();
        case TRIM_REQUEST_GROUND: return groundBlock(false);
        case TRIM_REQUEST_MSP:    return groundBlock(true);
    }
    return TRIM_CAPTURE_REASON_NONE;
}

static void refuse(trimCaptureReason_e reason, timeUs_t now)
{
    trimCapture.reason = reason;
    trimCapture.state = TRIM_CAPTURE_REFUSED;
    trimCapture.reportedUs = now;
}

// A capture that ended without a trim; the previous trim is kept.
static void endWithoutTrim(trimCaptureReason_e reason)
{
    trimCapture.capturing = false;
    trimCapture.windowActive = false;
    trimCapture.reason = reason;
    if (trimCapture.state == TRIM_CAPTURE_CAPTURING)
        trimCapture.state = TRIM_CAPTURE_IDLE;
}

static void startCapture(trimRequestSource_e source, timeUs_t now)
{
    trimCapture.source = source;
    trimCapture.reason = TRIM_CAPTURE_REASON_NONE;
    trimCapture.capturing = true;
    trimCapture.captureStartUs = now;
    trimCapture.windowActive = false;
    trimCapture.state = TRIM_CAPTURE_CAPTURING;
}

static bool windowComplete(timeUs_t now)
{
    bool restart = !trimCapture.windowActive;

    if (!restart) {
        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            if (fabsf(rcInput[axis] - trimCapture.ref[axis]) > TRIM_HOLD_STILL_US) {
                restart = true;
                break;
            }
        }
    }

    if (restart) {
        trimCapture.windowActive = true;
        trimCapture.windowStartUs = now;
        trimCapture.windowCount = 0;
        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            trimCapture.ref[axis] = rcInput[axis];
            trimCapture.sum[axis] = 0.0f;
        }
    }

    trimCapture.windowCount++;
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        trimCapture.sum[axis] += rcInput[axis] - trimCapture.ref[axis];
    }

    if (cmpTimeUs(now, trimCapture.windowStartUs) < (timeDelta_t)TRIM_CAPTURE_TIME_US)
        return false;

    trimCapture.windowActive = false;
    return true;
}

static void takeTrim(timeUs_t now)
{
    const float center = rcControlsConfig()->rc_center;
    float offsets[XYZ_AXIS_COUNT];

    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        const float mean = trimCapture.ref[axis] + trimCapture.sum[axis] / (float)trimCapture.windowCount;
        offsets[axis] = mean - center;

        // Written so a non-number is refused as well.
        const float deflection = rcOffsetDeflection(axis, offsets[axis]);
        if (!(fabsf(deflection) <= TRIM_LIMIT_DEFLECTION)) {
            // Reject visibly: REFUSED with TOO_FAR, the previous trim is kept and nothing is
            // written. The radio callout and the telemetry over-limit flag report why.
            trimCapture.capturing = false;
            trimCapture.windowActive = false;
            refuse(TRIM_CAPTURE_REASON_TOO_FAR, now);
            return;
        }
    }

    const bool ground = trimCapture.source != TRIM_REQUEST_FLIGHT;
    if (ground) {
        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            trimCaptureConfigMutable()->offset[axis] =
                constrain(lrintf(offsets[axis]), -TRIM_CAPTURE_SAVED_MAX_US, TRIM_CAPTURE_SAVED_MAX_US);
        }
        // The saved trim now applies; an in-flight capture from before the landing is replaced.
        trimCapture.trimmed = false;
        writeEEPROMDelayed(0);
    }
    else {
        for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
            trimCapture.channelOffsetUs[axis] = offsets[axis];
        }
        trimCapture.trimmed = true;
    }

    trimCapture.saved = ground;
    trimCapture.state = TRIM_CAPTURE_CAPTURED;
    trimCapture.reportedUs = now;
    trimCapture.revision++;
}

trimCaptureState_e trimCaptureGetState(void)
{
    return trimCapture.state;
}

trimCaptureReason_e trimCaptureGetReason(void)
{
    return trimCapture.reason;
}

bool trimCaptureSaved(void)
{
    return trimCapture.state == TRIM_CAPTURE_CAPTURED && trimCapture.saved;
}

float trimCaptureGetChannelOffsetUs(int axis)
{
    if (axis < FD_ROLL || axis > FD_YAW)
        return 0.0f;

    if (!trimCapture.trimmed)
        return trimCaptureConfig()->offset[axis];

    return trimCapture.channelOffsetUs[axis];
}

bool trimCaptureRequestSave(timeUs_t currentTimeUs)
{
    if (trimCapture.capturing)
        return false;

    const trimCaptureReason_e block = groundBlock(true);
    if (block != TRIM_CAPTURE_REASON_NONE) {
        refuse(block, currentTimeUs);
        return false;
    }

    startCapture(TRIM_REQUEST_MSP, currentTimeUs);
    return true;
}

bool trimCaptureClearSaved(void)
{
    if (ARMING_FLAG(ARMED) || trimCapture.capturing)
        return false;

    bool changed = trimCapture.trimmed;
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        if (trimCaptureConfigMutable()->offset[axis] != 0)
            changed = true;
        trimCaptureConfigMutable()->offset[axis] = 0;
    }
    // Back to no trim at all: an in-flight capture still held in RAM goes too.
    trimCapture.trimmed = false;
    if (changed)
        trimCapture.revision++;
    writeEEPROMDelayed(0);
    return true;
}

bool trimCaptureFlightActive(void)
{
    return trimCapture.trimmed;
}

uint32_t trimCaptureGetRevision(void)
{
    return trimCapture.revision;
}

void trimCaptureUpdate(timeUs_t currentTimeUs)
{
    const bool switchOn = IS_RC_MODE_ACTIVE(BOXTRIMCAPTURE);

    if (switchOn != trimCapture.switchOn) {
        trimCapture.switchOn = switchOn;
        trimCapture.levelChangedUs = currentTimeUs;
    }

    // Off only counts with the link up: before the first frame every switch reads off, and a switch
    // left on at power-up would otherwise make a request (a ground save) as soon as the link came up.
    if (!rxIsReceivingSignal()) {
        trimCapture.switchArmed = false;
        trimCapture.levelChangedUs = currentTimeUs;
    }
    else if (!switchOn && cmpTimeUs(currentTimeUs, trimCapture.levelChangedUs) >= (timeDelta_t)TRIM_SWITCH_OFF_TIME_US) {
        trimCapture.switchArmed = true;
    }

    bool request = false;
    if (switchOn && trimCapture.switchArmed &&
        cmpTimeUs(currentTimeUs, trimCapture.levelChangedUs) >= (timeDelta_t)TRIM_SWITCH_ON_TIME_US) {
        trimCapture.switchArmed = false;
        request = true;
    }

    if (request && !trimCapture.capturing) {
        // Armed asks for an in-flight capture, disarmed for a ground save.
        const trimRequestSource_e source = ARMING_FLAG(ARMED) ? TRIM_REQUEST_FLIGHT : TRIM_REQUEST_GROUND;
        const trimCaptureReason_e block = requestBlock(source);
        if (block == TRIM_CAPTURE_REASON_NONE) {
            startCapture(source, currentTimeUs);
        }
        else {
            // Dropped, not kept for later (RATE, a leveling or GPS mode, armed but not yet
            // airborne, no link, a Configurator or CLI session): reported so the radio can say the
            // switch did nothing. The trim is unchanged.
            refuse(block, currentTimeUs);
        }
    }

    if (trimCapture.capturing) {
        // A switch request is cancelled by letting go of the switch; an MSP one ignores it.
        const trimCaptureReason_e block = requestBlock(trimCapture.source);
        if (trimCapture.source != TRIM_REQUEST_MSP && !switchOn) {
            endWithoutTrim(TRIM_CAPTURE_REASON_SWITCH_RELEASED);
        }
        else if (block != TRIM_CAPTURE_REASON_NONE) {
            endWithoutTrim(block);
        }
        else if (fabsf(gyro.gyroADCf[FD_ROLL]) > TRIM_MAX_GYRO_RATE_DPS ||
                 fabsf(gyro.gyroADCf[FD_PITCH]) > TRIM_MAX_GYRO_RATE_DPS ||
                 fabsf(gyro.gyroADCf[FD_YAW]) > TRIM_MAX_GYRO_RATE_DPS) {
            // Still rotating: the sticks may look still while the model is turning or manoeuvring.
            endWithoutTrim(TRIM_CAPTURE_REASON_MOVING);
        }
        else if (cmpTimeUs(currentTimeUs, trimCapture.captureStartUs) >= (timeDelta_t)TRIM_CAPTURE_RUN_US) {
            // The sticks never stayed still for a whole second.
            endWithoutTrim(TRIM_CAPTURE_REASON_NOT_STILL);
        }
        else if (windowComplete(currentTimeUs)) {
            trimCapture.capturing = false;
            takeTrim(currentTimeUs);
        }
    }

    if ((trimCapture.state == TRIM_CAPTURE_CAPTURED || trimCapture.state == TRIM_CAPTURE_REFUSED) &&
        cmpTimeUs(currentTimeUs, trimCapture.reportedUs) >= (timeDelta_t)TRIM_STORED_TIME_US) {
        trimCapture.state = TRIM_CAPTURE_IDLE;
    }
}

#endif
