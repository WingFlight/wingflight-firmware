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

#include "fc/rc.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/airborne.h"
#include "flight/failsafe.h"
#include "flight/mixer.h"

#include "pg/rx.h"

#include "rx/rx.h"

#include "trim_capture.h"

// AegisV2-style in-flight trim take-over. With the radio trims moved so the model flies
// straight in MANUAL or DAMPED, holding the TRIM CAPTURE switch captures the axis channel offsets
// as a RAM-only trim offset. The control law subtracts that offset (so RATE does not read the
// radio trim as a rotation command), while the radio's own channel values still reach the
// surface as before.
//
// The switch is requested exactly as AegisV2's centre switch: off for 0.2 s, then on for 1.0 s.
// The capture then needs all three stick channels still within 10 us for 1.0 s, has to finish
// within 5.0 s of the request, and is dropped as soon as the switch, mode or link no longer
// allows it. A capture larger than 0.30 of full stick travel on any axis is refused. The offset
// stays in RAM until a restart or a later capture replaces it; nothing is written to EEPROM.

#define TRIM_SWITCH_OFF_TIME_US   200000u   // off before a request
#define TRIM_SWITCH_ON_TIME_US   1000000u   // on for a request
#define TRIM_CAPTURE_TIME_US     1000000u   // sticks still for this long
#define TRIM_CAPTURE_RUN_US      5000000u   // request has to complete within this
#define TRIM_STORED_TIME_US      3000000u   // "captured" or "refused" status shown for this long
#define TRIM_HOLD_STILL_US           10.0f  // channel movement that restarts the window
#define TRIM_LIMIT_DEFLECTION         0.30f // largest captured |deflection| per axis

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

    bool        trimmed;
    float       channelOffsetUs[XYZ_AXIS_COUNT];
    timeUs_t    reportedUs;         // when CAPTURED or REFUSED was set
} trimCapture_t;

static FAST_DATA_ZERO_INIT trimCapture_t trimCapture;

// MANUAL and DAMPED only, as in AegisV2: in RATE a radio trim is a command to rotate, and a
// leveling/hold layer or failsafe takes over the surfaces. PASSTHROUGH is a raw bail-out, not
// a mode to trim in.
static bool trimModeActive(void)
{
    if (IS_RC_MODE_ACTIVE(BOXPASSTHROUGH))
        return false;

    if (IS_RC_MODE_ACTIVE(BOXMANUAL))
        return true;

    if (FLIGHT_MODE(RATE_MODE | ANGLE_MODE | ATTHOLD_MODE | TRAINER_MODE | GPS_RESCUE_MODE |
                    FAILSAFE_MODE | LOITER_MODE | RTH_MODE))
        return false;

    return true;
}

static bool captureAllowed(void)
{
    return ARMING_FLAG(ARMED) && isAirborne() && rxIsReceivingSignal() &&
           !failsafeIsActive() && trimModeActive();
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
            trimCapture.state = TRIM_CAPTURE_IDLE;
            return;
        }
    }

    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        trimCapture.channelOffsetUs[axis] = offsets[axis];
    }

    trimCapture.trimmed = true;
    trimCapture.state = TRIM_CAPTURE_CAPTURED;
    trimCapture.reportedUs = now;
}

trimCaptureState_e trimCaptureGetState(void)
{
    return trimCapture.state;
}

float trimCaptureGetChannelOffsetUs(int axis)
{
    if (axis < FD_ROLL || axis > FD_YAW || !trimCapture.trimmed)
        return 0.0f;

    return trimCapture.channelOffsetUs[axis];
}

void trimCaptureUpdate(timeUs_t currentTimeUs)
{
    const bool switchOn = IS_RC_MODE_ACTIVE(BOXTRIMCAPTURE);

    if (switchOn != trimCapture.switchOn) {
        trimCapture.switchOn = switchOn;
        trimCapture.levelChangedUs = currentTimeUs;
    }

    if (!switchOn && cmpTimeUs(currentTimeUs, trimCapture.levelChangedUs) >= (timeDelta_t)TRIM_SWITCH_OFF_TIME_US) {
        trimCapture.switchArmed = true;
    }

    bool request = false;
    if (switchOn && trimCapture.switchArmed &&
        cmpTimeUs(currentTimeUs, trimCapture.levelChangedUs) >= (timeDelta_t)TRIM_SWITCH_ON_TIME_US) {
        trimCapture.switchArmed = false;
        request = true;
    }

    if (request) {
        if (captureAllowed()) {
            trimCapture.capturing = true;
            trimCapture.captureStartUs = currentTimeUs;
            trimCapture.windowActive = false;
            trimCapture.state = TRIM_CAPTURE_CAPTURING;
        }
        else {
            // Dropped, not kept for later (RATE, a leveling or GPS mode, disarmed, not yet airborne,
            // no link): reported so the radio can say the switch did nothing. The trim is unchanged.
            trimCapture.state = TRIM_CAPTURE_REFUSED;
            trimCapture.reportedUs = currentTimeUs;
        }
    }

    if (trimCapture.capturing) {
        if (!switchOn || !captureAllowed() ||
            cmpTimeUs(currentTimeUs, trimCapture.captureStartUs) >= (timeDelta_t)TRIM_CAPTURE_RUN_US) {
            trimCapture.capturing = false;
            trimCapture.windowActive = false;
            if (trimCapture.state == TRIM_CAPTURE_CAPTURING)
                trimCapture.state = TRIM_CAPTURE_IDLE;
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
