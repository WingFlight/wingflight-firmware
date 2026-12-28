/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include <math.h>

#include "platform.h"

#include "blackbox/blackbox.h"

#include "build/build_config.h"

#include "common/axis.h"
#include "common/maths.h"
#include "common/utils.h"

#include "config/feature.h"

#include "drivers/time.h"

#include "config/config.h"
#include "fc/core.h"
#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/pid.h"
#include "flight/failsafe.h"

#include "io/beeper.h"
#include "io/usb_cdc_hid.h"
#include "io/dashboard.h"
#include "io/gps.h"

#include "pg/arming.h"
#include "pg/modes.h"
#include "pg/rx.h"

#include "rx/rx.h"

#include "scheduler/scheduler.h"

#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"

#include "rc_controls.h"


#define STICK_COMMAND_MIN -450
#define STICK_COMMAND_MAX  450

#define ROL_LO    (1 << 0)
#define ROL_HI    (2 << 0)
#define ROL_CE    (3 << 0)
#define PIT_LO    (1 << 2)
#define PIT_HI    (2 << 2)
#define PIT_CE    (3 << 2)
#define YAW_LO    (1 << 4)
#define YAW_HI    (2 << 4)
#define YAW_CE    (3 << 4)
#define COL_LO    (1 << 6)
#define COL_HI    (2 << 6)
#define COL_CE    (3 << 6)
#define COL_MASK  (3 << 6)


// true if arming is done via the sticks (as opposed to a switch)
static bool isUsingStickArming = false;
static bool isUsingStickCommands = false;

bool isUsingSticksForArming(void)
{
    return isUsingStickArming;
}

bool areSticksInApModePosition(uint16_t ap_mode)
{
    return fabsf(rcCommand[ROLL]) < ap_mode && fabsf(rcCommand[PITCH]) < ap_mode;
}

#define ARM_DELAY_MS        500
#define STICK_DELAY_MS      50
#define STICK_AUTOREPEAT_MS 250

#define repeatAfter(t) do { \
    rcDelayMs -= (t); \
    doNotRepeat = false; \
} while (0)

#ifdef USE_RX_INPUT_BACKUP
// How long the arm switch must read off on a backup RX before it disarms.
// Longer than any single frame: SBUS has no checksum, and rcDisarmTicks counts
// RX task cycles, of which there are several per frame with a backup configured.
#define BACKUP_DISARM_DELAY_MS 100

// A backup RX is flying the model and carries every channel the arm switch uses.
// A channel it doesn't carry reads as stick center, which must not disarm in flight.
static bool isArmSwitchFromBackup(void)
{
    bool found = false;

    for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        const modeActivationCondition_t *mac = modeActivationConditions(i);

        if (mac->modeId == BOXARM && isAuxChannelValid(mac->auxChannelIndex) && isRangeUsable(&mac->range)) {
            if (!rxIsChannelFromBackup(mac->auxChannelIndex + CONTROL_CHANNEL_COUNT)) {
                return false;
            }
            found = true;
        }
    }

    return found;
}

// Call every cycle: `restart` while the switch is on or a disarm doesn't apply
static bool isBackupDisarmConfirmed(bool restart)
{
    static bool pending = false;
    static timeMs_t offSinceMs;

    if (restart || !isArmSwitchFromBackup()) {
        pending = false;
        return false;
    }

    if (!pending) {
        pending = true;
        offSinceMs = millis();
    }

    return cmp32(millis(), offSinceMs) >= BACKUP_DISARM_DELAY_MS;
}
#endif

// The main RX is flying the model: its link is up and it has not been voted out
static bool isMainRxInControl(void)
{
#ifdef USE_RX_INPUT_BACKUP
    if (rxGetBackupInControl() >= 0) {
        return false;
    }
#endif
    return rxIsReceivingSignal();
}

void processRcStickPositions(void)
{
    // time the sticks are maintained
    static int16_t rcDelayMs;
    // hold sticks position for command combos
    static uint8_t rcSticks;
    // an extra guard for disarming through switch to prevent that one frame can disarm it
    static uint8_t rcDisarmTicks;
    static bool doNotRepeat;
    static bool pendingApplyRollAndPitchTrimDeltaSave = false;

    // checking sticks positions
    uint8_t stTmp = 0;
    for (int i = 0; i < 4; i++) {
        stTmp >>= 2;
        if (rcCommand[i] > STICK_COMMAND_MIN) {
            stTmp |= 0x80;  // check for MIN
        }
        if (rcCommand[i] < STICK_COMMAND_MAX) {
            stTmp |= 0x40;  // check for MAX
        }
    }
    if (stTmp == rcSticks) {
        if (rcDelayMs <= INT16_MAX - (getTaskDeltaTimeUs(TASK_SELF) / 1000)) {
            rcDelayMs += getTaskDeltaTimeUs(TASK_SELF) / 1000;
        }
    } else {
        rcDelayMs = 0;
        doNotRepeat = false;
    }
    rcSticks = stTmp;

    // With bidirectional (4D) throttle the sticks never arm or disarm: the arm switch is
    // required (ARMING_DISABLED_NO_ARM_SWITCH otherwise, see fc/core.c). Full rudder with
    // the throttle in any position is an ordinary 4D manoeuvre, so a stick disarm could
    // happen in flight.
    const bool stickArmingAllowed = !isThrottleBidirectional();

    // perform actions
    if (!isUsingStickArming) {
        if (IS_RC_MODE_ACTIVE(BOXARM)) {
            rcDisarmTicks = 0;
#ifdef USE_RX_INPUT_BACKUP
            isBackupDisarmConfirmed(true);
#endif
            // Arming via ARM BOX
            tryArm();
        } else {
            resetTryingToArm();
            // Disarming via ARM BOX
            resetArmingDisabled();
            if (ARMING_FLAG(ARMED) && isMainRxInControl() && !failsafeIsActive()  ) {
                rcDisarmTicks++;
                if (rcDisarmTicks > 3) {
                    disarm(DISARM_REASON_SWITCH);
                }
            }
#ifdef USE_RX_INPUT_BACKUP
            if (isBackupDisarmConfirmed(!ARMING_FLAG(ARMED) || failsafeIsActive())) {
                disarm(DISARM_REASON_SWITCH);
            }
#endif
        }
    } else if (stickArmingAllowed && rcSticks == COL_LO + YAW_LO + PIT_CE + ROL_CE) {
        if (rcDelayMs >= ARM_DELAY_MS && !doNotRepeat) {
            doNotRepeat = true;
            // Disarm on throttle down + yaw
            resetTryingToArm();
            if (ARMING_FLAG(ARMED))
                disarm(DISARM_REASON_STICKS);
            else {
                beeper(BEEPER_DISARM_REPEAT);     // sound tone while stick held
                repeatAfter(STICK_AUTOREPEAT_MS); // disarm tone will repeat
            }
        }
        return;
    } else if (stickArmingAllowed && rcSticks == COL_LO + YAW_HI + PIT_CE + ROL_CE) {
        if (rcDelayMs >= ARM_DELAY_MS && !doNotRepeat) {
            doNotRepeat = true;
            if (!ARMING_FLAG(ARMED)) {
                // Arm via YAW
                tryArm();
                if (isTryingToArm() ||
                    ((getArmingDisableFlags() == ARMING_DISABLED_CALIBRATING) && armingConfig()->gyro_cal_on_first_arm)) {
                    doNotRepeat = false;
                }
            } else {
                resetArmingDisabled();
            }
        }
        return;
    } else {
        resetTryingToArm();
    }

    if (ARMING_FLAG(ARMED) || doNotRepeat || rcDelayMs <= STICK_DELAY_MS) {
        return;
    }
    doNotRepeat = true;

#ifdef USE_USB_CDC_HID
    // If this target is used as a joystick, we should leave here.
    if (cdcDeviceIsMayBeActive()) {
        return;
    }
#endif

    // Stick commands in use
    if (!isUsingStickCommands)
        return;

    // actions during not armed
    if (rcSticks == COL_LO + YAW_LO + PIT_LO + ROL_CE) {
        // GYRO calibration
        gyroStartCalibration(false);

#ifdef USE_GPS
        if (gpsIsEnabled()) {
            GPS_reset_home_position();
        }
#endif

#ifdef USE_BARO
        if (sensors(SENSOR_BARO)) {
            baroSetGroundLevel();
        }
#endif
        return;
    }

    // Change PID profile
    switch (rcSticks) {
    case COL_LO + YAW_LO + PIT_CE + ROL_LO:
        // ROLL left -> PID profile 1
        changePidProfile(0);
        return;
    case COL_LO + YAW_LO + PIT_HI + ROL_CE:
        // PITCH up -> PID profile 2
        changePidProfile(1);
        return;
    case COL_LO + YAW_LO + PIT_CE + ROL_HI:
        // ROLL right -> PID profile 3
        changePidProfile(2);
        return;
    }

    if (rcSticks == COL_LO + YAW_LO + PIT_LO + ROL_HI) {
        saveConfigAndNotify();
    }

#ifdef USE_ACC
    if (rcSticks == COL_HI + YAW_LO + PIT_LO + ROL_CE) {
        // Calibrating Acc
        accStartCalibration();
        return;
    }
#endif

#if defined(USE_MAG)
    if (rcSticks == COL_HI + YAW_HI + PIT_LO + ROL_CE) {
        // Calibrating Mag
        compassStartCalibration();
        return;
    }
#endif


    if (FLIGHT_MODE(ANGLE_MODE)) {
        // in ANGLE mode, so use sticks to apply accelerometer trims
        rollAndPitchTrims_t accelerometerTrimsDelta;
        memset(&accelerometerTrimsDelta, 0, sizeof(accelerometerTrimsDelta));

        if (pendingApplyRollAndPitchTrimDeltaSave && ((rcSticks & COL_MASK) != COL_HI)) {
            saveConfigAndNotify();
            pendingApplyRollAndPitchTrimDeltaSave = false;
            return;
        }

        bool shouldApplyRollAndPitchTrimDelta = false;
        switch (rcSticks) {
        case COL_HI + YAW_CE + PIT_HI + ROL_CE:
            accelerometerTrimsDelta.values.pitch = 1;
            shouldApplyRollAndPitchTrimDelta = true;
            break;
        case COL_HI + YAW_CE + PIT_LO + ROL_CE:
            accelerometerTrimsDelta.values.pitch = -1;
            shouldApplyRollAndPitchTrimDelta = true;
            break;
        case COL_HI + YAW_CE + PIT_CE + ROL_HI:
            accelerometerTrimsDelta.values.roll = 1;
            shouldApplyRollAndPitchTrimDelta = true;
            break;
        case COL_HI + YAW_CE + PIT_CE + ROL_LO:
            accelerometerTrimsDelta.values.roll = -1;
            shouldApplyRollAndPitchTrimDelta = true;
            break;
        }
        if (shouldApplyRollAndPitchTrimDelta) {
#if defined(USE_ACC)
            applyAccelerometerTrimsDelta(&accelerometerTrimsDelta);
#endif
            pendingApplyRollAndPitchTrimDeltaSave = true;

            beeperConfirmationBeeps(1);

            repeatAfter(STICK_AUTOREPEAT_MS);

            return;
        }
    } else {
        // in ACRO mode, so use sticks to change RATE profile
        switch (rcSticks) {
        case COL_HI + YAW_CE + PIT_HI + ROL_CE:
            changeControlRateProfile(0);
            return;
        case COL_HI + YAW_CE + PIT_LO + ROL_CE:
            changeControlRateProfile(1);
            return;
        case COL_HI + YAW_CE + PIT_CE + ROL_HI:
            changeControlRateProfile(2);
            return;
        case COL_HI + YAW_CE + PIT_CE + ROL_LO:
            changeControlRateProfile(3);
            return;
        }
    }

#ifdef USE_DASHBOARD
    if (rcSticks == COL_LO + YAW_CE + PIT_HI + ROL_LO) {
        dashboardDisablePageCycling();
    }

    if (rcSticks == COL_LO + YAW_CE + PIT_HI + ROL_HI) {
        dashboardEnablePageCycling();
    }
#endif
}

void rcControlsInit(void)
{
    analyzeModeActivationConditions();
    isUsingStickArming = !isModeActivationConditionPresent(BOXARM) && armingConfig()->enable_stick_arming;
    isUsingStickCommands = armingConfig()->enable_stick_commands;
}
