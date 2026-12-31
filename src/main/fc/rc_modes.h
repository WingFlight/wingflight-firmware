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

#pragma once

#include <stdbool.h>

#include "common/maths.h"
#include "fc/rc_controls.h"
#include "rx/rx.h"
#include "pg/modes.h"

#define BOXID_NONE 255

typedef enum {
    // ARM flag
    BOXARM = 0,

    // Flight modes
    BOXANGLE,
    BOXHORIZON,         // reserved (HORIZON removed) -- kept to avoid renumbering later ids
    BOXTRAINER,
    BOXATTHOLD,         // ATT HOLD: quaternion-based hold of whatever attitude the stick was released at
    BOXALTHOLD,         // reserved (never implemented, removed) -- kept to avoid renumbering later ids
    BOXRESCUE,          // reserved (heli rescue removed) -- kept to avoid renumbering later ids
    BOXGPSRESCUE,       // reserved (redundant alias for BOXRTH removed) -- kept to avoid renumbering later ids
    BOXLOITER,          // GPS LOITER: hold position (and altitude) around the point engaged at
    BOXRTH,             // GPS RTH: fly to and loiter above the home position. See flight/gps_nav.c
    BOXFAILSAFE,
    BOXPASSTHROUGH,     // PASSTHROUGH: raw stick straight to the surfaces (was named SETUP)

    BOXID_FLIGHTMODE_LAST = BOXPASSTHROUGH,

    // RC modes
    BOXPREARM,
    BOXPARALYZE,        // reserved (PARALYZE removed) -- kept to avoid renumbering later ids
    BOXBEEPERON,
    BOXBEEPERMUTE,
    BOXLEDLOW,
    BOXCALIB,           // reserved (never implemented, removed) -- kept to avoid renumbering later ids
    BOXOSD,             // reserved (OSD removed) -- kept to avoid renumbering later ids
    BOXTELEMETRY,
    BOXBEEPGPSCOUNT,
    BOXBLACKBOX,
    BOXBLACKBOXERASE,
    BOXCAMERA1,
    BOXCAMERA2,
    BOXCAMERA3,
    BOXVTXPITMODE,      // reserved (VTX removed) -- kept to avoid renumbering later ids
    BOXVTXCONTROLDISABLE, // reserved (VTX removed) -- kept to avoid renumbering later ids
    BOXSTICKCOMMANDDISABLE, // reserved (STICK COMMANDS DISABLE removed) -- kept to avoid renumbering later ids
    BOXGOVERNOR,        // governor engage switch (repurposed from removed heli governor fallback box)
    BOXGOVSUSPEND,      // reserved (heli governor removed) -- kept to avoid renumbering later ids
    BOXGOVBYPASS,       // reserved (heli governor removed) -- kept to avoid renumbering later ids
    BOXUSER1,
    BOXUSER2,
    BOXUSER3,
    BOXUSER4,
    BOXAUTOHOVER,       // reserved (AUTO HOVER removed) -- kept to avoid renumbering later ids
    BOXMANUAL,          // MANUAL (was named GYRO OFF): same rates/expo curve as stabilised flight, but no gyro correction
    BOXTRIMCAPTURE,     // TRIM CAPTURE: in MANUAL or DAMPED, hold on to capture the radio trim as a
                         // RAM-only offset that the control law subtracts while the surfaces keep it
                         // (see flight/trim_capture.c)
    BOXTHRUSTVECTOR,    // THRUST VECTOR: live on/off for the independent TV mixer output
                         // -- gates the mix only, not a flight mode
                         // (see subTaskPidController() in fc/core.c)
    BOXTVHOLD,          // THRUST VECTOR ATTITUDE HOLD: independent quaternion attitude/heading hold for the
                         // Thrust Vector loop only (flight/tv_hold.c) -- decoupled from the
                         // main loop's ANGLE/ATTHOLD chain, so the vectored nozzle
                         // can hold while control surfaces stay in plain rate/acro. Only
                         // meaningful while BOXTHRUSTVECTOR is also active.
    BOXTRADITIONAL,     // reserved (TRADITIONAL retired: DAMPED, the default base mode, has no
                         // I-term) -- kept to avoid renumbering later ids
    BOXRATE,            // reserved (RATE removed: DAMPED is the only base mode) -- kept so logs and
                         // stored conditions keep their ids

    CHECKBOX_ITEM_COUNT,

    BOXID_RCMODE_LAST = CHECKBOX_ITEM_COUNT - 1

} boxId_e;

typedef enum {
    MODELOGIC_OR = 0,
    MODELOGIC_AND
} modeLogic_e;

// type to hold enough bits for CHECKBOX_ITEM_COUNT. Struct used for value-like behavior
typedef struct boxBitmask_s { uint32_t bits[(CHECKBOX_ITEM_COUNT + 31) / 32]; } boxBitmask_t;

// steps are 5 apart
// a value of 0 corresponds to a channel value of 1500
// a value of 100 corresponds to a channel value of 2000
// a value of -100 corresponds to a channel value of 1000

#define MIN_MODE_RANGE_STEP -125
#define MAX_MODE_RANGE_STEP  125

#define STEP_TO_CHANNEL_VALUE(step)   (1500 + 5 * (step))
#define CHANNEL_VALUE_TO_STEP(value)  (((value) - 1500) / 5)

typedef struct modeActivationProfile_s {
    modeActivationCondition_t modeActivationConditions[MAX_MODE_ACTIVATION_CONDITION_COUNT];
} modeActivationProfile_t;

bool IS_RC_MODE_ACTIVE(boxId_e boxId);
void rcModeUpdate(boxBitmask_t *newState);

// A backup RX is flying the model and doesn't carry a channel this mode's switch uses, so
// IS_RC_MODE_ACTIVE() only reflects stick center, not the switch
bool isModeSwitchMissing(boxId_e boxId);

void updateActivatedModes(void);
bool isModeActivationConditionPresent(boxId_e modeId);
bool isModeActivationConditionLinked(boxId_e modeId);
void removeModeActivationCondition(boxId_e modeId);
bool isModeActivationConditionConfigured(const modeActivationCondition_t *mac, const modeActivationCondition_t *emptyMac);
void analyzeModeActivationConditions(void);

// Temporary, RAM-only modes forced over MSP. See rc_modes.c.
#define MODE_OVERRIDE_MAX_COUNT        4

bool isModeOverrideAllowed(boxId_e boxId);
bool setModeOverride(const boxBitmask_t *mask, uint16_t timeoutMs);
void clearModeOverride(void);
bool isModeOverrideActive(void);
bool isModeOverrideForcing(boxId_e boxId);
uint16_t getModeOverride(boxBitmask_t *mask);


static inline bool isRangeUsable(const channelRange_t *range)
{
    return
        range->startStep >= MIN_MODE_RANGE_STEP &&
        range->endStep <= MAX_MODE_RANGE_STEP &&
        range->startStep < range->endStep;
}

// The Configurator could save a range with no channel picked (index 255), which is past the end of rcInput[]
static inline bool isAuxChannelValid(uint8_t auxChannelIndex)
{
    return auxChannelIndex < MAX_AUX_CHANNEL_COUNT;
}

static inline bool isRangeActive(uint8_t auxChannelIndex, const channelRange_t *range)
{
    if (isAuxChannelValid(auxChannelIndex) && isRangeUsable(range)) {
        const uint16_t channelValue = rcInput[auxChannelIndex + CONTROL_CHANNEL_COUNT];
        return (channelValue >= STEP_TO_CHANNEL_VALUE(range->startStep) && channelValue < STEP_TO_CHANNEL_VALUE(range->endStep));
    }

    return false;
}
