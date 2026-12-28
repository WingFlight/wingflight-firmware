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

#include "platform.h"

#include "common/bitarray.h"
#include "common/maths.h"
#include "common/utils.h"

#include "drivers/time.h"

#include "config/config.h"
#include "config/feature.h"

#include "fc/rc_controls.h"
#include "fc/runtime_config.h"

#include "io/piniobox.h"

#include "pg/rx.h"
#include "pg/modes.h"

#include "rx/rx.h"

#include "rc_modes.h"

boxBitmask_t rcModeActivationMask; // one bit per mode defined in boxId_e

#ifdef USE_RX_INPUT_BACKUP
static boxBitmask_t modeSwitchMissingMask;
#endif

static int activeMacCount = 0;
static uint8_t activeMacArray[MAX_MODE_ACTIVATION_CONDITION_COUNT];
static int activeLinkedMacCount = 0;
static uint8_t activeLinkedMacArray[MAX_MODE_ACTIVATION_CONDITION_COUNT];

// Setup state and modes forced on over MSP (MSP2_WING_SET_MODE_OVERRIDE) for bench setup,
// e.g. by the Configurator's setup wizard for as long as it is open. The override may force
// no mode at all and only hold the setup state. RAM only and not part of any parameter
// group, so an EEPROM write cannot save it. The override always has a timeout (see OVERRIDE_TIMEOUT_MIN_MS
// in fc/runtime_config.h), so a client that disconnects or crashes cannot leave a mode
// stuck on. While active it blocks arming (ARMING_DISABLED_OVERRIDE, fc/core.c).
static boxBitmask_t modeOverrideMask;
static bool modeOverrideSet;
static timeMs_t modeOverrideExpiryMs;

bool IS_RC_MODE_ACTIVE(boxId_e boxId)
{
    return bitArrayGet(&rcModeActivationMask, boxId);
}

void rcModeUpdate(boxBitmask_t *newState)
{
    rcModeActivationMask = *newState;
}

bool isModeSwitchMissing(boxId_e boxId)
{
#ifdef USE_RX_INPUT_BACKUP
    return bitArrayGet(&modeSwitchMissingMask, boxId);
#else
    UNUSED(boxId);
    return false;
#endif
}

#ifdef USE_RX_INPUT_BACKUP
// Updated together with the modes, so it always describes the values they were read from.
// Between a link change and the next mode update, the modes are still the old ones.
static void updateModeSwitchMissing(void)
{
    const bool backupInControl = rxIsBackupInControl();

    if (!backupInControl && !rxIsReceivingSignal()) {
        // No link: the channels hold what the last receiver left in them
        return;
    }

    memset(&modeSwitchMissingMask, 0, sizeof(modeSwitchMissingMask));

    if (!backupInControl) {
        return;
    }

    for (int i = 0; i < activeMacCount; i++) {
        const modeActivationCondition_t *mac = modeActivationConditions(activeMacArray[i]);

        if (mac->modeId < CHECKBOX_ITEM_COUNT && isAuxChannelValid(mac->auxChannelIndex) && isRangeUsable(&mac->range) &&
            !rxIsChannelFromBackup(mac->auxChannelIndex + CONTROL_CHANNEL_COUNT)) {
            bitArraySet(&modeSwitchMissingMask, mac->modeId);
        }
    }

    for (int i = 0; i < activeLinkedMacCount; i++) {
        const modeActivationCondition_t *mac = modeActivationConditions(activeLinkedMacArray[i]);

        if (bitArrayGet(&modeSwitchMissingMask, mac->linkedTo)) {
            bitArraySet(&modeSwitchMissingMask, mac->modeId);
        }
    }
}
#endif

/*
 *  updateMasksForMac:
 *
 *  The following are the possible logic states at each MAC update:
 *      AND     NEW
 *      ---     ---
 *       F       F      - no previous AND macs evaluated, no previous active OR macs
 *       F       T      - at least 1 previous active OR mac (***this state is latched True***)
 *       T       F      - all previous AND macs active, no previous active OR macs
 *       T       T      - at least 1 previous inactive AND mac, no previous active OR macs
 */
void updateMasksForMac(const modeActivationCondition_t *mac, boxBitmask_t *andMask, boxBitmask_t *newMask, bool bActive)
{
    if (bitArrayGet(andMask, mac->modeId) || !bitArrayGet(newMask, mac->modeId)) {
        bool bAnd = mac->modeLogic == MODELOGIC_AND;

        if (!bAnd) {    // OR mac
            if (bActive) {
                bitArrayClr(andMask, mac->modeId);
                bitArraySet(newMask, mac->modeId);
            }
        } else {        // AND mac
            bitArraySet(andMask, mac->modeId);
            if (!bActive) {
                bitArraySet(newMask, mac->modeId);
            }
        }
    }
}

void updateActivatedModes(void)
{
    boxBitmask_t newMask, andMask;
    memset(&andMask, 0, sizeof(andMask));
    memset(&newMask, 0, sizeof(newMask));

    // determine which conditions set/clear the mode
    for (int i = 0; i < activeMacCount; i++) {
        const modeActivationCondition_t *mac = modeActivationConditions(activeMacArray[i]);

        if (mac->modeId < CHECKBOX_ITEM_COUNT) {
            bool bActive = isRangeActive(mac->auxChannelIndex, &mac->range);
            updateMasksForMac(mac, &andMask, &newMask, bActive);
        }
    }

    // Update linked modes
    for (int i = 0; i < activeLinkedMacCount; i++) {
        const modeActivationCondition_t *mac = modeActivationConditions(activeLinkedMacArray[i]);
        bool bActive = bitArrayGet(&andMask, mac->linkedTo) != bitArrayGet(&newMask, mac->linkedTo);

        updateMasksForMac(mac, &andMask, &newMask, bActive);
    }

    bitArrayXor(&newMask, sizeof(newMask), &newMask, &andMask);

    if (ARMING_FLAG(ARMED)) {
        clearModeOverride();
    }
    else if (isModeOverrideActive()) {
        for (unsigned i = 0; i < ARRAYLEN(newMask.bits); i++) {
            newMask.bits[i] |= modeOverrideMask.bits[i];
        }
    }

    rcModeUpdate(&newMask);

#ifdef USE_RX_INPUT_BACKUP
    updateModeSwitchMissing();
#endif
}

// Only modes that are useful on the bench and harmless to force. ARM, FAILSAFE and the
// switch actions (blackbox erase, beepers, camera) can never be forced.
bool isModeOverrideAllowed(boxId_e boxId)
{
    switch (boxId) {
        case BOXANGLE:
        case BOXATTHOLD:
        case BOXPASSTHROUGH:
        case BOXMANUAL:
            return true;
        default:
            return false;
    }
}

bool setModeOverride(const boxBitmask_t *mask, uint16_t timeoutMs)
{
    if (ARMING_FLAG(ARMED)) {
        return false;
    }
    for (int i = 0; i < CHECKBOX_ITEM_COUNT; i++) {
        if (bitArrayGet(mask, i) && !isModeOverrideAllowed(i)) {
            return false;
        }
    }

    modeOverrideMask = *mask;
    modeOverrideSet = true;
    modeOverrideExpiryMs = OVERRIDE_EXPIRY_MS(millis(), timeoutMs);
    return true;
}

void clearModeOverride(void)
{
    memset(&modeOverrideMask, 0, sizeof(modeOverrideMask));
    modeOverrideSet = false;
}

bool isModeOverrideActive(void)
{
    if (modeOverrideSet && OVERRIDE_EXPIRED(millis(), modeOverrideExpiryMs)) {
        clearModeOverride();
    }
    return modeOverrideSet;
}

// True while the override is forcing this mode on (and has not lapsed). Only possible on the
// bench: the override is refused and cleared while armed.
bool isModeOverrideForcing(boxId_e boxId)
{
    return isModeOverrideActive() && bitArrayGet(&modeOverrideMask, boxId);
}

// Returns the forced modes and the time left before they lapse (0 when none are forced).
uint16_t getModeOverride(boxBitmask_t *mask)
{
    if (!isModeOverrideActive()) {
        memset(mask, 0, sizeof(*mask));
        return 0;
    }
    *mask = modeOverrideMask;
    return modeOverrideExpiryMs - millis();
}

bool isModeActivationConditionPresent(boxId_e modeId)
{
    for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        const modeActivationCondition_t *mac = modeActivationConditions(i);

        if (mac->modeId == modeId && (isRangeUsable(&mac->range) || mac->linkedTo)) {
            return true;
        }
    }

    return false;
}

bool isModeActivationConditionLinked(boxId_e modeId)
{
    for (int i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        const modeActivationCondition_t *mac = modeActivationConditions(i);

        if (mac->modeId == modeId && mac->linkedTo != 0) {
            return true;
        }
    }

    return false;
}

void removeModeActivationCondition(const boxId_e modeId)
{
    unsigned offset = 0;
    for (unsigned i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        modeActivationCondition_t *mac = modeActivationConditionsMutable(i);

        if (mac->modeId == modeId && !offset) {
            offset++;
        }

        if (offset) {
            while (i + offset < MAX_MODE_ACTIVATION_CONDITION_COUNT && modeActivationConditions(i + offset)->modeId == modeId) {
                offset++;
            }

            if (i + offset < MAX_MODE_ACTIVATION_CONDITION_COUNT) {
                memcpy(mac, modeActivationConditions(i + offset), sizeof(modeActivationCondition_t));
            } else {
                memset(mac, 0, sizeof(modeActivationCondition_t));
            }
        }
    }
}

bool isModeActivationConditionConfigured(const modeActivationCondition_t *mac, const modeActivationCondition_t *emptyMac)
{
    if (memcmp(mac, emptyMac, sizeof(*emptyMac))) {
        return true;
    } else {
        return false;
    }
}

// Build the list of used modeActivationConditions indices
// We can then use this to speed up processing by only evaluating used conditions
void analyzeModeActivationConditions(void)
{
    modeActivationCondition_t emptyMac;
    memset(&emptyMac, 0, sizeof(emptyMac));

    activeMacCount = 0;
    activeLinkedMacCount = 0;

    for (uint8_t i = 0; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++) {
        const modeActivationCondition_t *mac = modeActivationConditions(i);
        if (mac->linkedTo) {
            activeLinkedMacArray[activeLinkedMacCount++] = i;
        } else if (isModeActivationConditionConfigured(mac, &emptyMac)) {
            activeMacArray[activeMacCount++] = i;
        }
    }
#ifdef USE_PINIOBOX
    pinioBoxTaskControl();
#endif
}
