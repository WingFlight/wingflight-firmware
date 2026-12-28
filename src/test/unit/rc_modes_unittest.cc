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

#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <initializer_list>

extern "C" {
#include "platform.h"

#include "common/bitarray.h"

#include "pg/pg.h"
#include "pg/modes.h"

#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "rx/rx.h"
}

#include "gtest/gtest.h"

static timeUs_t nowUs;
static bool mainLinkUp;
static bool backupInControl;
static int backupChannels;

extern "C" {
float rcInput[MAX_SUPPORTED_RC_CHANNEL_COUNT];
uint8_t armingFlags;
timeUs_t micros(void) { return nowUs; }
timeMs_t millis(void) { return nowUs / 1000; }
void pinioBoxTaskControl(void) {}
bool rxIsReceivingSignal(void) { return mainLinkUp; }
bool rxIsBackupInControl(void) { return backupInControl; }
bool rxIsChannelFromBackup(uint8_t channel) { return backupInControl && channel < backupChannels; }
}

class RcModesTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        for (auto &v : rcInput) v = 1500;
        nowUs = 10 * 1000 * 1000;   // well past the sticky-mode boot delay
        macCount = 0;
        armingFlags = 0;
        mainLinkUp = true;
        backupInControl = false;
        backupChannels = 16;
        clearModeOverride();
        boxBitmask_t none;
        memset(&none, 0, sizeof(none));
        rcModeUpdate(&none);
        analyze();
    }

    // Add a range condition: mode active while aux channel is in [start, end) steps
    int addRange(boxId_e mode, uint8_t aux, int8_t start, int8_t end, uint8_t logic = MODELOGIC_OR)
    {
        modeActivationCondition_t *mac = modeActivationConditionsMutable(macCount);
        mac->modeId = mode;
        mac->auxChannelIndex = aux;
        mac->range.startStep = start;
        mac->range.endStep = end;
        mac->modeLogic = logic;
        mac->linkedTo = 0;
        return macCount++;
    }

    int addLink(boxId_e mode, boxId_e linkedTo)
    {
        modeActivationCondition_t *mac = modeActivationConditionsMutable(macCount);
        mac->modeId = mode;
        mac->linkedTo = linkedTo;
        mac->modeLogic = MODELOGIC_OR;
        return macCount++;
    }

    void analyze() { analyzeModeActivationConditions(); }

    void setAux(int aux, float value) { rcInput[CONTROL_CHANNEL_COUNT + aux] = value; }

    bool update(boxId_e mode)
    {
        updateActivatedModes();
        return IS_RC_MODE_ACTIVE(mode);
    }

    int macCount;
};

TEST_F(RcModesTest, StepConversion)
{
    EXPECT_EQ(1500, STEP_TO_CHANNEL_VALUE(0));
    EXPECT_EQ(1000, STEP_TO_CHANNEL_VALUE(-100));
    EXPECT_EQ(2000, STEP_TO_CHANNEL_VALUE(100));
    EXPECT_EQ(-100, CHANNEL_VALUE_TO_STEP(1000));
    EXPECT_EQ(50, CHANNEL_VALUE_TO_STEP(1750));
}

TEST_F(RcModesTest, NoConditionsNoModes)
{
    setAux(0, 2000);
    updateActivatedModes();
    for (int i = 0; i < CHECKBOX_ITEM_COUNT; i++)
        EXPECT_FALSE(IS_RC_MODE_ACTIVE((boxId_e)i)) << "mode " << i;
}

TEST_F(RcModesTest, RangeIsHalfOpen)
{
    addRange(BOXARM, 0, 50, 100);   // 1750 .. 2000
    analyze();

    setAux(0, 1500);
    EXPECT_FALSE(update(BOXARM));
    setAux(0, 1749);
    EXPECT_FALSE(update(BOXARM));
    setAux(0, 1750);
    EXPECT_TRUE(update(BOXARM));
    setAux(0, 1999);
    EXPECT_TRUE(update(BOXARM));
    setAux(0, 2000);
    EXPECT_FALSE(update(BOXARM));
}

TEST_F(RcModesTest, UnusableRangeNeverActive)
{
    // start must be below end, and both within +-125 steps
    addRange(BOXANGLE, 0, 50, 50);
    addRange(BOXHORIZON, 1, 60, 20);
    analyze();

    setAux(0, 1750);
    setAux(1, 1700);
    updateActivatedModes();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXHORIZON));

    channelRange_t r = { -126, 0 };
    EXPECT_FALSE(isRangeUsable(&r));
    r = { -125, 125 };
    EXPECT_TRUE(isRangeUsable(&r));
}

TEST_F(RcModesTest, InvalidChannelNeverActive)
{
    // 255 is what the Configurator saved for a range left on AUTO
    const channelRange_t full = { -125, 125 };
    EXPECT_TRUE(isRangeActive(MAX_AUX_CHANNEL_COUNT - 1, &full));
    EXPECT_FALSE(isRangeActive(MAX_AUX_CHANNEL_COUNT, &full));
    EXPECT_FALSE(isRangeActive(255, &full));

    addRange(BOXRATE, 255, -125, 125);
    addRange(BOXANGLE, 0, -125, 125, MODELOGIC_AND);
    addRange(BOXANGLE, 255, -125, 125, MODELOGIC_AND);
    analyze();

    EXPECT_FALSE(update(BOXRATE));
    EXPECT_FALSE(update(BOXANGLE));
}

TEST_F(RcModesTest, ModesAreIndependent)
{
    addRange(BOXARM, 0, 50, 125);
    addRange(BOXANGLE, 1, 50, 125);
    analyze();

    setAux(0, 2000);
    setAux(1, 1000);
    updateActivatedModes();
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXARM));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));

    setAux(1, 2000);
    updateActivatedModes();
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
}

TEST_F(RcModesTest, OrLogic)
{
    addRange(BOXANGLE, 0, 50, 125);
    addRange(BOXANGLE, 1, 50, 125);
    analyze();

    setAux(0, 1000); setAux(1, 1000);
    EXPECT_FALSE(update(BOXANGLE));
    setAux(0, 2000); setAux(1, 1000);
    EXPECT_TRUE(update(BOXANGLE));
    setAux(0, 1000); setAux(1, 2000);
    EXPECT_TRUE(update(BOXANGLE));
    setAux(0, 2000); setAux(1, 2000);
    EXPECT_TRUE(update(BOXANGLE));
}

TEST_F(RcModesTest, AndLogic)
{
    addRange(BOXANGLE, 0, 50, 125, MODELOGIC_AND);
    addRange(BOXANGLE, 1, 50, 125, MODELOGIC_AND);
    analyze();

    setAux(0, 1000); setAux(1, 1000);
    EXPECT_FALSE(update(BOXANGLE));
    setAux(0, 2000); setAux(1, 1000);
    EXPECT_FALSE(update(BOXANGLE));
    setAux(0, 1000); setAux(1, 2000);
    EXPECT_FALSE(update(BOXANGLE));
    setAux(0, 2000); setAux(1, 2000);
    EXPECT_TRUE(update(BOXANGLE));
}

TEST_F(RcModesTest, OrOverridesAnd)
{
    // (aux0 AND aux1) OR aux2
    addRange(BOXANGLE, 0, 50, 125, MODELOGIC_AND);
    addRange(BOXANGLE, 1, 50, 125, MODELOGIC_AND);
    addRange(BOXANGLE, 2, 50, 125, MODELOGIC_OR);
    analyze();

    setAux(0, 2000); setAux(1, 1000); setAux(2, 1000);
    EXPECT_FALSE(update(BOXANGLE));
    setAux(2, 2000);
    EXPECT_TRUE(update(BOXANGLE));
    setAux(0, 1000);
    EXPECT_TRUE(update(BOXANGLE));
    setAux(2, 1000);
    EXPECT_FALSE(update(BOXANGLE));
}

TEST_F(RcModesTest, LinkedMode)
{
    addRange(BOXANGLE, 0, 50, 125);
    addLink(BOXBEEPERON, BOXANGLE);
    analyze();

    EXPECT_TRUE(isModeActivationConditionLinked(BOXBEEPERON));
    EXPECT_FALSE(isModeActivationConditionLinked(BOXANGLE));

    setAux(0, 1000);
    EXPECT_FALSE(update(BOXBEEPERON));
    setAux(0, 2000);
    EXPECT_TRUE(update(BOXBEEPERON));
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
}

TEST_F(RcModesTest, LinkedModeFollowsAndLogic)
{
    addRange(BOXANGLE, 0, 50, 125, MODELOGIC_AND);
    addRange(BOXANGLE, 1, 50, 125, MODELOGIC_AND);
    addLink(BOXBEEPERON, BOXANGLE);
    analyze();

    setAux(0, 2000); setAux(1, 1000);
    EXPECT_FALSE(update(BOXBEEPERON));
    setAux(1, 2000);
    EXPECT_TRUE(update(BOXBEEPERON));
}

// Wingflight has no PARALYZE (BOXPARALYZE is a reserved slot). Its setup tools force
// modes over MSP instead (MSP2_WING_SET_MODE_OVERRIDE): tested here.

static boxBitmask_t maskOf(std::initializer_list<boxId_e> boxes)
{
    boxBitmask_t mask;
    memset(&mask, 0, sizeof(mask));
    for (boxId_e box : boxes) {
        bitArraySet(&mask, box);
    }
    return mask;
}

TEST_F(RcModesTest, OverrideAddsModesOnTopOfTheSwitches)
{
    addRange(BOXATTHOLD, 0, 50, 125);
    analyze();
    setAux(0, 2000);

    const boxBitmask_t mask = maskOf({BOXANGLE});
    ASSERT_TRUE(setModeOverride(&mask, 5000));
    updateActivatedModes();
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXANGLE));
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXATTHOLD));
    EXPECT_TRUE(isModeOverrideForcing(BOXANGLE));
    EXPECT_FALSE(isModeOverrideForcing(BOXATTHOLD));
}

TEST_F(RcModesTest, OverrideOnlyForcesBenchSafeModes)
{
    for (boxId_e box : {BOXANGLE, BOXATTHOLD, BOXPASSTHROUGH, BOXMANUAL}) {
        const boxBitmask_t mask = maskOf({box});
        EXPECT_TRUE(setModeOverride(&mask, 1000)) << "box " << box;
    }
    // Never ARM or FAILSAFE, and nothing at all if one mode in the set is not allowed
    for (boxId_e box : {BOXARM, BOXFAILSAFE, BOXBEEPERON}) {
        clearModeOverride();
        const boxBitmask_t mask = maskOf({BOXANGLE, box});
        EXPECT_FALSE(setModeOverride(&mask, 1000)) << "box " << box;
        EXPECT_FALSE(isModeOverrideActive());
    }
}

TEST_F(RcModesTest, OverrideRefusedAndClearedWhileArmed)
{
    const boxBitmask_t mask = maskOf({BOXANGLE});

    armingFlags = ARMED;
    EXPECT_FALSE(setModeOverride(&mask, 5000));
    EXPECT_FALSE(isModeOverrideActive());

    // Set on the bench, then armed: the next update drops it
    armingFlags = 0;
    ASSERT_TRUE(setModeOverride(&mask, 5000));
    armingFlags = ARMED;
    updateActivatedModes();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXANGLE));
    EXPECT_FALSE(isModeOverrideActive());
}

TEST_F(RcModesTest, OverrideLapsesAfterItsTimeout)
{
    const boxBitmask_t mask = maskOf({BOXMANUAL});
    ASSERT_TRUE(setModeOverride(&mask, 2000));

    boxBitmask_t forced;
    EXPECT_EQ(2000, getModeOverride(&forced));
    EXPECT_TRUE(bitArrayGet(&forced, BOXMANUAL));

    nowUs += 1999 * 1000;
    updateActivatedModes();
    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXMANUAL));

    nowUs += 1000;
    updateActivatedModes();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXMANUAL));
    EXPECT_EQ(0, getModeOverride(&forced));
    EXPECT_FALSE(bitArrayGet(&forced, BOXMANUAL));
}

TEST_F(RcModesTest, OverrideTimeoutIsClamped)
{
    // A client can't hold a mode for ever, nor drop it before it can be refreshed
    const boxBitmask_t mask = maskOf({BOXANGLE});
    boxBitmask_t forced;

    ASSERT_TRUE(setModeOverride(&mask, 0));
    EXPECT_EQ(OVERRIDE_TIMEOUT_MIN_MS, getModeOverride(&forced));

    ASSERT_TRUE(setModeOverride(&mask, UINT16_MAX));
    EXPECT_EQ(OVERRIDE_TIMEOUT_MAX_MS, getModeOverride(&forced));
}

TEST_F(RcModesTest, OverrideCanBeCleared)
{
    const boxBitmask_t mask = maskOf({BOXPASSTHROUGH});
    ASSERT_TRUE(setModeOverride(&mask, 5000));
    clearModeOverride();
    updateActivatedModes();
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXPASSTHROUGH));
    EXPECT_FALSE(isModeOverrideActive());
}

TEST_F(RcModesTest, ConditionPresent)
{
    addRange(BOXANGLE, 0, 50, 125);
    addRange(BOXHORIZON, 1, 50, 50);   // unusable
    addLink(BOXBEEPERON, BOXANGLE);

    EXPECT_TRUE(isModeActivationConditionPresent(BOXANGLE));
    EXPECT_FALSE(isModeActivationConditionPresent(BOXHORIZON));
    EXPECT_TRUE(isModeActivationConditionPresent(BOXBEEPERON));
    EXPECT_FALSE(isModeActivationConditionPresent(BOXRESCUE));
}

TEST_F(RcModesTest, RemoveCondition)
{
    addRange(BOXARM, 0, 50, 125);
    addRange(BOXANGLE, 1, 50, 125);
    addRange(BOXANGLE, 2, 50, 125);
    addRange(BOXHORIZON, 3, 50, 125);

    removeModeActivationCondition(BOXANGLE);

    // All conditions for the mode are gone and the rest are compacted
    EXPECT_FALSE(isModeActivationConditionPresent(BOXANGLE));
    EXPECT_EQ(BOXARM, modeActivationConditions(0)->modeId);
    EXPECT_EQ(BOXHORIZON, modeActivationConditions(1)->modeId);
    EXPECT_EQ(3, modeActivationConditions(1)->auxChannelIndex);

    modeActivationCondition_t empty;
    memset(&empty, 0, sizeof(empty));
    for (int i = 2; i < MAX_MODE_ACTIVATION_CONDITION_COUNT; i++)
        EXPECT_FALSE(isModeActivationConditionConfigured(modeActivationConditions(i), &empty)) << "slot " << i;
}

TEST_F(RcModesTest, RcModeUpdateSetsMask)
{
    boxBitmask_t mask;
    memset(&mask, 0, sizeof(mask));
    bitArraySet(&mask, BOXFAILSAFE);
    rcModeUpdate(&mask);

    EXPECT_TRUE(IS_RC_MODE_ACTIVE(BOXFAILSAFE));
    EXPECT_FALSE(IS_RC_MODE_ACTIVE(BOXARM));
}

TEST_F(RcModesTest, SwitchMissingOnlyOnABackupWithoutItsChannel)
{
    addRange(BOXARM, 0, 50, 125);
    addRange(BOXGOVERNOR, 13, 50, 125);     // channel 19
    addLink(BOXBEEPERON, BOXGOVERNOR);
    addRange(BOXHORIZON, 14, 50, 50);       // unusable
    addRange(BOXPASSTHROUGH, 255, 50, 125); // no channel picked
    analyze();

    updateActivatedModes();
    EXPECT_FALSE(isModeSwitchMissing(BOXGOVERNOR));

    mainLinkUp = false;
    backupInControl = true;
    updateActivatedModes();
    EXPECT_TRUE(isModeSwitchMissing(BOXGOVERNOR));
    EXPECT_TRUE(isModeSwitchMissing(BOXBEEPERON));
    EXPECT_FALSE(isModeSwitchMissing(BOXARM));
    EXPECT_FALSE(isModeSwitchMissing(BOXHORIZON));
    EXPECT_FALSE(isModeSwitchMissing(BOXPASSTHROUGH));

    backupChannels = 24;
    updateActivatedModes();
    EXPECT_FALSE(isModeSwitchMissing(BOXGOVERNOR));
    EXPECT_FALSE(isModeSwitchMissing(BOXBEEPERON));
}

TEST_F(RcModesTest, SwitchMissingFollowsTheModesNotTheLink)
{
    addRange(BOXGOVERNOR, 13, 50, 125);
    analyze();

    mainLinkUp = false;
    backupInControl = true;
    updateActivatedModes();
    EXPECT_TRUE(isModeSwitchMissing(BOXGOVERNOR));

    // Every link down: the channel still holds the backup's stick center
    backupInControl = false;
    updateActivatedModes();
    EXPECT_TRUE(isModeSwitchMissing(BOXGOVERNOR));

    // The main RX is back, but the modes haven't been read from it yet
    mainLinkUp = true;
    EXPECT_TRUE(isModeSwitchMissing(BOXGOVERNOR));
    updateActivatedModes();
    EXPECT_FALSE(isModeSwitchMissing(BOXGOVERNOR));
}
