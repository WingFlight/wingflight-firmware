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

/*
 * Base mode: DAMPED or RATE
 *
 * With no MANUAL, PASSTHROUGH or leveling mode active the aircraft flies its base mode:
 *
 *  - DAMPED (the default): the stick moves the surface through the throw (getThrowSetpoint()),
 *    and the gyro only damps rotation, P on the gyro and D, capped by gyro_authority. No I, so
 *    trims and flaps work as on an aircraft without a gyro.
 *  - RATE (on demand): the stick is a rate command, P/I/D/F/B as before, with F taken from the
 *    throw.
 *
 * RATE is selected with the RATE switch, or with rate_default on and the switch off. It is only
 * flown while the flaps are retracted: RATE's I-term would take a deployed flap's pitching moment
 * and trim change for a disturbance and hold against it, and give it back as a bump on retracting.
 * The flap channel is the input of the flap compensation mixer rule(s) unless set explicitly.
 * While flaps block RATE the FC flies DAMPED and RATE_MODE is off; pidApplyMode1() fades between
 * the two.
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#include "common/maths.h"

#include "fc/rc.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "flight/mixer.h"

#include "io/beeper.h"

#include "pg/base_mode.h"
#include "pg/mixer.h"

#include "rx/rx.h"

#include "base_mode.h"


static bool rateBlocked;


// Mixer input of an RC channel (1-based), or -1. CH1-18 are contiguous from
// MIXER_IN_RC_CHANNEL_ROLL, CH19-24 follow the thrust-vector inputs (see mixerUpdateInputs()).
static int rcChannelInput(int channel)
{
    if (channel < 1 || channel > MAX_SUPPORTED_RC_CHANNEL_COUNT)
        return -1;

    return (channel <= 18) ? MIXER_IN_RC_CHANNEL_ROLL + channel - 1 : MIXER_IN_RC_CHANNEL_19 + channel - 19;
}

static bool isRcChannelInput(int input)
{
    return (input >= MIXER_IN_RC_CHANNEL_ROLL && input <= MIXER_IN_RC_CHANNEL_18) ||
           (input >= MIXER_IN_RC_CHANNEL_19 && input <= MIXER_IN_RC_CHANNEL_24);
}

int baseModeFlapInput(void)
{
    const uint8_t channel = baseModeConfig()->flap_channel;

    if (channel == FLAP_CHANNEL_NONE)
        return -1;

    if (channel != FLAP_CHANNEL_AUTO)
        return rcChannelInput(channel);

    // The flap channel drives the flap compensation rule(s): the setup wizard tags them, and
    // they read the same channel as the flaps
    for (int i = 0; i < MIXER_RULE_COUNT; i++) {
        const mixerRule_t *rule = mixerRules(i);
        if (rule->oper != MIXER_OP_NUL && rule->role == MIXER_RULE_ROLE_FLAP_COMPENSATION &&
            isRcChannelInput(rule->input)) {
            return rule->input;
        }
    }

    return -1;
}

// RC channel index (0-based) of a mixer RC channel input
static int inputChannelIndex(int input)
{
    return (input <= MIXER_IN_RC_CHANNEL_18) ? input - MIXER_IN_RC_CHANNEL_ROLL : 18 + input - MIXER_IN_RC_CHANNEL_19;
}

// Flap channel position, percent -100..100, or 0 without a flap channel. Worked out from this RX
// frame's channel command the way mixerUpdateInputs() does (rcCommand / 500 within the input's
// limits), not read back from the mixer, which still holds the previous frame: baseModeUpdate()
// runs right after updateRcCommands(), before the mixer applies the new frame, so RATE is taken
// away in the same frame the flaps start to move.
float baseModeFlapPosition(void)
{
    const int input = baseModeFlapInput();

    if (input < 0)
        return 0;

    const mixerInput_t *limits = mixerInputs(input);
    const float value = rcCommand[inputChannelIndex(input)] / 500.0f;

    if (!isfinitef(value))
        return 0;

    return constrainf(value, limits->min / 1000.0f, limits->max / 1000.0f) * 100.0f;
}

bool baseModeFlapsDeployed(void)
{
    if (baseModeFlapInput() < 0)
        return false;

    const float threshold = constrain(baseModeConfig()->flap_threshold, FLAP_THRESHOLD_MIN, FLAP_THRESHOLD_MAX);

    return fabsf(baseModeFlapPosition() - baseModeConfig()->flap_retracted) > threshold;
}

bool baseModeRateSelected(void)
{
    const bool rateSwitch = IS_RC_MODE_ACTIVE(BOXRATE);

    return baseModeConfig()->rate_default ? !rateSwitch : rateSwitch;
}

bool baseModeRateBlocked(void)
{
    return rateBlocked;
}

void baseModeUpdate(void)
{
    const bool selected = baseModeRateSelected();
    const bool blocked = selected && baseModeFlapsDeployed();

    const bool newlyBlocked = blocked && !rateBlocked;
    rateBlocked = blocked;

    if (selected && !blocked) {
        ENABLE_FLIGHT_MODE(RATE_MODE);
    } else {
        DISABLE_FLIGHT_MODE(RATE_MODE);
    }

    // Tell the pilot once when the flaps take RATE away (three beeps), not on every update. After
    // the flag update: clearing RATE_MODE requests the one mode-change beep, and a confirmation
    // beep request replaces the one before it.
    if (newlyBlocked && ARMING_FLAG(ARMED)) {
        beeperConfirmationBeeps(3);
    }
}
