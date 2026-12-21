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
 * RATE is selected with the RATE switch, or with rate_default on and the switch off.
 * pidApplyMode1() fades between the two.
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#include "fc/rc_modes.h"
#include "fc/runtime_config.h"

#include "pg/base_mode.h"

#include "base_mode.h"


bool baseModeRateSelected(void)
{
    const bool rateSwitch = IS_RC_MODE_ACTIVE(BOXRATE);

    return baseModeConfig()->rate_default ? !rateSwitch : rateSwitch;
}

void baseModeUpdate(void)
{
    if (baseModeRateSelected()) {
        ENABLE_FLIGHT_MODE(RATE_MODE);
    } else {
        DISABLE_FLIGHT_MODE(RATE_MODE);
    }
}
