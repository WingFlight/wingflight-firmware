/*
 * This file is part of Wingflight.
 *
 * Wingflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Wingflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#if defined(PICO) && defined(USE_SERVOS)

#include "drivers/io.h"
#include "drivers/io_impl.h"
#include "drivers/pwm_servo_pico.h"
#include "drivers/pwm_slice_pico.h"
#include "drivers/resource.h"

#include "pg/servos.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"

#include "platform/pwm.h"

static picoPwmOutput_t picoPwmServos[MAX_SUPPORTED_PWM_SERVOS];
static picoPwmTiming_t servoTiming;     // every servo runs at the one servo_pwm_rate

uint8_t picoServoDevInit(const ioTag_t *ioTags, uint32_t rateHz)
{
    memset(picoPwmServos, 0, sizeof(picoPwmServos));

    servoTiming = picoPwmTimingForRate(clock_get_hz(clk_sys), rateHz);

    uint8_t index;
    for (index = 0; index < MAX_SUPPORTED_PWM_SERVOS && ioTags[index]; index++) {
        const IO_t io = IOGetByTag(ioTags[index]);
        if (!io) {
            break;
        }

        const uint8_t pin = IO_PINBYTAG(ioTags[index]);
        const uint8_t slice = pwm_gpio_to_slice_num(pin);
        const uint8_t channel = pwm_gpio_to_channel(pin);

        const picoPwmClaim_e claim = picoPwmSliceClaim(slice, PICO_PWM_CHANNEL(channel), servoTiming.clkdiv, servoTiming.wrap);
        if (claim == PICO_PWM_CLAIM_REFUSED) {
            break;
        }

        IOInit(io, OWNER_SERVO, RESOURCE_INDEX(index));

        // pwm_init() clears both compare levels of the slice, so it only runs
        // for the first servo on it, and before the level is set
        if (claim == PICO_PWM_CLAIM_FIRST) {
            pwm_config config = pwm_get_default_config();
            pwm_config_set_clkdiv_int(&config, servoTiming.clkdiv);
            pwm_config_set_wrap(&config, servoTiming.wrap);
            pwm_init(slice, &config, true);
        }

        picoPwmServos[index].slice = slice;
        picoPwmServos[index].channel = channel;
        picoPwmServos[index].sliceHead = (claim == PICO_PWM_CLAIM_FIRST);
        picoPwmServos[index].initialised = true;

        // Hold the center until the first update
        picoServoWrite(index, servoParams(index)->mid);
        gpio_set_function(pin, GPIO_FUNC_PWM);
    }

    return index;
}

uint8_t picoServoGetTimerGroup(uint8_t index)
{
    for (uint8_t i = 0; i < index && i < MAX_SUPPORTED_PWM_SERVOS; i++) {
        if (picoPwmServos[i].initialised && picoPwmServos[i].slice == picoPwmServos[index].slice) {
            return i;
        }
    }
    return index;
}

void picoServoWrite(uint8_t index, float pulseUs)
{
    // Called for every logical servo, including those that only go out on a bus
    if (index >= MAX_SUPPORTED_PWM_SERVOS || !picoPwmServos[index].initialised) {
        return;
    }

    // Latched at the next wrap, so a running pulse is never cut short
    pwm_set_chan_level(picoPwmServos[index].slice, picoPwmServos[index].channel, picoPwmPulseLevel(&servoTiming, pulseUs));
}

void picoServoShutdown(void)
{
    for (int index = 0; index < MAX_SUPPORTED_PWM_SERVOS; index++) {
        if (picoPwmServos[index].initialised) {
            pwm_set_chan_level(picoPwmServos[index].slice, picoPwmServos[index].channel, 0);
            picoPwmServos[index].initialised = false;
        }
    }
}

#endif // defined(PICO) && defined(USE_SERVOS)
