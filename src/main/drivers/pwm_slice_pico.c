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

#include "common/maths.h"

#include "drivers/pwm_slice_pico.h"

typedef struct picoPwmSlice_s {
    uint8_t channels;       // claimed channels, 0 = free
    uint16_t clkdiv;
    uint16_t wrap;
} picoPwmSlice_t;

static picoPwmSlice_t picoPwmSlices[PICO_PWM_SLICE_COUNT];

picoPwmTiming_t picoPwmTimingForRate(uint32_t clockHz, uint32_t rateHz)
{
    picoPwmTiming_t timing;

    if (rateHz == 0) {
        rateHz = 1;
    }

    const uint32_t ticks = clockHz / rateHz;
    const uint32_t clkdiv = constrain((ticks + PICO_PWM_TOP_MAX) / (PICO_PWM_TOP_MAX + 1), 1, 255);
    const uint32_t period = constrain((ticks + clkdiv / 2) / clkdiv, 1, PICO_PWM_TOP_MAX + 1);

    timing.clkdiv = clkdiv;
    timing.wrap = period - 1;
    timing.ticksPerUs = (float)clockHz / (float)clkdiv * 1e-6f;

    return timing;
}

uint16_t picoPwmPulseLevel(const picoPwmTiming_t *timing, float pulseUs)
{
    if (!isfinitef(pulseUs) || pulseUs <= 0) {
        return 0;
    }

    const float level = pulseUs * timing->ticksPerUs;

    return (level >= PICO_PWM_TOP_MAX) ? PICO_PWM_TOP_MAX : lrintf(level);
}

picoPwmClaim_e picoPwmSliceClaim(uint8_t slice, uint8_t channels, uint16_t clkdiv, uint16_t wrap)
{
    if (slice >= PICO_PWM_SLICE_COUNT || channels == 0) {
        return PICO_PWM_CLAIM_REFUSED;
    }

    picoPwmSlice_t *used = &picoPwmSlices[slice];

    if (used->channels == 0) {
        used->channels = channels;
        used->clkdiv = clkdiv;
        used->wrap = wrap;
        return PICO_PWM_CLAIM_FIRST;
    }

    if ((used->channels & channels) || used->clkdiv != clkdiv || used->wrap != wrap) {
        return PICO_PWM_CLAIM_REFUSED;
    }

    used->channels |= channels;

    return PICO_PWM_CLAIM_SHARED;
}

void picoPwmSliceReleaseAll(void)
{
    memset(picoPwmSlices, 0, sizeof(picoPwmSlices));
}
