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

#pragma once

// Bookkeeping for the RP2 PWM slices shared by the motor, servo, beeper and
// gyro clock outputs. No pico-sdk dependency, so it is unit tested on the host
// (src/test/unit/pwm_slice_pico_unittest.cc).
//
// A slice has one counter (clkdiv, wrap) and two compare channels. Several
// GPIOs map to the same slice and channel (e.g. 0 and 16), so two outputs can
// only be used together if they are on different channels and run at the same
// rate.

#include <stdbool.h>
#include <stdint.h>

#define PICO_PWM_SLICE_COUNT    12              // RP2350: 8 on GPIO 0-31, 4 on GPIO 32-47
#define PICO_PWM_CHANNEL_A      (1 << 0)
#define PICO_PWM_CHANNEL_B      (1 << 1)
#define PICO_PWM_CHANNEL(n)     (1 << (n))
#define PICO_PWM_SLICE_ALL      (PICO_PWM_CHANNEL_A | PICO_PWM_CHANNEL_B)

// Largest wrap that still leaves a compare level for 100% duty cycle
#define PICO_PWM_TOP_MAX        0xfffe

typedef struct picoPwmTiming_s {
    uint16_t clkdiv;        // integer divider, 1..255
    uint16_t wrap;          // counter top, period is wrap + 1 ticks
    float ticksPerUs;
} picoPwmTiming_t;

typedef enum {
    PICO_PWM_CLAIM_REFUSED = 0,     // channel in use, or the slice runs at another rate
    PICO_PWM_CLAIM_FIRST,           // slice was free: the caller sets up its counter
    PICO_PWM_CLAIM_SHARED,          // slice already runs with this timing: only set the level
} picoPwmClaim_e;

// The finest timing with a whole period inside the 16 bit counter
picoPwmTiming_t picoPwmTimingForRate(uint32_t clockHz, uint32_t rateHz);

// Compare level of a pulse, limited to what the counter can hold. 0 for NaN.
uint16_t picoPwmPulseLevel(const picoPwmTiming_t *timing, float pulseUs);

// Reserves channels (PICO_PWM_CHANNEL_*, or PICO_PWM_SLICE_ALL for an output
// that starts and stops the counter) until the next reset.
picoPwmClaim_e picoPwmSliceClaim(uint8_t slice, uint8_t channels, uint16_t clkdiv, uint16_t wrap);

// Forgets all claims (unit tests)
void picoPwmSliceReleaseAll(void);
