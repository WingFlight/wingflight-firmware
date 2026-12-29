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

// Servo PWM outputs driven from the RP2 PWM slices (there is no
// timerHardware_t/timerAllocate() on PICO). Called only from flight/servos.c.

#include "drivers/io_types.h"

// Sets up S1 up to the first output without a pin, or whose PWM channel is
// already in use (GPIO n and n + 16 share one). Returns the number of outputs.
uint8_t picoServoDevInit(const ioTag_t *ioTags, uint32_t rateHz);

// First servo on the same slice, for MSP2_WING_SERVO_TIMING
uint8_t picoServoGetTimerGroup(uint8_t index);

// pulseUs is the pulse width in microseconds
void picoServoWrite(uint8_t index, float pulseUs);

void picoServoShutdown(void);
