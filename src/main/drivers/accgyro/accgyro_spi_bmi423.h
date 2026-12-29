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

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "drivers/accgyro/accgyro.h"
#include "drivers/bus_spi.h"

// CHIP_ID.chip_id of the BMI423 (BST-BMI423-DS002, register 0x00)
#define BMI423_CHIP_ID_CONST                (0xAB)

uint8_t bmi423SpiDetect(const extDevice_t *dev);
bool bmi423SpiAccDetect(accDev_t *acc);
bool bmi423SpiGyroDetect(gyroDev_t *gyro);
