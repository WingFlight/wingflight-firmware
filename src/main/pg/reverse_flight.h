/*
 * This file is part of Wingflight.
 *
 * Wingflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Wingflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
 */

#pragma once

#include "types.h"
#include "platform.h"

#include "pg/pg.h"

// Throttle stick mapping. NORMAL: 0..1 from rc_min_throttle to rc_max_throttle.
// BIDIRECTIONAL (4D): zero thrust at mid stick, forward above, reverse below.
typedef enum {
    THROTTLE_MODE_NORMAL = 0,
    THROTTLE_MODE_BIDIRECTIONAL,
    THROTTLE_MODE_COUNT
} throttleMode_e;

// When an axis' actuator reverses its effect in reverse flight, per axis (reverse_*_gyro).
// MOTION: a surface in the free airflow, it works the other way round once the aircraft
//         moves backwards (the gyro is off while thrust and motion disagree).
// THRUST: an actuator whose effect follows the thrust: a surface in the prop wash, or one
//         servo moving both a surface and the thrust line (a rudder linked to the gimbal,
//         a motor mounted on an elevon). Hands over to MOTION as the thrust fades out.
// NONE:   never reverses, e.g. differential thrust; the gyro fades in with the thrust.
typedef enum {
    REVERSE_GYRO_MOTION = 0,
    REVERSE_GYRO_THRUST,
    REVERSE_GYRO_NONE,
    REVERSE_GYRO_COUNT
} reverseGyroMode_e;

#define THROTTLE_DEADBAND_MAX               200     // us each side of centre
#define THROTTLE_REVERSE_HYSTERESIS_MAX     200     // % of the deadband
#define THROTTLE_REVERSE_LIMIT_MIN          10      // %
#define REVERSE_MOTOR_TIME_MIN              10      // ms
#define REVERSE_MOTOR_TIME_MAX              1000    // ms
#define REVERSE_TIME_CONSTANT_MIN           50      // ms
#define REVERSE_TIME_CONSTANT_MAX           5000    // ms
#define REVERSE_SURFACE_GAIN_MAX            300     // %
#define REVERSE_FADE_MIN                    1       // %
#define REVERSE_FADE_MAX                    50      // %
#define REVERSE_VARIO_CROSSOVER_MAX         200     // 0.1 m/s
#define REVERSE_VARIO_FADE_MIN              1       // 0.1 m/s
#define REVERSE_VARIO_FADE_MAX              100     // 0.1 m/s
#define ESC_NEUTRAL_MAX                     2000    // us, 0 = middle of min_throttle..max_throttle

// 4D / reverse flight: bidirectional throttle and the direction estimate that
// flips the stabilisation (flight/reverse_flight.c).
typedef struct reverseFlightConfig_s {
    uint8_t  throttle_mode;                 // throttleMode_e
    uint8_t  throttle_deadband;             // us each side of centre, motor stopped inside
    uint8_t  throttle_reverse_hysteresis;   // % of the deadband the stick must pass beyond it to flip direction
    uint8_t  throttle_reverse_limit;        // % of full thrust allowed in reverse
    uint16_t reverse_motor_time;            // ms, time constant of the ESC/motor/prop reversing
    uint16_t reverse_time_constant;         // ms, time constant of the aircraft's speed change
    uint16_t reverse_surface_gain;          // % surface authority while flying backwards
    uint8_t  reverse_fade;                  // % of full thrust/speed over which a factor fades in
    uint8_t  reverse_motor_dwell;           // ms the motor must rest at zero before it may reverse
    uint8_t  reverse_gyro[3];               // reverseGyroMode_e per axis (roll, pitch, yaw)
    uint8_t  reverse_stick[3];              // per axis: 1 = the stick reverses with the gyro
    uint16_t reverse_vario_crossover;       // 0.1 m/s nose-first where the surfaces flip in a vertical line with reverse thrust, 0 = off
    uint8_t  reverse_vario_fade;            // 0.1 m/s either side of the crossover over which the surface factor fades
    uint16_t esc_neutral;                   // us, zero-thrust pulse of a bidirectional PWM/OneShot ESC, 0 = middle of the motor range
} reverseFlightConfig_t;

PG_DECLARE(reverseFlightConfig_t, reverseFlightConfig);

// Pulse for a bidirectional PWM/OneShot motor command (-1..1), in the units of min_throttle /
// max_throttle. Zero thrust is esc_neutral when it lies inside the range, else the middle of it.
// Forward scales from the neutral to the maximum and reverse from the neutral to the minimum, so
// full command still reaches either end. The motor driver also sends it while disarmed, which is
// what a 3D ESC has to see at power-up to initialise.
static inline float reverseFlightBidirPulse(uint16_t escNeutral, float throttle, float minPulse, float maxPulse)
{
    float neutral = (minPulse + maxPulse) / 2;
    if (escNeutral > minPulse && escNeutral < maxPulse)
        neutral = escNeutral;
    if (throttle >= 0)
        return neutral + throttle * (maxPulse - neutral);
    return neutral + throttle * (neutral - minPulse);
}

#define REVERSE_AXES_MASK                   0x07    // bit 0 roll, 1 pitch, 2 yaw

// The axes with reverse_*_gyro THRUST, as a mask: what reverse_coupled_axes was. MSP and
// the blackbox header keep that byte for older readers.
uint8_t reverseFlightConfigThrustAxes(const reverseFlightConfig_t *config);
// From an older reader's mask: a set bit makes the axis THRUST, a cleared bit turns a THRUST
// axis back to MOTION (NONE stays).
void reverseFlightConfigSetThrustAxes(reverseFlightConfig_t *config, uint8_t mask);
// The axes with reverse_*_stick ON, as a mask
uint8_t reverseFlightConfigStickAxes(const reverseFlightConfig_t *config);
void reverseFlightConfigSetStickAxes(reverseFlightConfig_t *config, uint8_t mask);
