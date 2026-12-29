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

#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#ifdef USE_SERVOS

#include "build/build_config.h"

#include "common/curve.h"
#include "common/maths.h"

#include "config/config.h"
#include "config/config_reset.h"

#include "drivers/time.h"
#include "drivers/pwm_output.h"
#if defined(PICO)
#include "drivers/pwm_servo_pico.h"
#endif

#include "sensors/gyro.h"

#include "fc/runtime_config.h"

#include "flight/servos.h"
#include "flight/mixer.h"

#include "pg/servos.h"
#include "pg/servo_curve.h"
#include "pg/bus_servo.h"

#include "rx/rx.h"


// Servos are logical: servo N goes out on PWM output N where the board has one
// and on channel N of a bus output (SBUS, F.Bus) when one is set up. Both send
// the same finished output, worked out once in servoUpdate().
static FAST_DATA_ZERO_INIT uint8_t      servoPwmCount;      // servos with a PWM output: S1 to this
static FAST_DATA_ZERO_INIT uint8_t      servoCount;         // servos in use: the larger of PWM outputs and bus servos
static FAST_DATA_ZERO_INIT uint8_t      servoCountRefresh;  // loops left until servoCount is worked out again

static FAST_DATA_ZERO_INIT float        servoInput[MAX_SUPPORTED_SERVOS];
static FAST_DATA_ZERO_INIT float        servoOutput[MAX_SUPPORTED_SERVOS];

// The rate each PWM output runs at (servo_pwm_rate, as it was at boot) and
// the first output on its hardware timer, for MSP2_WING_SERVO_TIMING.
static uint16_t servoRunRate[MAX_SUPPORTED_SERVOS];
static uint8_t  servoTimerGroup[MAX_SUPPORTED_SERVOS];

static FAST_DATA_ZERO_INIT int16_t      servoOverride[MAX_SUPPORTED_SERVOS];

// Lapse time of an override set with a timeout (MSP_SET_SERVO_OVERRIDE with the
// optional timeout field). An override set without one stays until cleared.
static timeMs_t servoOverrideExpiryMs[MAX_SUPPORTED_SERVOS];
static bool     servoOverrideTimed[MAX_SUPPORTED_SERVOS];

// Servo probe (MSP2_WING_SET_SERVO_PROBE): holds a servo at mid + offset us,
// bypassing the mixer, scale, reverse, speed, curves and the min/max travel
// limits, so a setup tool can find the mechanical end stops without widening the
// stored limits. Only the signal range applies. Always has a timeout.
static int16_t  servoProbeOffset[MAX_SUPPORTED_SERVOS];
static timeMs_t servoProbeExpiryMs[MAX_SUPPORTED_SERVOS];
static bool     servoProbeActive[MAX_SUPPORTED_SERVOS];

#if !defined(PICO)
// STM32 timer-register path only; PICO writes PWM slices directly (see
// drivers/pwm_servo_pico.c) and has no timerChannel_t/ccr to hold here.
static FAST_DATA_ZERO_INIT float        servoResolution[MAX_SUPPORTED_SERVOS];
static FAST_DATA_ZERO_INIT timerChannel_t servoChannel[MAX_SUPPORTED_SERVOS];
#endif

// Whether a servo is sent anywhere: on a PWM output, a bus channel, or both.
bool isServoOutputInUse(uint8_t servo)
{
    return servo < servoCount;
}

uint8_t getServoCount(void)
{
    return servoCount;
}

uint8_t getPwmServoCount(void)
{
    return servoPwmCount;
}

/*
 * The bus channel counts can be changed while running, so the count is worked
 * out again every 256 loops rather than on every one (it searches the serial
 * port configuration), and straight away when MSP changes them.
 */
void servoUpdateCount(void)
{
    uint8_t count = servoPwmCount;
#if defined(USE_SBUS_OUTPUT) || defined(USE_FBUS_MASTER)
    count = MAX(count, getBusServoCount());
#endif
    servoCount = count;
}

uint16_t getServoRunRate(uint8_t servo)
{
    return (servo < servoPwmCount) ? servoRunRate[servo] : 0;
}

uint8_t getServoTimerGroup(uint8_t servo)
{
    return (servo < servoPwmCount) ? servoTimerGroup[servo] : servo;
}

uint16_t getServoOutput(uint8_t servo)
{
    if (servo >= MAX_SUPPORTED_SERVOS) {
        return 0;
    }
    return lrintf(servoOutput[servo]);
}

// The same in us without rounding, for outputs with a finer resolution (bus outputs)
float getServoOutputFloat(uint8_t servo)
{
    if (servo >= MAX_SUPPORTED_SERVOS) {
        return 0;
    }
    return servoOutput[servo];
}

bool hasServoOverride(uint8_t servo)
{
    if (servoOverrideTimed[servo] && OVERRIDE_EXPIRED(millis(), servoOverrideExpiryMs[servo])) {
        servoOverride[servo] = SERVO_OVERRIDE_OFF;
        servoOverrideTimed[servo] = false;
    }
    return (servoOverride[servo] >= SERVO_OVERRIDE_MIN && servoOverride[servo] <= SERVO_OVERRIDE_MAX);
}

static bool hasServoProbe(uint8_t servo)
{
    if (servo >= MAX_SUPPORTED_SERVOS || !servoProbeActive[servo]) {
        return false;
    }
    if (OVERRIDE_EXPIRED(millis(), servoProbeExpiryMs[servo])) {
        servoProbeActive[servo] = false;
        return false;
    }
    return true;
}

int16_t getServoOverride(uint8_t servo)
{
    return servoOverride[servo];
}

int16_t setServoOverride(uint8_t servo, int16_t val)
{
    servoOverrideTimed[servo] = false;
    return servoOverride[servo] = val;
}

void setServoOverrideTimed(uint8_t servo, int16_t val, uint16_t timeoutMs)
{
    servoOverride[servo] = val;
    servoOverrideExpiryMs[servo] = OVERRIDE_EXPIRY_MS(millis(), timeoutMs);
    servoOverrideTimed[servo] = true;
}

// timeoutMs 0 clears the probe. Refused while armed, or for an offset outside
// SERVO_LIMIT_MIN..SERVO_LIMIT_MAX.
bool setServoProbe(uint8_t servo, int16_t offset, uint16_t timeoutMs)
{
    if (servo >= MAX_SUPPORTED_SERVOS) {
        return false;
    }
    if (timeoutMs == 0) {
        servoProbeActive[servo] = false;
        return true;
    }
    if (ARMING_FLAG(ARMED) || offset < SERVO_LIMIT_MIN || offset > SERVO_LIMIT_MAX) {
        return false;
    }
    servoProbeOffset[servo] = offset;
    servoProbeExpiryMs[servo] = OVERRIDE_EXPIRY_MS(millis(), timeoutMs);
    servoProbeActive[servo] = true;
    return true;
}

bool isServoOverrideActive(void)
{
    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        if (hasServoOverride(i) || hasServoProbe(i))
            return true;
    }
    return false;
}

void validateAndFixServoConfig(void)
{
    servoConfigMutable()->pwmRate = constrain(servoConfig()->pwmRate, SERVO_RATE_MIN, SERVO_RATE_MAX);

    for (int i = 0; i < MAX_SUPPORTED_SERVOS; i++) {
        volatile servoParam_t *servo = servoParamsMutable(i);
#ifndef USE_SERVO_GEOMETRY_CORRECTION
        servo->flags &= ~SERVO_FLAG_GEO_CORR;
#endif

        // The center is a standard 1000-2000us pulse on every servo, so the same
        // value suits a PWM output and a bus channel. Narrow-pulse (760us) servos
        // are not supported.
        servo->mid = constrain(servo->mid, SERVO_CENTER_MIN, SERVO_CENTER_MAX);

        // Constrain travel to valid offset limits. The signal range is not
        // applied here: min/max keep what was set, and servoTravelMin/Max()
        // limit them against the center when the output is worked out, so
        // moving the center back gives the full travel again.
        servo->min = constrain(servo->min, SERVO_LIMIT_MIN, 0);
        servo->max = constrain(servo->max, 0, SERVO_LIMIT_MAX);
    }
}

// Every servo has the same signal range whether it is sent on a PWM output, a
// bus channel or both, so one servo setup behaves the same on either. It is
// what a bus channel can carry (pg/bus_servo.h).
STATIC_ASSERT(SERVO_SIGNAL_MIN == BUS_SERVO_MIN_SIGNAL && SERVO_SIGNAL_MAX == BUS_SERVO_MAX_SIGNAL, servo_signal_range_is_the_bus_range);

// Travel below center that keeps mid + min at or above the signal minimum.
int servoTravelMin(uint8_t index)
{
    const servoParam_t *servo = servoParams(index);
    return MAX(servo->min, SERVO_SIGNAL_MIN - servo->mid);
}

// Travel above center that keeps mid + max at or below the signal maximum.
int servoTravelMax(uint8_t index)
{
    const servoParam_t *servo = servoParams(index);
    return MIN(servo->max, SERVO_SIGNAL_MAX - servo->mid);
}

void servoInit(void)
{
    uint8_t index;

    for (index = 0; index < MAX_SUPPORTED_SERVOS; index++)
    {
        servoOutput[index] = servoParams(index)->mid;
        servoOverride[index] = SERVO_OVERRIDE_OFF;
    }

#if defined(PICO)
    // PICO has no timerHardware_t/timerAllocate(); servo PWM is driven directly
    // from the PWM slices, see drivers/pwm_servo_pico.c.
    const uint32_t pwmRate = constrain(servoConfig()->pwmRate, SERVO_RATE_MIN, SERVO_RATE_MAX);

    servoPwmCount = picoServoDevInit(servoConfig()->ioTags, pwmRate);
    for (index = 0; index < servoPwmCount; index++) {
        servoRunRate[index] = pwmRate;
        servoTimerGroup[index] = picoServoGetTimerGroup(index);
    }
    servoUpdateCount();
#else
    const ioTag_t *ioTags = servoConfig()->ioTags;
    const timerHardware_t *timer[MAX_SUPPORTED_SERVOS];
    uint32_t rates[MAX_SUPPORTED_SERVOS];
    uint8_t jndex;

    // The PWM outputs the board has, S1 up to the first one without a pin or timer
    for (index = 0; index < MAX_SUPPORTED_PWM_SERVOS && ioTags[index]; index++)
    {
        const ioTag_t tag = ioTags[index];
        const IO_t io = IOGetByTag(tag);

        timer[index] = timerAllocate(tag, OWNER_SERVO, RESOURCE_INDEX(index));

        if (!timer[index])
            break;

        IOInit(io, OWNER_SERVO, RESOURCE_INDEX(index));
#if defined(STM32F4) || defined(STM32F7) || defined(STM32H7) || defined(STM32G4)
        IOConfigGPIOAF(io, IOCFG_AF_PP, timer[index]->alternateFunction);
#else
        IOConfigGPIO(io, IOCFG_AF_PP);
#endif
    }

    servoPwmCount = index;
    servoUpdateCount();

    // Every PWM output runs at the one rate (servo_pwm_rate). The longest
    // pulse, SERVO_SIGNAL_MAX, fits its period at any rate up to
    // SERVO_RATE_MAX.
    const uint32_t pwmRate = constrain(servoConfig()->pwmRate, SERVO_RATE_MIN, SERVO_RATE_MAX);

    for (index = 0; index < servoPwmCount; index++)
    {
        servoTimerGroup[index] = index;

        for (jndex = 0; jndex < index; jndex++) {
            if (timer[index]->tim == timer[jndex]->tim) {
                servoTimerGroup[index] = jndex;
                break;
            }
        }

        rates[index] = pwmRate;
    }

    for (index = 0; index < servoPwmCount; index++)
    {
        const uint32_t timer_clock = timerClock(timer[index]->tim);
        const uint32_t update_rate = rates[index];
        uint32_t timebase;

        servoRunRate[index] = update_rate;

        if (update_rate > 154 && timer_clock % 10000000 == 0) {
            timebase = 10000000;
        }
        else if (update_rate > 124 && timer_clock % 8000000 == 0) {
            timebase = 8000000;
        }
        else if (update_rate > 77 && timer_clock % 5000000 == 0) {
            timebase = 5000000;
        }
        else if (update_rate > 62 && timer_clock % 4000000 == 0) {
            timebase = 4000000;
        }
        else if (update_rate > 31 && timer_clock % 2000000 == 0) {
            timebase = 2000000;
        }
        else {
            timebase = 1000000;
        }

        servoResolution[index] = timebase * 1e-6f;

        pwmOutConfig(&servoChannel[index], timer[index], timebase, timebase / update_rate, 0, 0);
    }
#endif
}

void servoShutdown(void)
{
#if defined(PICO)
    picoServoShutdown();
#else
    for (int index = 0; index < MAX_SUPPORTED_SERVOS; index++)
    {
        if (servoChannel[index].ccr) {
            *servoChannel[index].ccr = 0;
            servoChannel[index].ccr = NULL;
        }
    }
#endif

    delay(100);
}

static inline void servoSetOutput(uint8_t index, float pos)
{
    // Last-resort guard right at the hardware boundary: lrintf() of a NaN/Inf
    // is undefined behaviour, and the result would be written straight into
    // a timer compare register. Everything upstream is already expected to
    // hand this a finite, travel-limited value (see limitTravel()); this is
    // the backstop in case it doesn't.
    if (!isfinitef(pos))
        pos = 0;

    servoOutput[index] = pos;

#if defined(PICO)
    picoServoWrite(index, pos);
#else
    if (servoChannel[index].ccr)
        *servoChannel[index].ccr = lrintf(pos * servoResolution[index]);
#endif
}

static inline float limitTravel(uint8_t servo, float pos, float min, float max)
{
    // +-Inf are still correctly caught below even under -ffast-math (see
    // constrainf() in common/maths.h). Only a NaN fails both comparisons
    // and would otherwise fall through untouched -- isfinitef() catches
    // that remaining case without changing how Inf is already handled.
    if (pos > max) {
        mixerSaturateServoOutput(servo);
        return max;
    } else if (pos < min) {
        mixerSaturateServoOutput(servo);
        return min;
    } else if (!isfinitef(pos)) {
        mixerSaturateServoOutput(servo);
        return min;
    }
    return pos;
}

static inline float limitSpeed(float old, float new, float speed)
{
    float rate = 1200 * pidGetDT() / speed;
    float diff = new - old;

    if (diff > rate)
        new = old + rate;
    else if (diff < -rate)
        new = old - rate;

    return new;
 }

#ifdef USE_SERVO_GEOMETRY_CORRECTION
float geometryCorrection(float pos)
{
    // 1.0 == 50° without correction
    float height = constrainf(pos * 0.7660444431f, -1, 1);

    // Scale 50° in rad => 1.0
    float rotation = asin_approx(height) * 1.14591559026f;

    return rotation;
}
#endif

void servoUpdate(void)
{
    float input[MAX_SUPPORTED_SERVOS];

    if (!servoCountRefresh--)
        servoUpdateCount();

    for (int i = 0; i < servoCount; i++)
    {
        if (!ARMING_FLAG(ARMED) && hasServoOverride(i))
            input[i] = servoOverride[i] / 1000.0f;
        else
            input[i] = mixerGetServoOutput(i);

#ifdef USE_SERVO_GEOMETRY_CORRECTION
        const servoParam_t *servo = servoParams(i);
        if (servo->flags & SERVO_FLAG_GEO_CORR)
            input[i] = geometryCorrection(input[i]);
#endif

        // Servo balance curve: a small corrective delta added on top of the
        // servo's own output (not a full reshape), so two servos driving the
        // same surface can be trimmed to match each other's travel. An
        // unconfigured/disabled curve (count < 2) contributes 0 - the
        // fallback is a delta of nothing, not a passthrough of input[i].
        {
            const servoCurve_t *curve = servoCurves(i);
            input[i] += evaluateCurvePoints(curve->points, curve->count,
                                             input[i] * 1000.0f, 0.0f) / 1000.0f;
        }

        // Guard the boundary: a NaN here (a bad upstream sensor read, a
        // misconfigured mixer/curve, ...) would otherwise sit in servoInput[i]
        // and poison every future limitSpeed() call on this servo forever,
        // since NaN - NaN is still NaN. isnan()/isfinite() cannot be trusted
        // to catch it -- see isfinitef() in common/maths.h.
        if (!isfinitef(input[i]))
            input[i] = 0;
    }

    for (int i = 0; i < servoCount; i++)
    {
        const servoParam_t *servo = servoParams(i);
        float pos = input[i];

        // Each servo is speed-limited independently. Wing surfaces (aileron,
        // elevator, rudder, ...) move on their own hinges, unlike a
        // helicopter swashplate, so one servo running into its speed limit
        // must never slow down an unrelated surface.
        if (servo->speed > 0)
            pos = limitSpeed(servoInput[i], pos, servo->speed);

        servoInput[i] = pos;

        if (!ARMING_FLAG(ARMED) && hasServoProbe(i)) {
            servoSetOutput(i, constrain(servo->mid + servoProbeOffset[i], SERVO_SIGNAL_MIN, SERVO_SIGNAL_MAX));
            continue;
        }

        if (servo->flags & SERVO_FLAG_REVERSED)
            pos = -pos;

        float scale = (pos > 0) ? servo->rpos : servo->rneg;

        pos = limitTravel(i, scale * pos, servoTravelMin(i), servoTravelMax(i));
        pos = servo->mid + pos;

        servoSetOutput(i, pos);
    }
}

#endif
