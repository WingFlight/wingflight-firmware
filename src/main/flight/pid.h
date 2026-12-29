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

#include "common/time.h"
#include "common/filter.h"
#include "common/axis.h"

#include "pg/pid.h"
#include "pg/adjustments.h"


#define PID_PROCESS_DENOM_DEFAULT   8
#define MAX_PID_PROCESS_DENOM       16

#define FILTER_PROCESS_DENOM_DEFAULT 0

#define PID_GAIN_MAX                1000

// Master gain limits, percent (100 = unscaled), for the main and thrust-vector loops. The
// ceiling was 200 (the 1000 ceiling before it, v8->v9, only made up for a control-link setup
// that was wrong); it is 300 for headroom on models that need more gain. Widening the ceiling
// changes no stored value, so the PG versions are not bumped. The floor is 0, so a gain pot
// can take the stabilizer to nothing. Master gain scales P, I and D only, so the sticks still
// move the surfaces through F at 0%.
#define MASTER_GAIN_MIN             0
#define MASTER_GAIN_MAX             300

// Roll/pitch/yaw F gain: the feedforward match in RATE, percent. RATE's feedforward is taken from
// the throw: Kf = F % x stick_throw / full-stick rate, so at 100 the feedforward alone gives the
// throw at the full-stick rate, and P and I only correct towards the commanded rate. Below 100
// leaves more to P and I (light airframes with very large surfaces, where a full feedforward
// overshoots and shows as a wobble when the stick returns to centre); 0 switches it off. DAMPED
// and MANUAL don't use F: their stick path is the throw alone.
#define PID_F_GAIN_MIN              0
#define PID_F_GAIN_MAX              200

// Floor on the combined throttle x GPS speed attenuation of P, D, F and B, so no TPA/SPA
// curve can take the surfaces' stick authority away.
#define PID_ATTENUATION_MIN         0.25f

#define FW_P_TERM_SCALE             0.00000666666f
#define FW_I_TERM_SCALE             0.0002f
#define FW_D_TERM_SCALE             1.0e-6f
#define FW_F_TERM_SCALE             0.000025f
#define FW_B_TERM_SCALE             0.1e-6f

#define ROLL_P_TERM_SCALE           FW_P_TERM_SCALE
#define ROLL_I_TERM_SCALE           FW_I_TERM_SCALE
#define ROLL_D_TERM_SCALE           FW_D_TERM_SCALE
#define ROLL_F_TERM_SCALE           FW_F_TERM_SCALE
#define ROLL_B_TERM_SCALE           FW_B_TERM_SCALE

#define PITCH_P_TERM_SCALE          FW_P_TERM_SCALE
#define PITCH_I_TERM_SCALE          FW_I_TERM_SCALE
#define PITCH_D_TERM_SCALE          FW_D_TERM_SCALE
#define PITCH_F_TERM_SCALE          FW_F_TERM_SCALE
#define PITCH_B_TERM_SCALE          FW_B_TERM_SCALE

#define YAW_P_TERM_SCALE            FW_P_TERM_SCALE
#define YAW_I_TERM_SCALE            FW_I_TERM_SCALE
#define YAW_D_TERM_SCALE            PITCH_D_TERM_SCALE
#define YAW_F_TERM_SCALE            FW_F_TERM_SCALE
#define YAW_B_TERM_SCALE            FW_B_TERM_SCALE

// Smoothing of the rotation that counts as commanded by the stick, s. See updateCommandedRate();
// the DAMPED lock smooths the aircraft's turn with the same time.
#define COMMANDED_RATE_TIME         0.2f

typedef struct {
    float P;
    float I;
    float D;
    float F;
    float B;
    float pidSum;
    float setPoint;
    float gyroRate;
    float axisError;
    float stickSetPoint;    // the stick's part of setPoint, in the stick's own sense (see pidApplySetpoint())
    float stickFeedSetPoint; // the stick's rate command, also in ANGLE (see reverseFlightStickFeed())
} pidAxisData_t;

typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float Kf;
    float Kb;
} pidAxisCoef_t;

typedef struct {
    uint32_t P;
    uint32_t I;
    uint32_t D;
    uint32_t F;
    uint32_t B;
} pidfCenti_t;

typedef struct {
    pidf_t raw[PID_AXIS_COUNT];                 // Current adjusted PID gains, before master/curve scaling
    uint16_t masterGain[PID_AXIS_COUNT];        // Current adjusted per-axis master gain, percent
    uint32_t gainCurve[PID_AXIS_COUNT];         // Current per-axis gain curve scale, centi-percent (10000 = 100.00%)
    uint32_t gainCurvePosition[PID_AXIS_COUNT]; // Current per-axis gain curve position, centi-percent
    uint32_t fwTpa;                             // Current throttle attenuation scale, centi-percent
    uint32_t fwSpa;                             // Current GPS speed attenuation scale, centi-percent
    uint16_t fwSpaSpeed;                        // Filtered GPS speed used by SPA, 0.1 km/h
    bool fwSpaEnabled;                          // A speed curve is assigned (SPA is active)
    pidfCenti_t effective[PID_AXIS_COUNT];      // Final effective PID gain values, centi-gain
} pidRuntimeGains_t;

typedef struct pid_s {
    float dT;
    float freq;

    uint8_t pidMode;

    float masterGain[PID_AXIS_COUNT];  // Live per-axis P/I/D scale (1.0 = unscaled) - see pidProfile_t.master_gain
    uint8_t gainCurveIndex[PID_AXIS_COUNT];  // 0=none, 1..GAIN_CURVE_COUNT = gainCurves(idx-1) - see pidProfile_t.gain_curve

    float fwTpaGain;          // Baseline throttle attenuation scale (1.0 = unscaled) - see pidProfile_t.fw_tpa_gain
    uint8_t fwTpaCurveIndex;  // 0=none, 1..GAIN_CURVE_COUNT = gainCurves(idx-1) - see pidProfile_t.fw_tpa_curve

    uint8_t itermRelaxLevel[PID_AXIS_COUNT];
    float crossAxisRelaxStrength;
    float crossAxisRelaxPitchStrength;
    uint8_t crossAxisRelaxLevel;
    float crossAxisRelaxYawActivity;

    float snapRelaxStrength;                    // 0..1, see snapRelaxConfig_t
    float snapRelaxThreshold;                   // 0..1 stick deflection
    float snapRelaxWindow;                      // s
    float snapRelaxHold;                        // s
    float snapAboveTime[XYZ_AXIS_COUNT];        // s since each stick crossed the threshold, 0 while below
    float snapDirection[XYZ_AXIS_COUNT];        // Stick sign when the snap was detected
    float snapFade;                             // Fade-out fraction left after the snap ended, 1..0
    bool snapActive;
    float snapRelax;                            // Current relax amount, 0..snapRelaxStrength

    float propHangStrength;                     // 0..1, see propHangConfig_t
    float propHangCosAngle;                     // Nose-up component of the body X axis that counts as vertical
    float propHangFade;                         // s
    float propHangTime;                         // s the hang conditions have held, 0 while not hanging
    float propHangFadeLeft;                     // Fade-out fraction left after the hang ended, 1..0
    float propHangRelax;                        // Current roll I relax, 0..propHangStrength
    float propHangYawRelax;                     // Current yaw I accumulation relax: propHangRelax while torque rolling fast
    pt1Filter_t propHangVarioFilter;            // Vario for the hang test, smoothed over about a second
    float reverseTrim[PID_AXIS_COUNT][2];       // Reverse flight: slow average of each axis's I, [0] forward, [1] reverse

    float itermStickLimit[PID_AXIS_COUNT];      // 0..1 stick deflection, 0 = off, see pidAxisConfig_t
    bool rateMode[PID_AXIS_COUNT];              // the RATE switch applies to the axis, see pidAxisConfig_t
    float rateBlend[PID_AXIS_COUNT];            // 0..1, DAMPED (0) to RATE (1) stick path and F, faded
    float pWeight[PID_AXIS_COUNT];              // 0..1, P's share of the setpoint in use, faded
    float iWeight[PID_AXIS_COUNT];              // 0..1, share of I in use, faded
    float gyroAuthority[PID_AXIS_COUNT];        // 0..1 of full travel, cap on P + D at weight 0
    float stickRate[PID_AXIS_COUNT];            // deg/s at full stick in DAMPED, 0 = off, see stickRateConfig_t
    float commandedRate[PID_AXIS_COUNT];        // deg/s, rotation the stick explains, see updateCommandedRate()
    float commandedWeight;                      // 0..1, fades commandedRate out in the leveling modes

    float itermDecayRate[PID_AXIS_COUNT];
    float itermDecayLimit;

    float errorLimit[PID_AXIS_COUNT];

    pidAxisCoef_t coef[PID_ITEM_COUNT];
    pidAxisData_t data[PID_AXIS_COUNT];

    filter_t gyrorFilter[PID_AXIS_COUNT];

    pt1Filter_t relaxFilter[PID_AXIS_COUNT];
    pt1Filter_t crossAxisRelaxFilter;

    difFilter_t dtermFilter[PID_AXIS_COUNT];
    difFilter_t btermFilter[PID_AXIS_COUNT];

} pidData_t;


void pidController(const pidProfile_t *pidProfile, timeUs_t currentTimeUs);

void resetPidProfile(pidProfile_t *profile);

void pidResetAxisErrors(void);
void pidResetAxisError(int axis);

void pidInit(const pidProfile_t *pidProfile);
void pidLoadProfile(const pidProfile_t *pidProfile);
void pidChangeProfile(const pidProfile_t *pidProfile);

void pidCopyProfile(uint8_t dstPidProfileIndex, uint8_t srcPidProfileIndex);

float pidGetDT(void);
float pidGetPidFrequency(void);

float pidGetSetpoint(int axis);
float pidGetStickSetpoint(int axis);
float pidGetStickFeedSetpoint(int axis);
float pidGetLevelingSetpoint(int axis);
float pidGetOutput(int axis);
bool pidRateAxis(int axis);
float pidGetFeedforward(int axis, float rate);

const pidAxisData_t * pidGetAxisData(void);
float pidItermDecayRate(uint8_t decayTime);
uint8_t pidItermRelaxCutoff(uint8_t score);
float pidGetGainCurvePosition(uint8_t axis);
float pidGetGainCurveScale(uint8_t curveIndex, uint8_t axis);
float pidGetGainCurveScaleAt(uint8_t curveIndex, float position);
void pidGetRuntimeGains(pidRuntimeGains_t *runtimeGains);

ADJFUN_DECLARE(PID_PROFILE)
ADJFUN_DECLARE(MASTER_GAIN_PITCH)
ADJFUN_DECLARE(MASTER_GAIN_ROLL)
ADJFUN_DECLARE(MASTER_GAIN_YAW)
ADJFUN_DECLARE(ITERM_DECAY_TIME_ROLL)
ADJFUN_DECLARE(ITERM_DECAY_TIME_PITCH)
ADJFUN_DECLARE(ITERM_DECAY_TIME_YAW)
ADJFUN_DECLARE(ITERM_RELAX_ROLL)
ADJFUN_DECLARE(ITERM_RELAX_PITCH)
ADJFUN_DECLARE(ITERM_RELAX_YAW)
ADJFUN_DECLARE(PITCH_P_GAIN)
ADJFUN_DECLARE(ROLL_P_GAIN)
ADJFUN_DECLARE(YAW_P_GAIN)
ADJFUN_DECLARE(PITCH_I_GAIN)
ADJFUN_DECLARE(ROLL_I_GAIN)
ADJFUN_DECLARE(YAW_I_GAIN)
ADJFUN_DECLARE(PITCH_D_GAIN)
ADJFUN_DECLARE(ROLL_D_GAIN)
ADJFUN_DECLARE(YAW_D_GAIN)
ADJFUN_DECLARE(PITCH_F_GAIN)
ADJFUN_DECLARE(ROLL_F_GAIN)
ADJFUN_DECLARE(YAW_F_GAIN)
ADJFUN_DECLARE(PITCH_GYRO_CUTOFF)
ADJFUN_DECLARE(ROLL_GYRO_CUTOFF)
ADJFUN_DECLARE(YAW_GYRO_CUTOFF)
ADJFUN_DECLARE(PITCH_DTERM_CUTOFF)
ADJFUN_DECLARE(ROLL_DTERM_CUTOFF)
ADJFUN_DECLARE(YAW_DTERM_CUTOFF)
ADJFUN_DECLARE(PITCH_B_GAIN)
ADJFUN_DECLARE(ROLL_B_GAIN)
ADJFUN_DECLARE(YAW_B_GAIN)
