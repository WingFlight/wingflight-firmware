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

// Tune advisor: in-flight statistics on how the airframe answers in DAMPED, read over MSP
// (MSP2_WING_TUNE_ADVISOR) by the radio, which turns them into per-axis advice.
// The firmware only measures; the advice rules live in the clients so they can change without
// a flash.
//
// Only plain DAMPED flight counts: armed, airborne, the body actually rotating recently, and no
// leveling/hold/trainer/manual/passthrough layer, nor reversed flight.
//
// Wobble. With the stick held still, a gain that is too high makes the axis swing at a steady 2 to
// 12 Hz. Gusts do not swing regularly, and a bounce after an input dies out, so only several
// even half swings in a row count. Split by throttle, as prop wash raises the surfaces' authority.
//
// Stops. After an input is released and the stick stays centred, the opposite-sign rate peak
// within TA_RELEASE_WINDOW is the rebound: too little damping. Stops where P + D reached the
// gyro_authority cap are counted apart, as more P does nothing for those.
//
// Turn. The gyro also damps the turn the stick asks for, which takes away stick travel, unless
// damped_stick_rate tells it how fast the aircraft turns (updateCommandedRate() in flight/pid.c).
// That rate is measured here: gyro / stick shape, extrapolated to full stick. The aircraft
// answers late (servo, aero), so the stick is compared delayed by 0..250 ms and the delay with the
// best correlation wins. Samples with a saturated surface are left out.
//
// Tunes. Statistics never mix two tunes: the tune is checked when arming, and in flight after a
// profile switch, an adjustment or an MSP write of the tune. There are two sets. Switching to
// another PID or rate profile keeps the set of the profile left, so a pilot who flies on one
// profile and lands on another still has the flight when the radio reads it after the disarm;
// switching back continues it. A third profile replaces the set with less data. Editing a profile
// drops the sets measured on its old values. The set reported is the one with more data from the
// last flight, together with the tune it was measured on, which need not be the active one.
// Everything accumulates across flights, so the numbers firm up, until MSP2_WING_TUNE_ADVISOR_CLEAR.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

#include "platform.h"

#ifdef USE_TUNE_ADVISOR

#include "common/maths.h"

#ifndef UNIT_TEST
#include "config/config.h"

#include "fc/rc.h"
#include "fc/rc_rates.h"
#include "fc/runtime_config.h"

#include "flight/airborne.h"
#include "flight/mixer.h"
#include "flight/pid.h"
#include "flight/reverse_flight.h"
#include "flight/setpoint.h"

#include "pg/pid.h"
#include "pg/rates.h"
#endif

#include "tune_advisor.h"

typedef struct {
    float ab;                   // sum stick * gyro
    float aa;                   // sum stick^2
    float bb;                   // sum gyro^2
    uint32_t count;
} taSums_t;

typedef enum {
    TA_REL_IDLE = 0,            // stick centred
    TA_REL_ACTIVE,              // stick out, tracking peaks
    TA_REL_RELEASED,            // stick back, watching for the rebound
} taReleaseState_e;

typedef struct {
    taReleaseState_e state;
    float stickMax, stickMin;   // stick extremes while it was out
    float gyroMax, gyroMin;
    float sign;                 // direction of the input that was released
    float stickPeak;            // stick peak of that input
    float gyroPeak;             // rate peak in that direction
    float rebound;              // opposite-direction rate peak after release
    float counter;              // peak P + D against the input after release
    uint16_t capped;            // samples at the gyro_authority cap after release
    uint16_t since;             // samples since release
} taRelease_t;

typedef struct {
    float stickRef;             // where the stick is held
    uint16_t still;             // samples it has been there
    float mean;                 // slow average of the rate
    bool positive;              // side of the current half swing
    uint16_t length;            // its samples so far
    float peak, surface;        // its rate and P + D peaks
    uint16_t lastLength;        // the half swing before
    float lastPeak;
    uint16_t halves;            // even half swings in a row
    uint16_t samples;           // their samples
} taWobble_t;

// Running state of one axis: follows the last samples, whatever the tune
typedef struct {
    float stickHist[TA_LAG_MAX + 1];
    bool okHist[TA_LAG_MAX + 1];    // sample was usable for the turn match

    taRelease_t rel;
    taWobble_t wob;
} taAxis_t;

// Statistics of one axis on one tune
typedef struct {
    taSums_t lag[TA_LAG_MAX + 1];
    uint8_t bestLag;

    float sumLoss;              // P + D against the turn, surface units
    float sumThrow;             // the stick's surface command

    uint16_t releases;
    uint16_t bigRebounds;
    uint16_t cappedStops;
    float sumRebound;
    float sumCounter;

    taWobbleBand_t wobble[TA_THR_BAND_COUNT];
    uint32_t wobbleHalves;
    uint32_t wobbleSamples;
} taStats_t;

// Statistics measured on one tune
typedef struct {
    tuneAdvisorTune_t tune;
    uint32_t validSamples;
    uint32_t flightSamples;     // validSamples of the current or last flight
    taStats_t axis[XYZ_AXIS_COUNT];
} taSet_t;

typedef struct {
    taAxis_t axis[XYZ_AXIS_COUNT];
    taSet_t set[2];
    uint8_t active;             // the set being counted into
    uint8_t histPos;
    uint32_t sampleCount;       // samples processed since reset, for the history fill
    uint16_t sinceMotion;       // samples since the body last rotated at TA_MOTION_RATE
    bool collecting;

#ifndef UNIT_TEST
    // Block average of PID loops into one sample
    tuneAdvisorSample_t acc;
    uint16_t accCount;
    bool accValid;
    float accTime;
    bool wasArmed;
    bool tuneChanged;           // a profile or an adjusted setting changed: check the tune
#endif
} tuneAdvisor_t;

static tuneAdvisor_t ta;

void tuneAdvisorReset(void)
{
    const tuneAdvisorTune_t tune = ta.set[ta.active].tune;

    memset(&ta, 0, sizeof(ta));
    ta.sinceMotion = UINT16_MAX;
    ta.set[ta.active].tune = tune;
}

static bool sameTune(const tuneAdvisorTune_t *a, const tuneAdvisorTune_t *b)
{
    return a->pidProfile == b->pidProfile && a->pidHash == b->pidHash &&
        a->rateProfile == b->rateProfile && a->rateHash == b->rateHash;
}

// Same profile, other values: whatever was measured on the old ones is out of date
static bool tuneEdited(const tuneAdvisorTune_t *a, const tuneAdvisorTune_t *b)
{
    return (a->pidProfile == b->pidProfile && a->pidHash != b->pidHash) ||
        (a->rateProfile == b->rateProfile && a->rateHash != b->rateHash);
}

// The last flight decides; with none in either set, everything counted since the clear
static bool hasMoreData(const taSet_t *a, const taSet_t *b)
{
    if (a->flightSamples != b->flightSamples)
        return a->flightSamples > b->flightSamples;

    return a->validSamples > b->validSamples;
}

static const taSet_t *reportedSet(void)
{
    const taSet_t *active = &ta.set[ta.active];
    const taSet_t *kept = &ta.set[ta.active ^ 1];

    return hasMoreData(kept, active) ? kept : active;
}

void tuneAdvisorStartFlight(void)
{
    ta.set[0].flightSamples = 0;
    ta.set[1].flightSamples = 0;
}

bool tuneAdvisorSetTune(const tuneAdvisorTune_t *tune)
{
    if (sameTune(&ta.set[ta.active].tune, tune))
        return false;

    for (int i = 0; i < 2; i++) {
        if (tuneEdited(&ta.set[i].tune, tune))
            memset(&ta.set[i], 0, sizeof(ta.set[i]));
    }

    const uint8_t other = ta.active ^ 1;

    if (sameTune(&ta.set[other].tune, tune)) {
        ta.active = other;
    }
    else {
        if (hasMoreData(&ta.set[ta.active], &ta.set[other]))
            ta.active = other;
        memset(&ta.set[ta.active], 0, sizeof(ta.set[ta.active]));
        ta.set[ta.active].tune = *tune;
    }

    // Stick history, releases and centred time began on the other tune
    memset(ta.axis, 0, sizeof(ta.axis));

    return true;
}

bool tuneAdvisorGetTune(tuneAdvisorTune_t *out)
{
    const taSet_t *set = reportedSet();

    *out = set->tune;

    return set->validSamples > 0;
}

static void addSums(taSums_t *s, float a, float b)
{
    s->ab += a * b;
    s->aa += a * a;
    s->bb += b * b;
    s->count++;
}

static float sumsGain(const taSums_t *s)
{
    return (s->aa > 0) ? s->ab / s->aa : 0;
}

static float sumsCorr(const taSums_t *s)
{
    const float d = s->aa * s->bb;
    return (d > 0) ? s->ab / sqrtf(d) : 0;
}

static void updateBestLag(taStats_t *st)
{
    float best = -2;
    for (int lag = 0; lag <= TA_LAG_MAX; lag++) {
        if (st->lag[lag].count > 0) {
            const float r = sumsCorr(&st->lag[lag]);
            if (r > best) {
                best = r;
                st->bestLag = lag;
            }
        }
    }
}

static void processTurn(taAxis_t *ax, taStats_t *st, const tuneAdvisorSample_t *s, int axis, uint8_t pos)
{
    const float stick = s->stick[axis];
    const float gyro = s->gyro[axis];
    const bool usable = s->valid && !s->saturated[axis];

    ax->stickHist[pos] = stick;
    ax->okHist[pos] = usable && fabsf(stick) >= TA_TURN_STICK_MIN;

    if (!usable)
        return;

    const uint32_t filled = MIN(ta.sampleCount, (uint32_t)(TA_LAG_MAX + 1));

    for (uint32_t lag = 0; lag < filled; lag++) {
        const uint8_t i = (pos + TA_LAG_MAX + 1 - lag) % (TA_LAG_MAX + 1);
        if (ax->okHist[i])
            addSums(&st->lag[lag], ax->stickHist[i], gyro);
    }

    // Travel the gyro takes from the stick while the aircraft turns the way it is asked to
    if (ax->okHist[pos] && stick * gyro > 0) {
        const float dir = (stick > 0) ? 1.0f : -1.0f;
        st->sumLoss -= dir * s->damping[axis];
        st->sumThrow += fabsf(s->throwOut[axis]);
    }
}

static void releaseStart(taRelease_t *r, float stick, float gyro)
{
    r->state = TA_REL_ACTIVE;
    r->stickMax = r->stickMin = stick;
    r->gyroMax = r->gyroMin = gyro;
}

static void releaseFinish(taRelease_t *r, taStats_t *st)
{
    if (r->stickPeak >= TA_RELEASE_STICK_MIN && r->gyroPeak >= TA_RELEASE_GYRO_MIN) {
        const float rebound = MAX(r->rebound, 0.0f) / r->gyroPeak;

        st->releases++;
        if (rebound >= TA_REBOUND_BIG)
            st->bigRebounds++;
        if (r->capped >= TA_CAPPED_MIN)
            st->cappedStops++;
        st->sumRebound += rebound;
        st->sumCounter += MAX(r->counter, 0.0f);
    }

    r->state = TA_REL_IDLE;
}

static void processRelease(taAxis_t *ax, taStats_t *st, const tuneAdvisorSample_t *s, int axis)
{
    taRelease_t *r = &ax->rel;
    const float stick = s->stick[axis];
    const float gyro = s->gyro[axis];
    const bool centred = fabsf(stick) < TA_STICK_CENTER;

    if (!s->valid || st->releases == UINT16_MAX) {
        r->state = TA_REL_IDLE;
        return;
    }

    switch (r->state) {
        case TA_REL_IDLE:
            if (!centred)
                releaseStart(r, stick, gyro);
            break;

        case TA_REL_ACTIVE:
            if (!centred) {
                r->stickMax = MAX(r->stickMax, stick);
                r->stickMin = MIN(r->stickMin, stick);
                r->gyroMax = MAX(r->gyroMax, gyro);
                r->gyroMin = MIN(r->gyroMin, gyro);
            }
            else {
                r->sign = (r->stickMax >= -r->stickMin) ? 1.0f : -1.0f;
                r->stickPeak = (r->sign > 0) ? r->stickMax : -r->stickMin;
                r->gyroPeak = (r->sign > 0) ? r->gyroMax : -r->gyroMin;
                r->rebound = -r->sign * gyro;
                r->counter = -r->sign * s->damping[axis];
                r->capped = s->capped[axis] ? 1 : 0;
                r->since = 0;
                r->state = TA_REL_RELEASED;
            }
            break;

        case TA_REL_RELEASED:
            if (!centred) {
                if (r->since >= TA_RELEASE_MIN_QUIET)
                    releaseFinish(r, st);
                releaseStart(r, stick, gyro);
                break;
            }
            r->since++;
            if (r->since <= TA_RELEASE_PEAK_TAIL)
                r->gyroPeak = MAX(r->gyroPeak, r->sign * gyro);
            r->rebound = MAX(r->rebound, -r->sign * gyro);
            r->counter = MAX(r->counter, -r->sign * s->damping[axis]);
            if (s->capped[axis])
                r->capped++;
            if (r->since >= TA_RELEASE_WINDOW)
                releaseFinish(r, st);
            break;
    }
}

static void wobbleRestart(taWobble_t *w)
{
    w->length = 0;
    w->peak = w->surface = 0;
    w->lastLength = 0;
    w->lastPeak = 0;
    w->halves = 0;
    w->samples = 0;
}

// The rate crossed its mean: judge the half swing that ended
static void wobbleHalfSwing(taWobble_t *w, taStats_t *st, taWobbleBand_t *band)
{
    const bool swing = w->length >= TA_WOBBLE_HALF_MIN && w->length <= TA_WOBBLE_HALF_MAX &&
                       w->peak >= TA_WOBBLE_GYRO_MIN && w->surface >= TA_WOBBLE_SURFACE_MIN;
    const bool even = w->halves == 0 ||
                      (w->peak >= TA_WOBBLE_KEEP * w->lastPeak &&
                       w->length <= 2 * w->lastLength && w->lastLength <= 2 * w->length);

    if (!swing) {
        w->halves = 0;
        w->samples = 0;
    }
    else if (!even) {
        w->halves = 1;
        w->samples = w->length;
    }
    else {
        w->halves++;
        w->samples += w->length;

        // The half swings before it was recognised count too, once it is
        if (w->halves >= TA_WOBBLE_HALVES) {
            const uint16_t halves = (w->halves == TA_WOBBLE_HALVES) ? w->halves : 1;
            const uint16_t samples = (w->halves == TA_WOBBLE_HALVES) ? w->samples : w->length;
            band->wobble += samples;
            st->wobbleHalves += halves;
            st->wobbleSamples += samples;
            w->halves = TA_WOBBLE_HALVES + 1;
            w->samples = 0;
        }
    }

    w->lastLength = w->length;
    w->lastPeak = w->peak;
    w->length = 0;
    w->peak = w->surface = 0;
}

static void processWobble(taAxis_t *ax, taStats_t *st, const tuneAdvisorSample_t *s, int axis, bool steady)
{
    taWobble_t *w = &ax->wob;
    const float gyro = s->gyro[axis];

    if (!steady || fabsf(s->stick[axis] - w->stickRef) > TA_STILL_BAND) {
        w->stickRef = s->stick[axis];
        w->still = 0;
        w->mean = gyro;
        wobbleRestart(w);
        return;
    }

    w->mean += (gyro - w->mean) / TA_WOBBLE_AVG_SAMPLES;

    if (w->still < TA_STILL_SETTLE) {
        w->still++;
        return;
    }

    taWobbleBand_t *band = &st->wobble[(s->throttle < TA_THR_LOW) ? TA_THR_BAND_LOW :
                                       (s->throttle < TA_THR_HIGH) ? TA_THR_BAND_MID : TA_THR_BAND_HIGH];
    band->steady++;

    const float swing = gyro - w->mean;
    const bool positive = swing >= 0;

    if (positive != w->positive) {
        wobbleHalfSwing(w, st, band);
        w->positive = positive;
    }

    if (w->length < UINT16_MAX)
        w->length++;
    w->peak = MAX(w->peak, fabsf(swing));
    w->surface = MAX(w->surface, fabsf(s->damping[axis]));
}

void tuneAdvisorProcessSample(const tuneAdvisorSample_t *s)
{
    // Roll and pitch only: counting yaw let taxi turns in, which lowered the roll correlation on
    // real wing logs. A heli port should use headspeed/governor state instead.
    const float motion = fabsf(s->gyro[FD_ROLL]) + fabsf(s->gyro[FD_PITCH]);

    if (motion >= TA_MOTION_RATE)
        ta.sinceMotion = 0;
    else if (ta.sinceMotion < UINT16_MAX)
        ta.sinceMotion++;

    const bool steady = s->valid && ta.sinceMotion <= TA_STEADY_HOLD;
    tuneAdvisorSample_t gated = *s;
    gated.valid = s->valid && ta.sinceMotion <= TA_MOTION_HOLD;
    ta.collecting = steady;

    taSet_t *set = &ta.set[ta.active];

    if (steady) {
        set->validSamples++;
        set->flightSamples++;
    }

    ta.sampleCount++;
    ta.histPos = (ta.histPos + 1) % (TA_LAG_MAX + 1);

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        taAxis_t *ax = &ta.axis[axis];
        taStats_t *st = &set->axis[axis];

        processTurn(ax, st, &gated, axis, ta.histPos);
        processRelease(ax, st, &gated, axis);
        processWobble(ax, st, s, axis, steady);

        if ((ta.sampleCount % TA_SAMPLE_HZ) == 0)
            updateBestLag(st);
    }
}

void tuneAdvisorGetAxis(int axis, tuneAdvisorAxis_t *out)
{
    const taStats_t *st = &reportedSet()->axis[axis];
    const taSums_t *best = &st->lag[st->bestLag];

    memset(out, 0, sizeof(*out));

    out->turnCount = best->count;
    out->turnRate = MAX(sumsGain(best), 0.0f);
    out->turnCorr = sumsCorr(best);
    out->turnLagMs = st->bestLag * (1000 / TA_SAMPLE_HZ);
    out->stickLoss = (st->sumThrow > 0) ? constrainf(st->sumLoss / st->sumThrow, 0, 1) : 0;

    out->releases = st->releases;
    out->bigRebounds = st->bigRebounds;
    out->cappedStops = st->cappedStops;
    if (st->releases) {
        out->meanRebound = st->sumRebound / st->releases;
        out->meanCounter = st->sumCounter / st->releases;
    }

    for (int i = 0; i < TA_THR_BAND_COUNT; i++)
        out->wobble[i] = st->wobble[i];
    if (st->wobbleSamples)
        out->wobbleHz = (float)st->wobbleHalves * TA_SAMPLE_HZ / (2 * st->wobbleSamples);
}

uint32_t tuneAdvisorGetValidSamples(void)
{
    return reportedSet()->validSamples;
}

bool tuneAdvisorIsCollecting(void)
{
    return ta.collecting;
}

#ifndef UNIT_TEST

#define HASH_START  2166136261u

static uint32_t hashBytes(uint32_t h, const void *data, size_t len)
{
    const uint8_t *p = data;
    for (size_t i = 0; i < len; i++) {
        h = (h ^ p[i]) * 16777619u;     // FNV-1a
    }
    return h;
}

#define ADD_HASH(h, field)  hashBytes(h, &(field), sizeof(field))

// The hashes cover anything that changes what the statistics describe. Worked out when arming and
// after a change in flight (tuneAdvisorTuneChanged()), so the numbers always belong to one tune.
void tuneAdvisorReadTune(tuneAdvisorTune_t *tune)
{
    const pidProfile_t *pid = currentPidProfile;
    const controlRateConfig_t *rate = currentControlRateProfile;

    memset(tune, 0, sizeof(*tune));

    tune->pidProfile = getCurrentPidProfileIndex();
    tune->rateProfile = getCurrentControlRateProfileIndex();

    const pidAxisConfig_t *axisConfig = pidAxisConfigs(tune->pidProfile);
    const stickRateConfig_t *stickRate = stickRateConfigs(tune->pidProfile);
    const throwConfig_t *throws = throwConfigs(tune->rateProfile);

    // Settings that act on every axis
    uint32_t shared = HASH_START;
    shared = ADD_HASH(shared, pid->pid_mode);
    shared = ADD_HASH(shared, pid->fw_tpa_gain);
    shared = ADD_HASH(shared, pid->fw_tpa_curve);
    shared = hashBytes(shared, fwSpaConfigs(tune->pidProfile), sizeof(fwSpaConfig_t));
    shared = hashBytes(shared, dampedLockConfigs(tune->pidProfile), sizeof(dampedLockConfig_t));

    tune->pidHash = shared;
    tune->rateHash = HASH_START;

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        tune->P[axis] = pid->pid[axis].P;
        tune->D[axis] = pid->pid[axis].D;
        tune->authority[axis] = axisConfig->gyro_authority[axis];
        tune->stickRate[axis] = stickRate->rate[axis];

        uint32_t p = shared;
        p = ADD_HASH(p, tune->P[axis]);
        p = ADD_HASH(p, tune->D[axis]);
        p = ADD_HASH(p, tune->authority[axis]);
        p = ADD_HASH(p, tune->stickRate[axis]);
        p = ADD_HASH(p, pid->master_gain[axis]);
        p = ADD_HASH(p, pid->gain_curve[axis]);
        p = ADD_HASH(p, pid->gyro_cutoff[axis]);
        tune->pidHash = ADD_HASH(tune->pidHash, p);

        uint32_t r = HASH_START;
        r = ADD_HASH(r, rate->rcExpo[axis]);
        r = ADD_HASH(r, throws->stick_throw[axis]);
        tune->rateHash = ADD_HASH(tune->rateHash, r);

        const uint32_t both = ADD_HASH(p, r);
        tune->axisHash[axis] = both ^ (both >> 16);
    }
}

static bool plainDampedFlight(void)
{
    if (!ARMING_FLAG(ARMED) || !isAirborne() || currentPidProfile->pid_mode == 0 ||
        FLIGHT_MODE(ANGLE_MODE | ATTHOLD_MODE | TRAINER_MODE | GPS_RESCUE_MODE | FAILSAFE_MODE |
                    LOITER_MODE | RTH_MODE | PASSTHROUGH_MODE | MANUAL_MODE))
        return false;

    // Reversed flight (4D): the gyro is turned round or fading
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        if (reverseFlightGetAxisFactor(axis) < 1.0f)
            return false;
    }

    return true;
}

void tuneAdvisorTuneChanged(void)
{
    ta.tuneChanged = true;
}

void tuneAdvisorUpdate(float dT)
{
    const bool armed = ARMING_FLAG(ARMED);

    if (armed && !ta.wasArmed) {
        tuneAdvisorTune_t tune;
        tuneAdvisorReadTune(&tune);
        tuneAdvisorStartFlight();
        tuneAdvisorSetTune(&tune);
        ta.tuneChanged = false;
    }
    ta.wasArmed = armed;

    const pidAxisData_t *pd = pidGetAxisData();
    const pidAxisConfig_t *axisConfig = pidAxisConfigs(getCurrentPidProfileIndex());
    tuneAdvisorSample_t *acc = &ta.acc;

    if (ta.accCount == 0) {
        memset(acc, 0, sizeof(*acc));
        ta.accValid = true;
    }

    ta.accValid = ta.accValid && plainDampedFlight();
    acc->throttle += getThrottle();
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        const float damping = pd[axis].P + pd[axis].D;
        // Just below the cap, as the terms are scaled to it
        const float cap = 0.0099f * constrain(axisConfig->gyro_authority[axis], GYRO_AUTHORITY_MIN, 100);

        acc->stick[axis] += getThrowSetpoint(axis) / getSetpointFullRate(axis);
        acc->gyro[axis] += pd[axis].gyroRate;
        acc->damping[axis] += damping;
        acc->throwOut[axis] += pd[axis].F;
        acc->capped[axis] |= fabsf(damping) >= cap;
        acc->saturated[axis] |= pidAxisSaturated(axis);
    }
    ta.accCount++;
    ta.accTime += dT;

    if (ta.accTime < 1.0f / TA_SAMPLE_HZ)
        return;

    // A profile switch or an adjustment in flight changes the tune too. The sample it happened
    // in belongs to neither tune and is dropped. The tune is only read again after
    // tuneAdvisorTuneChanged() was called, not on every sample.
    if (armed && ta.tuneChanged) {
        tuneAdvisorTune_t tune;
        tuneAdvisorReadTune(&tune);
        ta.tuneChanged = false;
        if (tuneAdvisorSetTune(&tune)) {
            ta.accCount = 0;
            ta.accTime = 0;
            return;
        }
    }

    const float k = 1.0f / ta.accCount;
    acc->valid = ta.accValid;
    acc->throttle *= k;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        acc->stick[axis] *= k;
        acc->gyro[axis] *= k;
        acc->damping[axis] *= k;
        acc->throwOut[axis] *= k;
    }

    tuneAdvisorProcessSample(acc);

    ta.accCount = 0;
    ta.accTime -= 1.0f / TA_SAMPLE_HZ;
}

#endif // !UNIT_TEST

#endif // USE_TUNE_ADVISOR
