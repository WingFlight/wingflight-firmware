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

#include <stdbool.h>
#include <stdint.h>

#include "common/axis.h"

// Statistics run at this rate: each sample is the mean of the PID loops in its block.
#define TA_SAMPLE_HZ            100

// Turn match: stick shape delayed by 0..TA_LAG_MAX samples (10 ms each) against gyro.
#define TA_LAG_MAX              25

// Stick shape (0..1 of the throw) below which a sample says nothing about the turn
#define TA_TURN_STICK_MIN       0.15f

// Throttle bands (0..1)
#define TA_THR_LOW              0.3f
#define TA_THR_HIGH             0.6f

// Stops: bounce-back after a stick release. Stick shape, deg/s and samples
#define TA_STICK_CENTER         0.03f
#define TA_RELEASE_STICK_MIN    0.15f
#define TA_RELEASE_GYRO_MIN     60.0f
#define TA_RELEASE_PEAK_TAIL    10      // keep tracking the peak rate this long after release
#define TA_RELEASE_MIN_QUIET    15      // stick must stay centred this long for the release to count
#define TA_RELEASE_WINDOW       80      // rebound is searched this long after release
#define TA_REBOUND_BIG          0.15f   // rebound fraction counted as a "big" bounce
#define TA_CAPPED_MIN           3       // samples at the gyro_authority cap that make a stop a capped one

// Wobble: a regular swing of the gyro rate while the stick is held still
#define TA_STILL_BAND           0.03f   // stick shape: moving further than this is an input
#define TA_STILL_SETTLE         50      // samples after an input before its answer has died down
#define TA_WOBBLE_AVG_SAMPLES   50.0f   // time constant of the mean rate the swing is taken around
#define TA_WOBBLE_HALF_MIN      4       // samples per half swing: 12.5 Hz
#define TA_WOBBLE_HALF_MAX      25      // 2 Hz
#define TA_WOBBLE_GYRO_MIN      10.0f   // deg/s peak
#define TA_WOBBLE_SURFACE_MIN   0.005f  // peak P + D, 1 = full travel: less than this is not the gyro's doing
#define TA_WOBBLE_KEEP          0.6f    // each half swing at least this much of the one before: not dying out
#define TA_WOBBLE_HALVES        6       // half swings in a row before it counts

// Samples count as "flying" only if the body rotated this fast within the last TA_MOTION_HOLD
// samples. Excludes armed-on-the-ground stick checks, where the stick moves and the gyro doesn't.
// Straight flight between turns has a longer time, as the wobble shows there.
#define TA_MOTION_RATE          40.0f
#define TA_MOTION_HOLD          200
#define TA_STEADY_HOLD          3000

typedef enum {
    TA_THR_BAND_LOW = 0,
    TA_THR_BAND_MID,
    TA_THR_BAND_HIGH,
    TA_THR_BAND_COUNT
} taThrBand_e;

// One 10 ms sample
typedef struct {
    bool valid;                         // armed, airborne, plain DAMPED flight
    float throttle;                     // 0..1
    float stick[XYZ_AXIS_COUNT];        // -1..1, stick after expo, in the gyro's sense
    float gyro[XYZ_AXIS_COUNT];         // deg/s
    float damping[XYZ_AXIS_COUNT];      // P + D, surface units (1 = full travel)
    float throwOut[XYZ_AXIS_COUNT];     // the stick's surface command, surface units
    bool capped[XYZ_AXIS_COUNT];        // P + D at the gyro_authority cap
    bool saturated[XYZ_AXIS_COUNT];
} tuneAdvisorSample_t;

typedef struct {
    uint32_t steady;                    // samples flown with the stick held still
    uint32_t wobble;                    // of those, samples in a wobble
} taWobbleBand_t;

// Per-axis results, as reported over MSP
typedef struct {
    // Turn: how fast the aircraft turns for the stick, at the delay that fits best
    uint32_t turnCount;
    float turnRate;                     // deg/s at full stick
    float turnCorr;                     // -1..1, how consistent that is
    uint16_t turnLagMs;
    float stickLoss;                    // share of the stick's travel P + D take away, 0..1

    // Stick releases
    uint16_t releases;
    uint16_t bigRebounds;               // rebound >= TA_REBOUND_BIG of the peak rate
    uint16_t cappedStops;               // P + D reached the gyro_authority cap
    float meanRebound;                  // rebound / peak rate
    float meanCounter;                  // peak P + D against the turn after the release

    taWobbleBand_t wobble[TA_THR_BAND_COUNT];
    float wobbleHz;
} tuneAdvisorAxis_t;

// The tune a set of statistics was measured on
typedef struct {
    uint32_t pidHash;                   // every PID profile setting that changes what is measured
    uint32_t rateHash;                  // the same for the rate profile
    uint8_t pidProfile;                 // index
    uint8_t rateProfile;                // index

    // What the clients work their advice out from
    uint16_t axisHash[XYZ_AXIS_COUNT];  // the settings of both profiles that act on this axis
    uint16_t P[XYZ_AXIS_COUNT];
    uint16_t D[XYZ_AXIS_COUNT];
    uint8_t authority[XYZ_AXIS_COUNT];  // gyro_authority
    uint16_t stickRate[XYZ_AXIS_COUNT]; // damped_stick_rate
} tuneAdvisorTune_t;

void tuneAdvisorReset(void);

// Arming: from here on, the set with more data from this flight is the one reported
void tuneAdvisorStartFlight(void);

// Count into the statistics of this tune from now on. Returns false if it was the current one.
bool tuneAdvisorSetTune(const tuneAdvisorTune_t *tune);

// The active profiles' tune
void tuneAdvisorReadTune(tuneAdvisorTune_t *tune);

// The tune the reported statistics were measured on. Returns false if there are none yet.
bool tuneAdvisorGetTune(tuneAdvisorTune_t *out);

// One 10 ms sample. Exposed for unit tests; the flight code calls tuneAdvisorUpdate().
void tuneAdvisorProcessSample(const tuneAdvisorSample_t *sample);

// Every PID loop, after pidController()
void tuneAdvisorUpdate(float dT);

// A profile or a setting in the tune hashes changed: the next armed sample checks it
#ifdef USE_TUNE_ADVISOR
void tuneAdvisorTuneChanged(void);
#else
static inline void tuneAdvisorTuneChanged(void) {}
#endif

void tuneAdvisorGetAxis(int axis, tuneAdvisorAxis_t *out);
uint32_t tuneAdvisorGetValidSamples(void);
bool tuneAdvisorIsCollecting(void);
