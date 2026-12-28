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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_RX_INPUT_BACKUP

#include "common/maths.h"
#include "common/utils.h"

#include "rx/rx_vote.h"

// Links have different latency, so while a stick moves two good receivers
// report different values at any one instant. Sources are compared by the range
// each has covered in the last 60-80 ms instead: they agree if each range lies
// inside the other. The margin grows with the other's own movement, which covers
// the delay between them, while a noisy source still falls outside a steady one.
#define SLOT_COUNT  4
#define SLOT_MS     20

typedef struct voteSource_s {
    bool fresh;
    float last[RX_VOTE_STICK_COUNT];
    float slotMin[SLOT_COUNT][RX_VOTE_STICK_COUNT];
    float slotMax[SLOT_COUNT][RX_VOTE_STICK_COUNT];
    float min[RX_VOTE_STICK_COUNT];
    float max[RX_VOTE_STICK_COUNT];
    timeMs_t lastChangeMs;
} voteSource_t;

typedef struct votePair_s {
    bool valid;                         // both sources fresh, `near` and `sinceMs` are current
    bool near;
    timeMs_t sinceMs;                   // when `near` last changed
    float travelMin[2][RX_VOTE_STICK_COUNT];    // range covered by each since then
    float travelMax[2][RX_VOTE_STICK_COUNT];
} votePair_t;

// Pair n is made of the two sources other than n
static const uint8_t pairSource[RX_VOTE_SOURCE_COUNT][2] = { { 1, 2 }, { 0, 2 }, { 0, 1 } };

static voteSource_t sources[RX_VOTE_SOURCE_COUNT];
static votePair_t pairs[RX_VOTE_SOURCE_COUNT];
static uint8_t outvotedMask;
static uint8_t slotIndex;
static timeMs_t slotStartMs;
static timeMs_t voteNowMs;

void rxVoteReset(void)
{
    memset(sources, 0, sizeof(sources));
    memset(pairs, 0, sizeof(pairs));
    outvotedMask = 0;
    slotIndex = 0;
    slotStartMs = 0;
    voteNowMs = 0;
}

static void startSlot(voteSource_t *src, int slot, const float *stick)
{
    memcpy(src->slotMin[slot], stick, sizeof(src->slotMin[slot]));
    memcpy(src->slotMax[slot], stick, sizeof(src->slotMax[slot]));
}

static void updateSource(voteSource_t *src, const rxVoteInput_t *in, bool newSlot, timeMs_t nowMs)
{
    if (!in->fresh) {
        src->fresh = false;
        return;
    }

    if (!src->fresh) {
        // Link just came up: forget what it sent before
        for (int slot = 0; slot < SLOT_COUNT; slot++) {
            startSlot(src, slot, in->stick);
        }
        src->lastChangeMs = nowMs;
        src->fresh = true;
    } else {
        if (newSlot) {
            startSlot(src, slotIndex, in->stick);
        }
        for (int i = 0; i < RX_VOTE_STICK_COUNT; i++) {
            if (in->stick[i] != src->last[i]) {
                src->lastChangeMs = nowMs;
            }
        }
    }

    for (int i = 0; i < RX_VOTE_STICK_COUNT; i++) {
        src->last[i] = in->stick[i];
        src->slotMin[slotIndex][i] = MIN(src->slotMin[slotIndex][i], in->stick[i]);
        src->slotMax[slotIndex][i] = MAX(src->slotMax[slotIndex][i], in->stick[i]);

        src->min[i] = src->slotMin[0][i];
        src->max[i] = src->slotMax[0][i];
        for (int slot = 1; slot < SLOT_COUNT; slot++) {
            src->min[i] = MIN(src->min[i], src->slotMin[slot][i]);
            src->max[i] = MAX(src->max[i], src->slotMax[slot][i]);
        }
    }
}

static bool isInside(const voteSource_t *a, const voteSource_t *b)
{
    for (int i = 0; i < RX_VOTE_STICK_COUNT; i++) {
        const float margin = RX_VOTE_TOLERANCE_US + (b->max[i] - b->min[i]) / 2;
        if (a->min[i] < b->min[i] - margin || a->max[i] > b->max[i] + margin) {
            return false;
        }
    }
    return true;
}

static bool isNear(const voteSource_t *a, const voteSource_t *b)
{
    return isInside(a, b) && isInside(b, a);
}

static void updatePair(votePair_t *pair, const uint8_t index[2], timeMs_t nowMs)
{
    const voteSource_t *a = &sources[index[0]];
    const voteSource_t *b = &sources[index[1]];

    if (!a->fresh || !b->fresh) {
        pair->valid = false;
        return;
    }

    const bool near = isNear(a, b);
    const bool restart = !pair->valid || near != pair->near;

    if (restart) {
        pair->valid = true;
        pair->near = near;
        pair->sinceMs = nowMs;
    }

    for (int n = 0; n < 2; n++) {
        const float *last = sources[index[n]].last;
        for (int i = 0; i < RX_VOTE_STICK_COUNT; i++) {
            pair->travelMin[n][i] = restart ? last[i] : MIN(pair->travelMin[n][i], last[i]);
            pair->travelMax[n][i] = restart ? last[i] : MAX(pair->travelMax[n][i], last[i]);
        }
    }
}

static bool isApart(const votePair_t *pair, timeMs_t nowMs)
{
    return pair->valid && !pair->near && cmp32(nowMs, pair->sinceMs) >= RX_VOTE_OUT_MS;
}

// Both have followed the same stick movement for long enough
static bool hasTracked(const votePair_t *pair, timeMs_t nowMs)
{
    if (!pair->valid || !pair->near || cmp32(nowMs, pair->sinceMs) < RX_VOTE_RETURN_MS) {
        return false;
    }
    for (int i = 0; i < RX_VOTE_STICK_COUNT; i++) {
        if (pair->travelMax[0][i] - pair->travelMin[0][i] >= RX_VOTE_RETURN_MOVE_US &&
            pair->travelMax[1][i] - pair->travelMin[1][i] >= RX_VOTE_RETURN_MOVE_US) {
            return true;
        }
    }
    return false;
}

static bool changedSince(const voteSource_t *src, timeMs_t sinceMs)
{
    return cmp32(src->lastChangeMs, sinceMs) > 0;
}

static bool shouldVoteOut(int suspect, timeMs_t nowMs)
{
    const int a = pairSource[suspect][0];
    const int b = pairSource[suspect][1];
    const votePair_t *majority = &pairs[suspect];
    const votePair_t *withA = &pairs[b];        // suspect and a
    const votePair_t *withB = &pairs[a];        // suspect and b

    // A source that is itself voted out has no vote
    if (outvotedMask & (BIT(suspect) | BIT(a) | BIT(b))) {
        return false;
    }

    if (!majority->valid || !majority->near || !isApart(withA, nowMs) || !isApart(withB, nowMs)) {
        return false;
    }

    // Two receivers that lost their signal and silently hold the last position
    // agree with each other. If neither has changed at all since the
    // disagreement began while the suspect has, they may be frozen and the
    // suspect the only live link. Any change on either one settles it.
    const timeMs_t sinceMs = cmp32(withA->sinceMs, withB->sinceMs) > 0 ? withA->sinceMs : withB->sinceMs;
    if (!changedSince(&sources[a], sinceMs) && !changedSince(&sources[b], sinceMs) &&
        changedSince(&sources[suspect], sinceMs)) {
        return false;
    }

    return true;
}

static bool shouldLetBackIn(int suspect, timeMs_t nowMs)
{
    const int a = pairSource[suspect][0];
    const int b = pairSource[suspect][1];

    return (!(outvotedMask & BIT(a)) && hasTracked(&pairs[b], nowMs)) ||
           (!(outvotedMask & BIT(b)) && hasTracked(&pairs[a], nowMs));
}

void rxVoteUpdate(const rxVoteInput_t input[RX_VOTE_SOURCE_COUNT], timeMs_t nowMs)
{
    voteNowMs = nowMs;

    const bool newSlot = cmp32(nowMs, slotStartMs) >= SLOT_MS;
    if (newSlot) {
        slotIndex = (slotIndex + 1) % SLOT_COUNT;
        slotStartMs = nowMs;
    }

    for (int i = 0; i < RX_VOTE_SOURCE_COUNT; i++) {
        updateSource(&sources[i], &input[i], newSlot, nowMs);
    }
    for (int i = 0; i < RX_VOTE_SOURCE_COUNT; i++) {
        updatePair(&pairs[i], pairSource[i], nowMs);
    }

    for (int i = 0; i < RX_VOTE_SOURCE_COUNT; i++) {
        if (outvotedMask & BIT(i)) {
            if (shouldLetBackIn(i, nowMs)) {
                outvotedMask &= ~BIT(i);
            }
        } else if (shouldVoteOut(i, nowMs)) {
            outvotedMask |= BIT(i);
        }
    }
}

int rxVoteGetSource(void)
{
    int fallback = -1;
    for (int i = 0; i < RX_VOTE_SOURCE_COUNT; i++) {
        if (sources[i].fresh) {
            if (!(outvotedMask & BIT(i))) {
                return i;
            }
            if (fallback < 0) {
                fallback = i;
            }
        }
    }
    return fallback;
}

uint8_t rxVoteGetOutvotedMask(void)
{
    return outvotedMask;
}

bool rxVoteAllAgree(void)
{
    for (int i = 0; i < RX_VOTE_SOURCE_COUNT; i++) {
        if (!sources[i].fresh || (outvotedMask & BIT(i)) || isApart(&pairs[i], voteNowMs)) {
            return false;
        }
    }
    return true;
}

#endif // USE_RX_INPUT_BACKUP
