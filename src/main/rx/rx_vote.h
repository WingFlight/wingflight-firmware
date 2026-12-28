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

#include "common/time.h"

// Two-out-of-three vote between receivers, on the four stick channels.
//
// Picks a whole receiver, never a mix of channels. Sources are in priority
// order (0 = main RX, then the backups). A source is voted out when the other
// two agree with each other and both disagree with it. It is let back in once
// it has followed another source through a real stick movement.
//
// A receiver frozen at its last position can't be told from a good one while
// the sticks are still, so agreement without movement never lets it back in.

#define RX_VOTE_SOURCE_COUNT    3
#define RX_VOTE_STICK_COUNT     4

#define RX_VOTE_TOLERANCE_US    100     // sticks closer than this agree
#define RX_VOTE_OUT_MS          150     // disagreement needed to vote a source out
#define RX_VOTE_RETURN_MS       1000    // agreement needed to let it back in
#define RX_VOTE_RETURN_MOVE_US  100     // stick travel it must follow in that time

typedef struct rxVoteInput_s {
    bool fresh;                         // link is up
    float stick[RX_VOTE_STICK_COUNT];   // us
} rxVoteInput_t;

void rxVoteReset(void);

// Call every RX cycle with the latest values of all sources.
void rxVoteUpdate(const rxVoteInput_t input[RX_VOTE_SOURCE_COUNT], timeMs_t nowMs);

// Highest priority fresh source that is not voted out, else the highest
// priority fresh one, else -1.
int rxVoteGetSource(void);

// Bit n set: source n is voted out.
uint8_t rxVoteGetOutvotedMask(void);

// Every source is fresh, none is voted out and no two disagree.
bool rxVoteAllAgree(void);
