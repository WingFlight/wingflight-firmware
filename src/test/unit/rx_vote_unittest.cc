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

/*
 * Two-out-of-three receiver vote. A simulated pilot moves the sticks; each
 * receiver reports them with its own latency and frame period, or a fault.
 */

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <functional>

extern "C" {
#include "platform.h"
#include "rx/rx_vote.h"
}

#include "gtest/gtest.h"

typedef std::function<float(int stick, int ms)> signal_t;

static float still(int, int) { return 1500; }

// Hard circular stir, 3 Hz, full throw
static float stir(int stick, int ms)
{
    return 1500 + 500 * sinf(2 * M_PIf * 3 * ms / 1000.0f + stick * M_PIf / 2);
}

class RxVoteTest : public ::testing::Test {
  protected:
    int now = 5000;
    signal_t pilot = still;
    signal_t source[RX_VOTE_SOURCE_COUNT];
    bool fresh[RX_VOTE_SOURCE_COUNT] = { true, true, true };

    void SetUp() override
    {
        rxVoteReset();
        for (int i = 0; i < RX_VOTE_SOURCE_COUNT; i++)
            source[i] = good();
    }

    signal_t good(int latencyMs = 0, int periodMs = 1)
    {
        return [=](int stick, int ms) { return pilot(stick, (ms / periodMs) * periodMs - latencyMs); };
    }

    signal_t frozen()
    {
        const int at = now;
        const signal_t held = pilot;
        return [=](int stick, int) { return held(stick, at); };
    }

    void run(int ms)
    {
        for (const int end = now + ms; now < end; now++) {
            rxVoteInput_t input[RX_VOTE_SOURCE_COUNT];
            for (int i = 0; i < RX_VOTE_SOURCE_COUNT; i++) {
                input[i].fresh = fresh[i];
                for (int stick = 0; stick < RX_VOTE_STICK_COUNT; stick++)
                    input[i].stick[stick] = source[i](stick, now);
            }
            rxVoteUpdate(input, now);
            everOut |= rxVoteGetOutvotedMask();
        }
    }

    uint8_t everOut = 0;
};

TEST_F(RxVoteTest, AgreeingSourcesKeepMain)
{
    run(1000);
    EXPECT_EQ(0, rxVoteGetSource());
    EXPECT_EQ(0, everOut);
    EXPECT_TRUE(rxVoteAllAgree());
}

TEST_F(RxVoteTest, LatencyDuringHardStickMovementIsNotAFault)
{
    source[0] = good(5, 4);
    source[1] = good(15, 9);
    source[2] = good(22, 14);
    run(500);
    pilot = stir;
    run(10000);
    pilot = still;
    run(1000);
    EXPECT_EQ(0, everOut);
}

TEST_F(RxVoteTest, FullThrowFlicksAreNotAFault)
{
    pilot = [](int, int ms) { return (ms / 300) % 2 ? 2000.0f : 1000.0f; };
    source[0] = good(5, 4);
    source[1] = good(25, 9);
    source[2] = good(30, 20);
    run(10000);
    EXPECT_EQ(0, everOut);
}

TEST_F(RxVoteTest, PresetPositionIsVotedOutWithStillSticks)
{
    run(500);
    source[0] = [](int stick, int) { return stick == 3 ? 1000.0f : 1500.0f; };
    run(140);
    EXPECT_EQ(0, rxVoteGetSource());
    run(120);
    EXPECT_EQ(1, rxVoteGetSource());
    EXPECT_EQ(1, rxVoteGetOutvotedMask());
    EXPECT_FALSE(rxVoteAllAgree());
}

TEST_F(RxVoteTest, FrozenSourceIsVotedOutOnceSticksMove)
{
    run(500);
    source[0] = frozen();
    run(1000);
    EXPECT_EQ(0, everOut);
    pilot = stir;
    run(600);
    EXPECT_EQ(1, rxVoteGetSource());
}

TEST_F(RxVoteTest, NoisySourceIsVotedOut)
{
    run(500);
    pilot = [](int, int ms) { return 1500.0f + (ms / 40) % 2; };
    source[0] = [](int stick, int ms) { return 1000.0f + ((ms / 10) * 7919 + stick * 131) % 1000; };
    run(1000);
    EXPECT_EQ(1, rxVoteGetSource());
}

TEST_F(RxVoteTest, EachSourceCanBeVotedOut)
{
    for (int bad = 0; bad < RX_VOTE_SOURCE_COUNT; bad++) {
        SetUp();
        run(500);
        source[bad] = [](int, int) { return 1900.0f; };
        run(500);
        EXPECT_EQ(1 << bad, rxVoteGetOutvotedMask());
        EXPECT_EQ(bad == 0 ? 1 : 0, rxVoteGetSource());
    }
}

TEST_F(RxVoteTest, FrozenSourceIsNotLetBackInByStillSticks)
{
    run(500);
    source[0] = frozen();
    pilot = stir;
    run(1000);
    ASSERT_EQ(1, rxVoteGetSource());

    // Back at the very position it is frozen at
    pilot = still;
    run(5000);
    EXPECT_EQ(1, rxVoteGetSource());

    // Really back
    source[0] = good();
    run(2000);
    EXPECT_EQ(1, rxVoteGetSource());
    pilot = stir;
    run(2000);
    EXPECT_EQ(0, rxVoteGetSource());
}

TEST_F(RxVoteTest, TwoFrozenSourcesDontOutvoteTheLiveOne)
{
    run(500);
    source[1] = frozen();
    source[2] = frozen();
    pilot = stir;
    run(5000);
    EXPECT_EQ(0, everOut);
    EXPECT_EQ(0, rxVoteGetSource());
}

TEST_F(RxVoteTest, NoMajorityKeepsMain)
{
    run(500);
    source[1] = [](int, int) { return 1200.0f; };
    source[2] = [](int, int) { return 1800.0f; };
    run(2000);
    EXPECT_EQ(0, everOut);
    EXPECT_EQ(0, rxVoteGetSource());
    EXPECT_FALSE(rxVoteAllAgree());
}

TEST_F(RxVoteTest, LostLinksFollowPriority)
{
    run(500);
    fresh[0] = false;
    run(1);
    EXPECT_EQ(1, rxVoteGetSource());
    fresh[1] = false;
    run(1);
    EXPECT_EQ(2, rxVoteGetSource());
    fresh[2] = false;
    run(1);
    EXPECT_EQ(-1, rxVoteGetSource());
    fresh[0] = true;
    run(1);
    EXPECT_EQ(0, rxVoteGetSource());
    EXPECT_FALSE(rxVoteAllAgree());
}

TEST_F(RxVoteTest, TwoSourcesDontVote)
{
    fresh[2] = false;
    run(500);
    source[0] = [](int, int) { return 1900.0f; };
    run(2000);
    EXPECT_EQ(0, everOut);
    EXPECT_EQ(0, rxVoteGetSource());
}

TEST_F(RxVoteTest, VotedOutSourceIsTheLastResort)
{
    run(500);
    source[0] = [](int, int) { return 1900.0f; };
    run(500);
    ASSERT_EQ(1, rxVoteGetSource());

    fresh[1] = false;
    run(500);
    EXPECT_EQ(2, rxVoteGetSource());
    fresh[2] = false;
    run(500);
    EXPECT_EQ(0, rxVoteGetSource());

    // Losing its link doesn't clear the vote
    fresh[0] = false;
    run(500);
    fresh[0] = fresh[1] = true;
    run(500);
    EXPECT_EQ(1, rxVoteGetSource());
}
