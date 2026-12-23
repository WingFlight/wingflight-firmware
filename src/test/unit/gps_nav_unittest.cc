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
 */

// GPS nav guidance: loiter orbit direction and convergence, bank slew, altitude hold gain and
// damping, turn coordination and nav throttle, GPS health gating and dead reckoning.

#include <cmath>

#include "gtest/gtest.h"

extern "C" {
#include "common/axis.h"
#include "fc/runtime_config.h"
#include "flight/gps_nav.h"
#include "flight/imu.h"
#include "io/gps.h"
#include "pg/gps_nav.h"
#include "pg/pg.h"
}

extern "C" {
// Stubs for what gps_nav.c pulls in.
gpsSolutionData_t gpsSol;
int32_t GPS_home[2];
attitudeEulerAngles_t attitude;
bool gpsIsHealthy(void) { return true; }
bool stubNavProvider = true;  // u-blox
bool gpsProviderSupportsNav(void) { return stubNavProvider; }
// STATE(GPS_FIX_HOME) (navCanRTH()) reads this global directly, same as the real firmware.
uint8_t stateFlags = 0;
// Settable by tests directly, same pattern as gpsSol.llh.lat/lon below.
int32_t stubAltitudeCm = 0;
int getEstimatedAltitudeCm(void) { return stubAltitudeCm; }
int32_t stubVarioCms = 0;
int getEstimatedVarioCms(void) { return stubVarioCms; }
bool stubHasAltitude = true;
bool hasEstimatedAltitude(void) { return stubHasAltitude; }

// Every millis() call advances the clock by stubMillisStep. The default of 10 s is long enough
// that the bank slew limit never bites, so tests see the unslewed bank command; the slew test
// shortens it.
timeMs_t stubMillis = 0;
timeMs_t stubMillisStep = 10000;
timeMs_t millis(void) { stubMillis += stubMillisStep; return stubMillis; }

// Same contract as io/gps.c: the bearing FROM the current position TO the destination, in
// centidegrees clockwise from north, in [0, 36000). Positions are 1e-7 degrees. Flat-earth with
// no longitude scaling, which is exact on the equator where these tests are placed.
void GPS_calc_longitude_scaling(int32_t) {}

void GPS_distance_cm_bearing(int32_t *currentLat1, int32_t *currentLon1, int32_t *destinationLat2,
                             int32_t *destinationLon2, uint32_t *dist, int32_t *bearing)
{
    const double north = *destinationLat2 - *currentLat1;
    const double east = *destinationLon2 - *currentLon1;
    *dist = static_cast<uint32_t>(std::sqrt(north * north + east * east) * 1.1119);
    // M_PI isn't standard C++ (only guaranteed under platform-specific feature-test macros,
    // e.g. missing by default on MinGW's <cmath>), so use a literal instead.
    constexpr double kPi = 3.14159265358979323846;
    double degrees = std::atan2(east, north) * 180.0 / kPi;
    if (degrees < 0) {
        degrees += 360.0;
    }
    *bearing = static_cast<int32_t>(std::lround(degrees * 100.0)) % 36000;
}
}

namespace {

constexpr double kPi = 3.14159265358979323846;

// 1e-7 degrees per meter at the equator: 1 degree of latitude is 111.19 km.
constexpr int32_t UNITS_PER_METER = 90;

constexpr int32_t RADIUS_M = 75;

constexpr int32_t NORTH = 0, EAST = 900, SOUTH = 1800, WEST = 2700;       // decidegrees

struct Side {
    const char *name;
    int32_t dLat;       // where the aircraft is relative to the target, in 1e-7 degrees
    int32_t dLon;
    int32_t clockwise;  // the ground course a clockwise orbit needs there, in decidegrees
};

// On the loiter circle. Seen from above with north up: clockwise means south of the target flies
// west, west flies north, north flies east, east flies south.
const Side SIDES[] = {
    { "south of target", -RADIUS_M * UNITS_PER_METER, 0, WEST },
    { "west of target", 0, -RADIUS_M * UNITS_PER_METER, NORTH },
    { "north of target", RADIUS_M * UNITS_PER_METER, 0, EAST },
    { "east of target", 0, RADIUS_M * UNITS_PER_METER, SOUTH },
};

int32_t opposite(int32_t decidegrees)
{
    return (decidegrees + 1800) % 3600;
}

// Bank in centidegrees a coordinated turn needs to fly a circle of radius r at speed v.
int32_t curvatureBankCdeg(double speedMs, double radiusM)
{
    return static_cast<int32_t>(std::lround(std::atan2(speedMs * speedMs, 9.80665 * radiusM) * 180.0 / kPi * 100.0));
}

class GpsNavLoiterTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        gpsNavConfigMutable()->loiterRadiusM = RADIUS_M;
        gpsNavConfigMutable()->minSats = 6;
        gpsNavConfigMutable()->maxBankAngleDeg = 30;
        gpsNavConfigMutable()->bearingKp = 100;
        gpsSol.numSat = 12;
        gpsSol.llh.lat = 0;
        gpsSol.llh.lon = 0;
        gpsSol.groundSpeed = 1500; // 15 m/s
        stubMillisStep = 10000;
        stateFlags = GPS_FIX; // navIsHealthy() requires a fix, not just numSat/link health
    }

    // Start loitering about the origin, then put the aircraft at (dLat, dLon) flying `course`.
    // Returns the roll command in centidegrees; positive is a turn to the right.
    int32_t rollAt(int32_t dLat, int32_t dLon, uint8_t direction, int32_t course)
    {
        gpsNavConfigMutable()->loiterDirection = direction;
        gpsSol.llh.lat = 0;
        gpsSol.llh.lon = 0;
        navLoiterStart();

        gpsSol.llh.lat = dLat;
        gpsSol.llh.lon = dLon;
        gpsSol.groundCourse = static_cast<uint16_t>(course);
        updateGpsNav();
        return navAngle[AI_ROLL];
    }

    int32_t rollAt(const Side &side, uint8_t direction, int32_t course)
    {
        return rollAt(side.dLat, side.dLon, direction, course);
    }
};

TEST_F(GpsNavLoiterTest, ClockwiseTangentOnTheCircleBanksJustForTheCurvature)
{
    // Flying the clockwise tangent on the circle needs no correction, only the steady right bank
    // that keeps the aircraft turning round the circle.
    const int32_t expected = curvatureBankCdeg(15.0, RADIUS_M);
    for (const Side &side : SIDES) {
        EXPECT_NEAR(expected, rollAt(side, NAV_LOITER_CW, side.clockwise), 60) << side.name;
    }
}

TEST_F(GpsNavLoiterTest, AnticlockwiseTangentOnTheCircleBanksLeftForTheCurvature)
{
    const int32_t expected = -curvatureBankCdeg(15.0, RADIUS_M);
    for (const Side &side : SIDES) {
        EXPECT_NEAR(expected, rollAt(side, NAV_LOITER_CCW, opposite(side.clockwise)), 60) << side.name;
    }
}

TEST_F(GpsNavLoiterTest, ClockwiseTurnsAnAircraftFlyingTheWrongWayAround)
{
    // Flying the anticlockwise tangent while a clockwise orbit is wanted is a 180 degree error,
    // which saturates the bank command at the limit.
    for (const Side &side : SIDES) {
        EXPECT_EQ(30 * 100, std::abs(rollAt(side, NAV_LOITER_CW, opposite(side.clockwise)))) << side.name;
    }
}

TEST_F(GpsNavLoiterTest, ClockwiseBanksRightWhenTheCourseIsLeftOfTheTangent)
{
    // South of the target a clockwise orbit flies west. Heading south-west is left of west, so
    // the aircraft has to turn right to reach it.
    EXPECT_GT(rollAt(SIDES[0], NAV_LOITER_CW, 2250), 0);
    // Heading north-west is right of west, so it has to turn left.
    EXPECT_LT(rollAt(SIDES[0], NAV_LOITER_CW, 3150), 0);
}

TEST_F(GpsNavLoiterTest, OutsideTheCircleTheTangentIsCorrectedInward)
{
    // 1.5x the radius south, flying the clockwise tangent (west): the target is to the right, so
    // the aircraft must turn right, harder than just following the circle -- the old controller's
    // bare tangent had no such radial correction and drifted outward.
    const int32_t onCircle = rollAt(SIDES[0], NAV_LOITER_CW, WEST);
    const int32_t outside = rollAt(-RADIUS_M * 3 / 2 * UNITS_PER_METER, 0, NAV_LOITER_CW, WEST);
    EXPECT_GT(outside, onCircle + 1000);
}

TEST_F(GpsNavLoiterTest, InsideTheCircleTheTangentIsCorrectedOutward)
{
    // Half the radius south, flying the clockwise tangent: turn left, away from the target.
    EXPECT_LT(rollAt(-RADIUS_M / 2 * UNITS_PER_METER, 0, NAV_LOITER_CW, WEST), 0);
}

TEST_F(GpsNavLoiterTest, FarOutsideHeadsNearlyStraightAtTheTarget)
{
    // Ten radii south, flying north at the target: only a few degrees off the desired track,
    // whichever way the orbit will go.
    const int32_t farSouth = -10 * RADIUS_M * UNITS_PER_METER;
    EXPECT_LT(std::abs(rollAt(farSouth, 0, NAV_LOITER_CW, NORTH)), 500);
    EXPECT_LT(std::abs(rollAt(farSouth, 0, NAV_LOITER_CCW, NORTH)), 500);
}

TEST_F(GpsNavLoiterTest, BankCommandIsSlewLimited)
{
    // 100 ms after engaging, a saturating correction may only have ramped 45 deg/s * 0.1 s.
    stubMillisStep = 100;
    EXPECT_EQ(450, std::abs(rollAt(SIDES[0], NAV_LOITER_CW, opposite(SIDES[0].clockwise))));
}

// Orbit radius: the set radius, widened to the tightest circle the bank limit holds at speed.
class GpsNavOrbitRadiusTest : public GpsNavLoiterTest {
  protected:
    void SetUp() override
    {
        GpsNavLoiterTest::SetUp();
        gpsNavConfigMutable()->loiterRadiusM = 50;
        gpsNavConfigMutable()->maxBankAngleDeg = 25;
    }

    // V^2 / (g * tan(25 deg)) in metres: 49.2 m at 15 m/s, 87.5 m at 20 m/s.
    static double minRadiusM(double speedMs)
    {
        return speedMs * speedMs / (9.80665 * std::tan(25.0 * kPi / 180.0));
    }

    static int32_t southOf(double metres)
    {
        return -static_cast<int32_t>(std::lround(metres * UNITS_PER_METER));
    }
};

TEST_F(GpsNavOrbitRadiusTest, DefaultsAre50mAnd25Degrees)
{
    pgResetAll();
    EXPECT_EQ(50, gpsNavConfig()->loiterRadiusM);
    EXPECT_EQ(25, gpsNavConfig()->maxBankAngleDeg);
}

TEST_F(GpsNavOrbitRadiusTest, SlowModelFliesTheSetRadius)
{
    // 15 m/s can hold 50 m inside 25 deg: on the 50 m circle, flying its tangent, the bank is just
    // the curvature, with no outward correction.
    gpsSol.groundSpeed = 1500;
    EXPECT_NEAR(curvatureBankCdeg(15.0, 50), rollAt(southOf(50), 0, NAV_LOITER_CW, WEST), 60);
}

TEST_F(GpsNavOrbitRadiusTest, FastModelWidensToWhatTheBankLimitHolds)
{
    // 20 m/s needs about 39 deg for 50 m. The circle flown is the 87.5 m one 25 deg holds.
    gpsSol.groundSpeed = 2000;
    const double radiusM = minRadiusM(20.0);

    // On that circle, flying its tangent: the bank for its curvature, which is the 25 deg limit.
    EXPECT_NEAR(curvatureBankCdeg(20.0, radiusM), rollAt(southOf(radiusM), 0, NAV_LOITER_CW, WEST), 60);

    // At 50 m it is inside the circle flown, so it turns outward (left) rather than banking hard
    // right at the limit trying to hold 50 m.
    EXPECT_LT(rollAt(southOf(50), 0, NAV_LOITER_CW, WEST), 0);
}

TEST_F(GpsNavOrbitRadiusTest, RadiusHoldsThroughTheSlowSideOfAWindyOrbit)
{
    // Downwind at 20 m/s, then 10 s later upwind at 15 m/s, 50 m south flying the tangent. Sized
    // on the instantaneous 15 m/s this would be on the circle and bank right; the decaying peak
    // (19.5 m/s, an 83 m circle) keeps it inside the circle, so it still turns outward.
    gpsNavConfigMutable()->loiterDirection = NAV_LOITER_CW;
    gpsSol.llh.lat = 0;
    gpsSol.llh.lon = 0;
    gpsSol.groundSpeed = 2000;
    navLoiterStart();

    gpsSol.llh.lat = southOf(minRadiusM(20.0));
    gpsSol.groundCourse = WEST;
    updateGpsNav();

    gpsSol.llh.lat = southOf(50);
    gpsSol.groundSpeed = 1500;
    updateGpsNav();
    EXPECT_LT(navAngle[AI_ROLL], 0);
}

// Altitude hold (regression tests for H-3, see Flight Dynamics tech reference, and for the gain
// being applied in the wrong unit). Pitch in this codebase's convention is positive NOSE-DOWN,
// same as attitude.raw[]/navAngle[] throughout (see gps_nav.c's own comment: bench-confirmed
// +900 = nose-down / -900 = nose-up). Below target altitude
// must command a negative (nose-up, climb) pitch target; above target must command positive.
class GpsNavAltitudeTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        gpsNavConfigMutable()->minSats = 6;
        gpsNavConfigMutable()->maxPitchAngleDeg = 15;
        gpsNavConfigMutable()->altitudeKp = 100; // 1.0 deg pitch per meter of altitude error
        gpsNavConfigMutable()->altitudeKd = 200; // 2.0 deg pitch per m/s of climb rate
        gpsNavConfigMutable()->rthAltitudeM = 50;
        gpsSol.numSat = 12;
        gpsSol.llh.lat = 0;
        gpsSol.llh.lon = 0;
        GPS_home[GPS_LATITUDE] = 0;
        GPS_home[GPS_LONGITUDE] = 0;
        stubAltitudeCm = 0;
        stubVarioCms = 0;
        stubHasAltitude = true;
        stubMillisStep = 10000;
        // navIsHealthy() requires a fix, not just numSat/link health; RTH needs a home as well.
        stateFlags = GPS_FIX | GPS_FIX_HOME;
    }

    // Starts an RTH toward GPS_home (0,0) with the configured rthAltitudeM as target, then
    // reports the current altitude and climb rate and returns the resulting pitch command in
    // centidegrees.
    int32_t pitchAt(int32_t currentAltitudeM, int32_t climbRateCms = 0)
    {
        navRthStart();
        stubAltitudeCm = currentAltitudeM * 100;
        stubVarioCms = climbRateCms;
        updateGpsNav();
        return navAngle[AI_PITCH];
    }
};

TEST_F(GpsNavAltitudeTest, BelowTargetCommandsNoseUp)
{
    // 50 m target, aircraft at 30 m: 20 m below, needs to climb -> negative (nose-up) pitch.
    EXPECT_LT(pitchAt(30), 0);
}

TEST_F(GpsNavAltitudeTest, AboveTargetCommandsNoseDown)
{
    // 50 m target, aircraft at 70 m: 20 m above, needs to descend -> positive (nose-down) pitch.
    EXPECT_GT(pitchAt(70), 0);
}

TEST_F(GpsNavAltitudeTest, AtTargetCommandsLevelPitch)
{
    EXPECT_EQ(0, pitchAt(50));
}

TEST_F(GpsNavAltitudeTest, AltitudeKpIsDegreesPerMeterInHundredths)
{
    // altitudeKp 100 is 1.0 deg per meter: 10 m low is 10 deg nose-up. This used to come out as
    // 1 deg (the gain was applied in decidegrees), which sank the aircraft through every RTH.
    EXPECT_EQ(-1000, pitchAt(40));
}

TEST_F(GpsNavAltitudeTest, ClimbRateDampsTheCorrection)
{
    // 10 m low but already climbing at 3 m/s: 10 deg - 2 deg/(m/s) * 3 m/s = 4 deg nose-up.
    EXPECT_EQ(-400, pitchAt(40, 300));
}

TEST_F(GpsNavAltitudeTest, NoAltitudeEstimateHoldsLevelPitch)
{
    // No baro and no usable GPS altitude: the estimate reads 0, 50 m under the RTH altitude.
    // That must not become a full nose-up command.
    stubHasAltitude = false;
    EXPECT_EQ(0, pitchAt(0));
}

TEST_F(GpsNavAltitudeTest, LoiterWithoutAltitudeAtEngageHoldsTheFirstRealOne)
{
    stubHasAltitude = false;
    stubAltitudeCm = 0;
    navLoiterStart();
    updateGpsNav();
    EXPECT_EQ(0, navAngle[AI_PITCH]);

    // Altitude appears at 80 m: that becomes the hold altitude, not the 0 read at engage.
    stubHasAltitude = true;
    stubAltitudeCm = 8000;
    updateGpsNav();
    EXPECT_EQ(0, navAngle[AI_PITCH]);
    stubAltitudeCm = 7000; // 10 m low -> 10 deg nose-up
    updateGpsNav();
    EXPECT_EQ(-1000, navAngle[AI_PITCH]);
}

TEST_F(GpsNavAltitudeTest, PitchIsClampedToMaxPitchAngleDeg)
{
    // Grossly below target: clamped to -maxPitchAngleDeg (15 deg = 1500 centidegrees).
    EXPECT_EQ(-1500, pitchAt(-1000));
    // Grossly above target: clamped to +maxPitchAngleDeg.
    EXPECT_EQ(1500, pitchAt(1000));
}

// Coordinated-turn yaw rate and nav throttle.
class GpsNavTurnTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        gpsNavConfigMutable()->minSats = 6;
        gpsSol.numSat = 12;
        gpsSol.llh.lat = 0;
        gpsSol.llh.lon = 0;
        gpsSol.groundSpeed = 2000; // 20 m/s
        attitude.values.roll = 0;
        attitude.values.pitch = 0;
        stubMillisStep = 10000;
        stateFlags = GPS_FIX;
        navLoiterStart();
    }
};

TEST_F(GpsNavTurnTest, LevelFlightNeedsNoYaw)
{
    EXPECT_FLOAT_EQ(0.0f, navTurnCoordinationYawRate());
}

TEST_F(GpsNavTurnTest, RightBankYawsAtTheCoordinatedRateWithTheGyroSign)
{
    // 30 deg right bank at 20 m/s: g*sin(30)/V = 0.245 rad/s = 14.05 deg/s. A right turn reads
    // negative on the yaw gyro, so the setpoint must be negative too.
    attitude.values.roll = 300;
    EXPECT_NEAR(-14.05f, navTurnCoordinationYawRate(), 0.1f);
    attitude.values.roll = -300;
    EXPECT_NEAR(14.05f, navTurnCoordinationYawRate(), 0.1f);
}

TEST_F(GpsNavTurnTest, TurnCoordinationScalesWithItsGainAndCanBeDisabled)
{
    attitude.values.roll = 300;
    gpsNavConfigMutable()->turnCoordination = 50;
    EXPECT_NEAR(-7.03f, navTurnCoordinationYawRate(), 0.1f);
    gpsNavConfigMutable()->turnCoordination = 0;
    EXPECT_FLOAT_EQ(0.0f, navTurnCoordinationYawRate());
}

TEST_F(GpsNavTurnTest, NoYawWhenNavIsNotActive)
{
    attitude.values.roll = 300;
    navStop();
    EXPECT_FLOAT_EQ(0.0f, navTurnCoordinationYawRate());
}

TEST_F(GpsNavTurnTest, SlowGroundSpeedIsFlooredSoTheYawRateStaysSane)
{
    // At a reported 0 m/s the rate is worked out at the 8 m/s floor, not divided by zero.
    attitude.values.roll = 300;
    gpsSol.groundSpeed = 0;
    EXPECT_NEAR(-35.1f, navTurnCoordinationYawRate(), 0.2f);
}

TEST_F(GpsNavTurnTest, NavThrottleIsAPercentage)
{
    EXPECT_FLOAT_EQ(0.65f, navGetThrottle()); // default (pg/gps_nav.c, raised to 65 in #186)
    gpsNavConfigMutable()->throttle = 45;
    EXPECT_FLOAT_EQ(0.45f, navGetThrottle());
}

// navIsHealthy()/nav.active health handling. UBLOX PVT sets gpsSol.numSat from the frame's
// numSV field unconditionally, independent of whether that frame carried a valid 3D fix (see
// gps.c's UBLOX_parse_gps()), so a receiver can report a healthy satellite count with
// STATE(GPS_FIX) false. Regression tests for that gap, and for the switch-latch bug where a
// temporary health loss left nav permanently disengaged until the pilot cycled the mode switch.
class GpsNavHealthTest : public ::testing::Test {
  protected:
    void SetUp() override
    {
        pgResetAll();
        gpsNavConfigMutable()->loiterRadiusM = RADIUS_M;
        gpsNavConfigMutable()->minSats = 6;
        gpsNavConfigMutable()->maxBankAngleDeg = 30;
        gpsNavConfigMutable()->bearingKp = 100;
        gpsSol.numSat = 12;
        gpsSol.llh.lat = 0;
        gpsSol.llh.lon = 0;
        stubMillisStep = 10000;
        stubMillis += 60000; // so no test sees a still-fresh estimate left by the one before
        stateFlags = GPS_FIX;
    }

    // Puts the aircraft on the circle south of the loiter target, flying the wrong way around a
    // clockwise orbit -- the same "grossly wrong" setup GpsNavLoiterTest uses, so a healthy
    // update always commands a full-scale (nonzero, saturated) roll correction here.
    void placeAircraftForNonzeroRoll()
    {
        gpsNavConfigMutable()->loiterDirection = NAV_LOITER_CW;
        gpsSol.llh.lat = -RADIUS_M * UNITS_PER_METER;
        gpsSol.llh.lon = 0;
        gpsSol.groundCourse = EAST; // opposite of the CW tangent (WEST) at this position
    }
};

TEST_F(GpsNavHealthTest, HealthySatCountWithNoFixCommandsNothing)
{
    navLoiterStart();
    placeAircraftForNonzeroRoll();

    // numSat stays 12 (well above minSats): link/sat-count alone must not pass. The 10 s clock
    // step is past the dead-reckoning window, so nothing bridges the gap either.
    stateFlags = 0;
    updateGpsNav();

    EXPECT_EQ(0, navAngle[AI_ROLL]);
}

TEST_F(GpsNavHealthTest, ResumesTowardOriginalTargetAfterFixIsReacquired)
{
    navLoiterStart();
    placeAircraftForNonzeroRoll();

    updateGpsNav();
    const int32_t healthyRoll = navAngle[AI_ROLL];
    ASSERT_NE(0, healthyRoll) << "test setup should command a nonzero correction when healthy";

    // Fix lost mid-session for longer than dead reckoning bridges (the 10 s clock step), with the
    // switch/mode still engaged -- core.c never calls navLoiterStart() again while the pilot
    // leaves the switch on.
    stateFlags = 0;
    updateGpsNav();
    EXPECT_EQ(0, navAngle[AI_ROLL]) << "should command nothing while unhealthy, not a stale value";

    // Fix reacquired, aircraft hasn't moved, switch was never touched (no navLoiterStart() call
    // here): nav must resume toward the original target on its own.
    stateFlags = GPS_FIX;
    updateGpsNav();
    EXPECT_EQ(healthyRoll, navAngle[AI_ROLL]);
}

TEST_F(GpsNavHealthTest, EngagedDuringADropoutStartsOnceTheFixReturns)
{
    // The switch goes on while there is no fix. This used to leave nav inactive until the pilot
    // cycled the switch, even after the fix came back.
    stateFlags = 0;
    navLoiterStart();
    EXPECT_FALSE(navCanLoiter());
    updateGpsNav();
    EXPECT_EQ(0, navAngle[AI_ROLL]);

    // Fix back: the loiter point is captured where the aircraft is now, and it gets a correction
    // (flying east, the wrong way for where a clockwise orbit starting here needs it to go).
    stateFlags = GPS_FIX;
    placeAircraftForNonzeroRoll();
    updateGpsNav();
    EXPECT_NE(0, navAngle[AI_ROLL]);
}

TEST_F(GpsNavHealthTest, RthWithoutAHomeNeverNavigates)
{
    // No recorded home: RTH must not fly toward GPS_home = {0,0}.
    GPS_home[GPS_LATITUDE] = 0;
    GPS_home[GPS_LONGITUDE] = 0;
    placeAircraftForNonzeroRoll();
    navRthStart();
    updateGpsNav();
    EXPECT_FALSE(navCanRTH());
    EXPECT_EQ(0, navAngle[AI_ROLL]);
    EXPECT_EQ(0, navAngle[AI_PITCH]);
}

// Dead reckoning through short GPS dropouts. The clock advances 100 ms per millis() call, so
// every navCanLoiter()/updateGpsNav()/navGetEstimatedPosition() moves time on by 100 ms.
class GpsNavDeadReckoningTest : public GpsNavHealthTest {
  protected:
    void SetUp() override
    {
        GpsNavHealthTest::SetUp();
        stubMillisStep = 100;
        gpsSol.groundSpeed = 1500; // 15 m/s
        gpsSol.groundCourse = EAST;
        attitude.values.yaw = EAST;
        updateGpsNav(); // good sample at the origin
    }

    // Advance the clock by about `ms` through GPS task ticks with no fix.
    void dropFixFor(timeMs_t ms)
    {
        stateFlags = 0;
        for (timeMs_t t = 0; t < ms; t += stubMillisStep) {
            updateGpsNav();
        }
    }
};

TEST_F(GpsNavDeadReckoningTest, ShortDropoutKeepsNavigating)
{
    navLoiterStart();
    placeAircraftForNonzeroRoll();
    updateGpsNav();
    ASSERT_NE(0, navAngle[AI_ROLL]);

    dropFixFor(1000);
    EXPECT_TRUE(navCanLoiter());
    EXPECT_NE(0, navAngle[AI_ROLL]) << "a 1 s dropout must not level the wings";
}

TEST_F(GpsNavDeadReckoningTest, LongDropoutLevelsTheWings)
{
    navLoiterStart();
    placeAircraftForNonzeroRoll();
    updateGpsNav();

    dropFixFor(8000); // past the 5 s window, and long enough for the bank to slew back to 0
    EXPECT_FALSE(navCanLoiter());
    EXPECT_EQ(0, navAngle[AI_ROLL]);
}

TEST_F(GpsNavDeadReckoningTest, StraightFlightCarriesPositionForward)
{
    dropFixFor(2000);
    int32_t lat, lon;
    ASSERT_TRUE(navGetEstimatedPosition(&lat, &lon));
    // About 2 s at 15 m/s due east: 30 m.
    EXPECT_NEAR(0, lat, 2 * UNITS_PER_METER);
    EXPECT_NEAR(30 * UNITS_PER_METER, lon, 3 * UNITS_PER_METER);
}

TEST_F(GpsNavDeadReckoningTest, TurningFlightFollowsTheImuHeading)
{
    // Heading east when the fix was lost, south by now: a 90 degree right turn. The chord of that
    // turn runs south-east, so the estimate must be south as well as east of the last fix --
    // plain extrapolation along the last course would have it due east.
    stateFlags = 0;
    attitude.values.yaw = SOUTH;
    dropFixFor(2000);
    int32_t lat, lon;
    ASSERT_TRUE(navGetEstimatedPosition(&lat, &lon));
    EXPECT_NEAR(-21 * UNITS_PER_METER, lat, 3 * UNITS_PER_METER);
    EXPECT_NEAR(21 * UNITS_PER_METER, lon, 3 * UNITS_PER_METER);
}

TEST_F(GpsNavDeadReckoningTest, OneSatelliteUnderTheMinimumIsToleratedOnceNavigating)
{
    // minSats is 6. With a fresh estimate, 5 satellites still count as a good sample, so the
    // position keeps tracking the GPS well past the dead-reckoning window. Each tick is a new
    // fix 1.5 m further east (15 m/s): an unchanged position is not a new sample.
    gpsSol.numSat = 5;
    for (int i = 0; i < 80; i++) { // 8 s
        gpsSol.llh.lon += 135;
        updateGpsNav();
    }
    EXPECT_TRUE(navCanLoiter());

    // Two under is not enough.
    gpsSol.numSat = 4;
    for (int i = 0; i < 80; i++) {
        gpsSol.llh.lon += 135;
        updateGpsNav();
    }
    EXPECT_FALSE(navCanLoiter());

    // And from cold (no fresh estimate), the full minimum is needed again.
    gpsSol.numSat = 5;
    EXPECT_FALSE(navCanLoiter());
    gpsSol.numSat = 6;
    EXPECT_TRUE(navCanLoiter());
}

TEST_F(GpsNavDeadReckoningTest, UnchangedFixIsDeadReckonedNotRestamped)
{
    // A serial gap: GPS_FIX and the last solution stay set, but nothing new arrives. The
    // position must still move forward at the last ground speed, not freeze on the last fix.
    for (int i = 0; i < 20; i++) { // 2 s, fix still flagged
        updateGpsNav();
    }
    int32_t lat, lon;
    ASSERT_TRUE(navGetEstimatedPosition(&lat, &lon));
    EXPECT_NEAR(0, lat, 2 * UNITS_PER_METER);
    EXPECT_NEAR(30 * UNITS_PER_METER, lon, 3 * UNITS_PER_METER);
}

} // namespace

TEST_F(GpsNavHealthTest, NonUbloxProviderNeverNavigates)
{
    // NMEA, FBUS or CRSF with a good fix and plenty of satellites.
    stubNavProvider = false;
    EXPECT_FALSE(navCanLoiter());
    stateFlags = GPS_FIX | GPS_FIX_HOME;
    EXPECT_FALSE(navCanRTH());

    navLoiterStart();
    placeAircraftForNonzeroRoll();
    updateGpsNav();
    EXPECT_EQ(0, navAngle[AI_ROLL]);

    stubNavProvider = true;
    EXPECT_TRUE(navCanLoiter());
}
