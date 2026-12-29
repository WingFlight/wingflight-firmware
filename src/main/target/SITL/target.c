/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#include <errno.h>
#include <sched.h>
#include <time.h>
#if defined(_WIN32) || defined(__MINGW32__)
#include <pthread_time.h>
#endif

#include "common/maths.h"
#include "common/time.h"

#include "drivers/io.h"
#include "drivers/dma.h"
#include "drivers/motor.h"
#include "drivers/serial.h"
#include "drivers/serial_tcp.h"
#include "drivers/system.h"
#include "drivers/pwm_output.h"
#include "drivers/light_led.h"
#include "drivers/adc.h"

#include "drivers/timer.h"
#include "drivers/timer_def.h"

// Synthetic timer table so motorConfig()/servoConfig()'s default ioTags (built by
// timerioTagGetByUsage(), see pg/motor.c and pg/servos.c) and timerAllocate()
// resolve to non-zero channels on SITL, which has no real timer hardware.
//
// The TIM_USE_MOTOR entries matter as much as the servo ones: motorInit() sizes
// motorCount by counting non-zero motorConfig()->dev.ioTags, and a motorCount of
// 0 means motorDevInit() never wires up the motor device - so
// pwmCompleteMotorUpdate() below, the *only* place a servo_packet is ever sent to
// the simulator, is never called and the JSBSim bridge receives nothing at all.
// Four motor channels match servo_packet.motor_speed[4]; a fixed-wing mixer only
// drives M1. motorPwmDevInit() rejects anything above four.
//
// Eight servo channels match servo_packet.servo[8] and MAX_SUPPORTED_PWM_SERVOS.
// This table is what sizes servoCount (servoInit() counts the non-zero
// servoConfig()->ioTags it can allocate a timer for), and refreshPwmPacket()
// below sends 0 for every slot at or above servoCount. With only four entries
// the mixer would compute S5-S8 perfectly and then drop them on the floor, so
// any airframe needing more than aileron/elevator/rudder - a thrust-vectoring
// nozzle on S5/S6, flaps, a second aileron pair - silently did nothing.
#define SITL_TIMER_MOTOR_COUNT 4
#define SITL_TIMER_SERVO_COUNT 8
const timerHardware_t timerHardware[SITL_TIMER_MOTOR_COUNT + SITL_TIMER_SERVO_COUNT] = {
    { .tag = 0x01, .usageFlags = TIM_USE_MOTOR },
    { .tag = 0x02, .usageFlags = TIM_USE_MOTOR },
    { .tag = 0x03, .usageFlags = TIM_USE_MOTOR },
    { .tag = 0x04, .usageFlags = TIM_USE_MOTOR },
    { .tag = 0x11, .usageFlags = TIM_USE_SERVO },
    { .tag = 0x12, .usageFlags = TIM_USE_SERVO },
    { .tag = 0x13, .usageFlags = TIM_USE_SERVO },
    { .tag = 0x14, .usageFlags = TIM_USE_SERVO },
    { .tag = 0x15, .usageFlags = TIM_USE_SERVO },
    { .tag = 0x16, .usageFlags = TIM_USE_SERVO },
    { .tag = 0x17, .usageFlags = TIM_USE_SERVO },
    { .tag = 0x18, .usageFlags = TIM_USE_SERVO },
};

#include "drivers/accgyro/accgyro_fake.h"
#include "drivers/barometer/barometer_fake.h"
#include "flight/imu.h"
#include "flight/servos.h"

#include "config/feature.h"
#include "config/config.h"
#include "scheduler/scheduler.h"

#include "pg/rx.h"
#include "pg/motor.h"
#include "pg/reverse_flight.h"

#include "rx/rx.h"

#include "target/SITL/udplink.h"

uint32_t SystemCoreClock;

static fdm_packet fdmPkt;
static int fdmPktSize;          // bytes of fdmPkt the last datagram carried
static servo_packet pwmPkt;

// Anything the simulator sends to the state port lands here and is dispatched
// on its length (see baro_packet in target.h).
static union {
    fdm_packet fdm;
    baro_packet baro;
} statePkt;

STATIC_ASSERT(sizeof(fdm_packet) == FDM_PACKET_SIZE_PACK, SITL_fdm_packet_layout);
STATIC_ASSERT(sizeof(baro_packet) < FDM_PACKET_SIZE_BASE, SITL_state_packets_must_differ_in_size);

static bool isFdmPacketSize(int n)
{
    return n == FDM_PACKET_SIZE_BASE || n == FDM_PACKET_SIZE_ERPM || n == FDM_PACKET_SIZE_BARO ||
           n == FDM_PACKET_SIZE_MCU || n == FDM_PACKET_SIZE_RAILS || n == FDM_PACKET_SIZE_PACK;
}

// The two halves of the servo path have to agree, and nothing else checks them.
//
// servoInit() sizes servoCount from the TIM_USE_SERVO entries in
// timerHardware[] above, while refreshPwmPacket() can only forward what fits in
// servo_packet - and sends 0 for every slot at or above servoCount. Declare
// fewer channels than the packet holds and the mixer computes those outputs
// correctly and then drops them, with no error anywhere: that is exactly how
// S5-S8 came to be dead.
STATIC_ASSERT(SITL_TIMER_SERVO_COUNT == ARRAYLEN(pwmPkt.servo),
              SITL_servo_channels_must_match_servo_packet);

// timerHardware[] is sized by the SITL_TIMER_*_COUNTs, but every consumer
// iterates USABLE_TIMER_CHANNEL_COUNT (target.h). Too small hides channels;
// too large reads past the end of the table.
STATIC_ASSERT(USABLE_TIMER_CHANNEL_COUNT == ARRAYLEN(timerHardware),
              SITL_usable_timer_channel_count_must_match_table);

static struct timespec start_time;
static double simRate = 1.0;
static pthread_t udpWorker;
// Cleared by systemResetHard() on the main thread, polled by the UDP thread.
// Without volatile, LTO may keep it in a register in that loop: the thread never
// sees the reset, the join hangs, and a save never ends the process.
static volatile bool workerRunning = true;
static udpLink_t stateLink, pwmLink;
static pthread_mutex_t updateLock;
static pthread_mutex_t mainLoopLock;

// SITL has no real timers/registers, but flight/servos.c (compiled for every
// target) unconditionally calls this to arm each configured servo channel.
// drivers/pwm_output.c (the normal home of pwmOutConfig()) is excluded from
// the SITL build (see make/mcu/SITL.mk), so provide a no-op stand-in here:
// leave ccr NULL so servos.c's "if (servoChannel[index].ccr)" guards skip the
// (nonexistent) register write; the actual servo positions are read back via
// getServoOutput() in pwmCompleteMotorUpdate() below instead.
void pwmOutConfig(timerChannel_t *channel, const timerHardware_t *timerHardware, uint32_t hz, uint16_t period, uint16_t value, uint8_t inversion)
{
    UNUSED(timerHardware);
    UNUSED(hz);
    UNUSED(period);
    UNUSED(value);
    UNUSED(inversion);

    channel->ccr = NULL;
    channel->tim = NULL;
}

// SITL has no real timer/clock registers, but flight/servos.c's servoInit()
// unconditionally calls this (drivers/timer_stm32*.c, the normal home of
// timerClock(), is excluded from the SITL build - see make/mcu/SITL.mk) to
// size the update-rate timebase it passes to pwmOutConfig() above. Since
// pwmOutConfig() is a no-op here (leaves ccr NULL), the exact value doesn't
// matter functionally - just return a plausible fixed timer clock so the
// arithmetic in servoInit() stays well-defined.
uint32_t timerClock(TIM_TypeDef *tim)
{
    UNUSED(tim);
    return 240000000;
}

int timeval_sub(struct timespec *result, struct timespec *x, struct timespec *y);

int lockMainPID(void) {
    return pthread_mutex_trylock(&mainLoopLock);
}

#define RAD2DEG (180.0 / M_PI)
#define ACC_SCALE (256 / 9.80665)
#define GYRO_SCALE (16.4)
void sendMotorUpdate(void) {
    udpSend(&pwmLink, &pwmPkt, sizeof(servo_packet));
}

// Refresh the outgoing servo_packet from the current mixer outputs. Defined
// alongside the motor device further down; declared here because updateState()
// (below, on the UDP thread) needs it too - see the comment at its call site.
static void refreshPwmPacket(bool motorsActive);

#if defined(USE_FAKE_BARO)
// Last time a baro_packet arrived, in real-time us (0 = never). While the
// simulator is sending its own barometer, the position-derived fallback below
// stays out of the way; if it stops for BARO_PACKET_TIMEOUT_US, the fallback
// takes over again so the reading never freezes.
static uint64_t lastBaroPacketUs = 0;
#define BARO_PACKET_TIMEOUT_US 500000

// A simulator's own barometer: absolute pressure at the aircraft's true MSL
// altitude, with whatever noise, drift and static-port error it chose to
// model (wingflight-sitl-hitl sitl/jsbsim_bridge.py's Barometer class).
static void updateFakeBaroFromPacket(const baro_packet *pkt)
{
    if (!isfinite(pkt->pressure_pa) || !isfinite(pkt->temperature_c) || pkt->pressure_pa <= 0) {
        return;
    }
    lastBaroPacketUs = micros64_real();
    fakeBaroSet((int32_t)lrint(pkt->pressure_pa), (int32_t)lrint(pkt->temperature_c * 100.0));
}

// Fallback for a simulator that sends no baro_packet. The fake baro driver
// keeps whatever fakeBaroDetect() seeded (101325 Pa, i.e. a constant 0 m MSL)
// until something calls fakeBaroSet(), so derive a pressure from the FDM's
// altitude via the ISA troposphere model, so baro-derived altitude at least
// tracks the simulator.
//
// Note the altitude is *relative to the simulator's initial condition*:
// fdm_packet.position_xyz is NED metres from the sim's origin, so the firmware
// sees the IC altitude as 0 m MSL, and the reading is noise-free.
static void updateFakeBaroFromFdm(const fdm_packet *pkt)
{
    const double altitudeMeters = -pkt->position_xyz[2];

    // The FDM tail's pressure (Rotorflight's layout) is a simulator barometer too.
    if (fdmPktSize >= FDM_PACKET_SIZE_BARO && isfinite(pkt->pressure) && pkt->pressure > 0) {
        lastBaroPacketUs = micros64_real();
        fakeBaroSet((int32_t)lrint(pkt->pressure),
                    (int32_t)lrint((15.0 - 0.0065 * altitudeMeters) * 100.0));
        return;
    }

    if (lastBaroPacketUs && micros64_real() - lastBaroPacketUs < BARO_PACKET_TIMEOUT_US) {
        return;
    }


    // ISA: p = p0 * (1 - 2.25577e-5 * h)^5.25588, valid to ~11 km.
    double factor = 1.0 - 2.25577e-5 * altitudeMeters;
    if (factor < 0.1) {   // guard the pow() against absurd/negative altitudes
        factor = 0.1;
    }
    const double pressurePa = 101325.0 * pow(factor, 5.25588);

    // ISA temperature lapse: 15 degC at 0 m, -6.5 degC/km, in 0.01 degC units.
    const double temperatureCentiC = (15.0 - 0.0065 * altitudeMeters) * 100.0;

    fakeBaroSet((int32_t)lrint(pressurePa), (int32_t)lrint(temperatureCentiC));
}
#endif

void updateState(const fdm_packet* pkt) {
    static double last_timestamp = 0; // in seconds
    static uint64_t last_realtime = 0; // in uS
    static struct timespec last_ts; // last packet

    struct timespec now_ts;
    clock_gettime(CLOCK_MONOTONIC, &now_ts);

    const uint64_t realtime_now = micros64_real();
    if (realtime_now > last_realtime + 500*1e3) { // 500ms timeout
        last_timestamp = pkt->timestamp;
        last_realtime = realtime_now;
        sendMotorUpdate();
        return;
    }

    const double deltaSim = pkt->timestamp - last_timestamp;  // in seconds
    if (deltaSim < 0) { // don't use old packet
        return;
    }

    // The UDP thread starts before the sensors are initialised: a simulator
    // that is already sending (a bridge left running while SITL restarts after
    // a save) would write through a NULL device and crash the process. Drop
    // sensor data until both fake devices exist. Ported from Rotorflight's SITL
    // (rotorflight-firmware#596).
    if (!fakeAccDev || !fakeGyroDev) {
        return;
    }

    int16_t x,y,z;
    x = constrain(-pkt->imu_linear_acceleration_xyz[0] * ACC_SCALE, -32767, 32767);
    y = constrain(-pkt->imu_linear_acceleration_xyz[1] * ACC_SCALE, -32767, 32767);
    z = constrain(-pkt->imu_linear_acceleration_xyz[2] * ACC_SCALE, -32767, 32767);
    fakeAccSet(fakeAccDev, x, y, z);
//    printf("[acc]%lf,%lf,%lf\n", pkt->imu_linear_acceleration_xyz[0], pkt->imu_linear_acceleration_xyz[1], pkt->imu_linear_acceleration_xyz[2]);

    x = constrain(pkt->imu_angular_velocity_rpy[0] * GYRO_SCALE * RAD2DEG, -32767, 32767);
    y = constrain(-pkt->imu_angular_velocity_rpy[1] * GYRO_SCALE * RAD2DEG, -32767, 32767);
    z = constrain(-pkt->imu_angular_velocity_rpy[2] * GYRO_SCALE * RAD2DEG, -32767, 32767);
    fakeGyroSet(fakeGyroDev, x, y, z);
//    printf("[gyr]%lf,%lf,%lf\n", pkt->imu_angular_velocity_rpy[0], pkt->imu_angular_velocity_rpy[1], pkt->imu_angular_velocity_rpy[2]);

#if defined(USE_FAKE_BARO)
    updateFakeBaroFromFdm(pkt);
#endif
// The fake compass is deliberately left at its static "pointing north" detect
// default: SITL undefines USE_IMU_CALC, so attitude (heading included) is taken
// straight from the simulator's orientation quaternion below and the mag is
// never consulted for it. Feed it here if USE_IMU_CALC is ever enabled to test
// the AHRS itself against the simulator.

#if !defined(USE_IMU_CALC)
#if defined(SET_IMU_FROM_EULER)
    // set from Euler
    double qw = pkt->imu_orientation_quat[0];
    double qx = pkt->imu_orientation_quat[1];
    double qy = pkt->imu_orientation_quat[2];
    double qz = pkt->imu_orientation_quat[3];
    double ysqr = qy * qy;
    double xf, yf, zf;

    // roll (x-axis rotation)
    double t0 = +2.0 * (qw * qx + qy * qz);
    double t1 = +1.0 - 2.0 * (qx * qx + ysqr);
    xf = atan2(t0, t1) * RAD2DEG;

    // pitch (y-axis rotation)
    double t2 = +2.0 * (qw * qy - qz * qx);
    t2 = t2 > 1.0 ? 1.0 : t2;
    t2 = t2 < -1.0 ? -1.0 : t2;
    yf = asin(t2) * RAD2DEG; // from wiki

    // yaw (z-axis rotation)
    double t3 = +2.0 * (qw * qz + qx * qy);
    double t4 = +1.0 - 2.0 * (ysqr + qz * qz);
    zf = atan2(t3, t4) * RAD2DEG;
    imuSetAttitudeRPY(xf, -yf, zf); // yes! pitch was inverted!!
#else
    imuSetAttitudeQuat(pkt->imu_orientation_quat[0], pkt->imu_orientation_quat[1], pkt->imu_orientation_quat[2], pkt->imu_orientation_quat[3]);
#endif
#endif

#if defined(SIMULATOR_IMU_SYNC)
    imuSetHasNewData(deltaSim*1e6);
    imuUpdateAttitude(micros());
#endif


    // The firmware clock runs at simRate = simulated time / real time. Taken
    // per packet, two packets that arrive bunched (a sender or host that stalls
    // and catches up) give a few ms of sim time over a few us of real time, and
    // the clock races hundreds of times too fast until the next packet - every
    // firmware timer with it. Measure over a window of at least 50 ms of real
    // time instead (time-weighted, so bunching averages out), and clamp.
    if (deltaSim < 0.02 && deltaSim > 0) { // simulator should run faster than 50Hz
        static double windowSim, windowReal;
        struct timespec out_ts;
        timeval_sub(&out_ts, &now_ts, &last_ts);
        windowSim += deltaSim;
        windowReal += out_ts.tv_sec + 1e-9*out_ts.tv_nsec;
        if (windowReal >= 0.05) {
            simRate = constrainf(windowSim / windowReal, 0.05f, 20.0f);
            windowSim = 0;
            windowReal = 0;
        }
    }
//    printf("simRate = %lf, millis64 = %lu, millis64_real = %lu, deltaSim = %lf\n", simRate, millis64(), millis64_real(), deltaSim*1e6);

    // While disarmed, drivers/motor.c's motorWriteAll() short-circuits on
    // motorDevice->enabled, so pwmCompleteMotorUpdate() - the only other place
    // a servo_packet is sent - never runs. The control surfaces still move
    // while disarmed (bench/passthrough testing, which every
    // wingflight-sitl-hitl tests/sitl-rc-check.ps1 mode relies on), so keep the simulator link
    // alive from here instead; otherwise the FDM receives nothing at all until
    // the aircraft is armed.
    if (!motorIsEnabled()) {
        refreshPwmPacket(false);
        sendMotorUpdate();
    }


    last_timestamp = pkt->timestamp;
    last_realtime = micros64_real();

    last_ts.tv_sec = now_ts.tv_sec;
    last_ts.tv_nsec = now_ts.tv_nsec;

    pthread_mutex_unlock(&updateLock); // can send PWM output now

#if defined(SIMULATOR_GYROPID_SYNC)
    pthread_mutex_unlock(&mainLoopLock); // can run main loop
#endif
}

static void* udpThread(void* data) {
    UNUSED(data);
    int n = 0;

    while (workerRunning) {
        n = udpRecv(&stateLink, &statePkt, sizeof(statePkt), 100);
        if (isFdmPacketSize(n)) {
            // fields beyond what this datagram carries read as 0
            memset((uint8_t *)&statePkt.fdm + n, 0, sizeof(fdm_packet) - n);
            fdmPkt = statePkt.fdm;
            fdmPktSize = n;
            updateState(&fdmPkt);
        }
#if defined(USE_FAKE_BARO)
        else if (n == sizeof(baro_packet)) {
            updateFakeBaroFromPacket(&statePkt.baro);
        }
#endif
    }

    printf("udpThread end!!\n");
    return NULL;
}

// system
// The main loop's pause between scheduler passes. 50 us where a short sleep
// takes about that long; where it overshoots (0.7 ms on WSL1, ~107 us on some CI
// runners, a timer tick on Windows) only yield, or the gyro boundary is missed
// and the gyro/PID loop starves. SITL_LOOP_SLEEP_US overrides.
#define SIM_LOOP_SLEEP_DEFAULT_US   50
static uint32_t simLoopSleepUs = SIM_LOOP_SLEEP_DEFAULT_US;

static void simChooseLoopIdle(void)
{
    const char *loopSleep = getenv("SITL_LOOP_SLEEP_US");
    if (loopSleep && *loopSleep) {
        simLoopSleepUs = (uint32_t)strtoul(loopSleep, NULL, 10);
        printf("[system]main loop idle: %u us (SITL_LOOP_SLEEP_US)\n", (unsigned)simLoopSleepUs);
        return;
    }
#if defined(_WIN32) || defined(__MINGW32__)
    simLoopSleepUs = 0;
    printf("[system]main loop idle: 0 us (Windows)\n");
#else
    // How long does a short sleep really take here? Median of 9.
    uint64_t took[9];
    for (unsigned i = 0; i < ARRAYLEN(took); i++) {
        const uint64_t t0 = nanos64_real();
        const struct timespec ts = { 0, SIM_LOOP_SLEEP_DEFAULT_US * 1000 };
        nanosleep(&ts, NULL);
        took[i] = nanos64_real() - t0;
    }
    for (unsigned i = 1; i < ARRAYLEN(took); i++) {     // insertion sort
        for (unsigned j = i; j > 0 && took[j - 1] > took[j]; j--) {
            const uint64_t t = took[j]; took[j] = took[j - 1]; took[j - 1] = t;
        }
    }
    const unsigned medianUs = (unsigned)(took[ARRAYLEN(took) / 2] / 1000);
    simLoopSleepUs = (medianUs * 2 <= 3 * SIM_LOOP_SLEEP_DEFAULT_US) ? SIM_LOOP_SLEEP_DEFAULT_US : 0;
    printf("[system]main loop idle: %u us (a %u us sleep takes %u us here)\n",
           (unsigned)simLoopSleepUs, SIM_LOOP_SLEEP_DEFAULT_US, medianUs);
#endif
}

void simLoopIdle(void)
{
    if (simLoopSleepUs) {
        delayMicroseconds_real(simLoopSleepUs);
    } else {
        sched_yield();
    }
}

void systemInit(void) {
    int ret;

    // A log redirected to a file should be complete up to the moment the
    // process is killed. The Windows CRT takes _IOLBF as full buffering (a
    // 4 KiB block), so unbuffered there. Ported from Rotorflight's SITL.
#if defined(_WIN32) || defined(__MINGW32__)
    setvbuf(stdout, NULL, _IONBF, 0);
#else
    setvbuf(stdout, NULL, _IOLBF, 0);
#endif

    clock_gettime(CLOCK_MONOTONIC, &start_time);
    printf("[system]Init...\n");

    SystemCoreClock = 500 * 1e6; // fake 500MHz
    simChooseLoopIdle();

    if (pthread_mutex_init(&updateLock, NULL) != 0) {
        printf("Create updateLock error!\n");
        exit(1);
    }

    if (pthread_mutex_init(&mainLoopLock, NULL) != 0) {
        printf("Create mainLoopLock error!\n");
        exit(1);
    }

    ret = udpInit(&pwmLink, "127.0.0.1", 9002, false);
    printf("init PwmOut UDP link...%d\n", ret);

    ret = udpInit(&stateLink, NULL, 9003, true);
    printf("start UDP server...%d\n", ret);

    ret = pthread_create(&udpWorker, NULL, udpThread, NULL);
    if (ret != 0) {
        printf("Create udpWorker error!\n");
        exit(1);
    }

#ifdef USE_RTC_TIME
    // No RTC chip, but the host has a clock. A real FC waits for GPS or the
    // Configurator to set its time; without one, every blackbox log would be
    // stamped 0000-01-01 and they could not be told apart.
    struct timespec wallClock;
    clock_gettime(CLOCK_REALTIME, &wallClock);
    rtcTime_t rtcNow = rtcTimeMake(wallClock.tv_sec, wallClock.tv_nsec / 1000000);
    rtcSet(&rtcNow);
#endif

    // Note: task attributes (tasks[].attribute) aren't initialized until
    // tasksInitData() runs, which happens after systemInit() returns (see
    // fc/init.c's init()). So the "serial can't be slowed down" override for
    // TASK_SERIAL is applied later, in fc/tasks.c's tasksInit(), instead of
    // here via rescheduleTask() (which would dereference a NULL attribute
    // pointer this early).
}

void systemResetHard(void){
    printf("[system]Reset!\n");
    workerRunning = false;
    // The per-port TCP accept threads (see drivers/serial_tcp.c) block
    // indefinitely in accept()/recv() and have no way to be woken up short of
    // closing their sockets, which isn't worth doing here since exit() below
    // tears down the whole process (and all its threads) regardless.
    pthread_join(udpWorker, NULL);
    exit(0);
}

void systemReset(int reason)
{
    UNUSED(reason);
    systemResetHard();
}

// drivers/adc.c is excluded from the SITL build (no real ADC hardware),
// so provide a stub for the generic caller (blackbox.c, etc.).
bool adcIsEnabled(uint8_t channel)
{
    UNUSED(channel);
    return false;
}

void timerInit(void) {
    printf("[timer]Init...\n");
}

void timerStart(void) {
}

void failureMode(failureMode_e mode) {
    printf("[failureMode]!!! %d\n", mode);
    while (1);
}

void indicateFailure(failureMode_e mode, int repeatCount)
{
    UNUSED(repeatCount);
    printf("Failure LED flash for: [failureMode]!!! %d\n", mode);
}

// Time part
// Thanks ArduPilot
uint64_t nanos64_real(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (ts.tv_sec*1e9 + ts.tv_nsec) - (start_time.tv_sec*1e9 + start_time.tv_nsec);
}

uint64_t micros64_real(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e6*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

uint64_t millis64_real(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return 1.0e3*((ts.tv_sec + (ts.tv_nsec*1.0e-9)) - (start_time.tv_sec + (start_time.tv_nsec*1.0e-9)));
}

// micros64()/millis64() integrate real time at simRate into a running total,
// which makes them read-modify-write on shared state. They are called from
// more than the main loop: the TCP serial threads run serial RX callbacks (see
// tcpDataIn() in drivers/serial_tcp.c) that timestamp what they receive, as
// the FBUS master does for every sensor reply. Unguarded, two callers could
// interleave so one saw a `last` newer than its own `now`; the unsigned
// difference then wrapped and threw the FC's clock billions of us forward,
// stalling every time-based task. Hardware never sees this, because an IRQ
// can't interleave with the code it interrupted this way.
static pthread_mutex_t clockLock = PTHREAD_MUTEX_INITIALIZER;

static uint64_t simNanos64(void)
{
    static uint64_t last = 0;
    static uint64_t out = 0;

    pthread_mutex_lock(&clockLock);
    const uint64_t now = nanos64_real();
    // A host clock read on another core can be a few ns behind the last one;
    // the unsigned difference would wrap and throw the clock far ahead.
    // Never step back.
    if (now > last) {
        out += (now - last) * simRate;
        last = now;
    }
    const uint64_t result = out;
    pthread_mutex_unlock(&clockLock);

    return result;
}

uint64_t micros64(void) {
    return simNanos64()*1e-3;
//    return micros64_real();
}

uint64_t millis64(void) {
    return simNanos64()*1e-6;
//    return millis64_real();
}

uint32_t micros(void) {
    return micros64() & 0xFFFFFFFF;
}

// Serial RX timestamps its bytes with microsISR() (rx/crsf.c); SITL's clock is safe to
// read from the TCP threads that deliver them (see the locking in micros64()).
timeUs_t microsISR(void) {
    return micros();
}

uint32_t millis(void) {
    return millis64() & 0xFFFFFFFF;
}

int32_t clockCyclesToMicros(int32_t clockCycles)
{
    return clockCycles;
}

int32_t clockCyclesTo10thMicros(int32_t clockCycles)
{
    return clockCycles;
}

uint32_t clockMicrosToCycles(uint32_t micros)
{
    return micros;
}
uint32_t getCycleCounter(void)
{
    return (uint32_t) (micros64() & 0xFFFFFFFF);
}

void microsleep(uint32_t usec) {
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = usec*1000UL;
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) ;
}

void delayMicroseconds(uint32_t us) {
    microsleep(us / simRate);
}

void delayMicroseconds_real(uint32_t us) {
    microsleep(us);
}

void delay(uint32_t ms) {
    uint64_t start = millis64();

    while ((millis64() - start) < ms) {
        microsleep(1000);
    }
}

// Subtract the ‘struct timespec’ values X and Y,  storing the result in RESULT.
// Return 1 if the difference is negative, otherwise 0.
// result = x - y
// from: http://www.gnu.org/software/libc/manual/html_node/Elapsed-Time.html
int timeval_sub(struct timespec *result, struct timespec *x, struct timespec *y) {
    unsigned int s_carry = 0;
    unsigned int ns_carry = 0;
    // Perform the carry for the later subtraction by updating y.
    if (x->tv_nsec < y->tv_nsec) {
        int nsec = (y->tv_nsec - x->tv_nsec) / 1000000000 + 1;
        ns_carry += 1000000000 * nsec;
        s_carry += nsec;
    }

    // Compute the time remaining to wait. tv_usec is certainly positive.
    result->tv_sec = x->tv_sec - y->tv_sec - s_carry;
    result->tv_nsec = x->tv_nsec - y->tv_nsec + ns_carry;

    // Return 1 if result is negative.
    return x->tv_sec < y->tv_sec;
}


// PWM part
pwmOutputPort_t motors[MAX_SUPPORTED_MOTORS];

// real value to send
static int16_t motorsPwm[MAX_SUPPORTED_MOTORS];

static motorDevice_t motorPwmDevice; // Forward

pwmOutputPort_t *pwmGetMotors(void) {
    return motors;
}

static float pwmConvertToInternal(uint8_t mode, float throttle)
{
    float value = motorConfig()->mincommand;

    if (mode == MOTOR_CONTROL_BIDIR) {
        // Zero is esc_neutral or the middle of the range, as in drivers/pwm_output.c
        value = reverseFlightBidirPulse(reverseFlightConfig()->esc_neutral, throttle,
                                        motorConfig()->minthrottle, motorConfig()->maxthrottle);
    } else {
        if (throttle > 0)
            value = scaleRangef(throttle, 0, 1, motorConfig()->minthrottle, motorConfig()->maxthrottle);
    }

    return value;
}

static void pwmDisableMotors(void)
{
    motorPwmDevice.enabled = false;
}

static bool pwmEnableMotors(void)
{
    motorPwmDevice.enabled = true;

    return true;
}

static void pwmWriteMotor(uint8_t index, uint8_t mode, float value)
{
    // The simulator gets 0..1, or -1..1 for a bidirectional (3D) motor (see
    // refreshPwmPacket()). A bidirectional motor's pulse width would put zero
    // thrust at the middle of the range, so send the command itself.
    if (mode == MOTOR_CONTROL_BIDIR) {
        motorsPwm[index] = lrintf(constrainf(value, -1, 1) * 1000);
        return;
    }
    motorsPwm[index] = pwmConvertToInternal(mode, value) - motorConfig()->mincommand;
}

static void pwmShutdownPulsesForAllMotors(void)
{
    motorPwmDevice.enabled = false;
}

bool pwmIsMotorEnabled(uint8_t index) {
    return motors[index].enabled;
}

static void refreshPwmPacket(bool motorsActive)
{
    // Normal range = [0.0, 1.0], 3D range = [-1.0, 1.0]. motor_speed[i] carries
    // M(i+1), so M1 (the fixed-wing throttle) is motor_speed[0];
    // wingflight-sitl-hitl sitl/jsbsim_bridge.py reads it from there.
    const double outScale = 1000.0;

    if (motorsActive) {
        for (uint8_t i = 0; i < ARRAYLEN(pwmPkt.motor_speed); i++) {
            pwmPkt.motor_speed[i] = motorsPwm[i] / outScale;
        }
    } else {
        // Motor device disabled (disarmed): motorsPwm[] is stale, and the real
        // output is motor-stop regardless of RC.
        for (uint8_t i = 0; i < ARRAYLEN(pwmPkt.motor_speed); i++) {
            pwmPkt.motor_speed[i] = 0;
        }
    }

    // wing control-surface outputs (S1-Sn), in microseconds, for fixed-wing FDMs
    const uint8_t servoCount = MIN(getPwmServoCount(), (uint8_t)ARRAYLEN(pwmPkt.servo));
    for (uint8_t i = 0; i < ARRAYLEN(pwmPkt.servo); i++) {
        pwmPkt.servo[i] = (i < servoCount) ? getServoOutput(i) : 0;
    }
}

static void pwmCompleteMotorUpdate(void)
{
    // send to simulator
    refreshPwmPacket(true);

    // get one "fdm_packet" can only send one "servo_packet"!!
    if (pthread_mutex_trylock(&updateLock) != 0) return;
    udpSend(&pwmLink, &pwmPkt, sizeof(servo_packet));
}

static motorDevice_t motorPwmDevice = {
    .vTable = {
        .postInit = motorPostInitNull,
        .enable = pwmEnableMotors,
        .disable = pwmDisableMotors,
        .isMotorEnabled = pwmIsMotorEnabled,
        .updateStart = motorUpdateStartNull,
        .write = pwmWriteMotor,
        .updateComplete = pwmCompleteMotorUpdate,
        .shutdown = pwmShutdownPulsesForAllMotors,
    }
};

motorDevice_t *motorPwmDevInit(const motorDevConfig_t *motorConfig, uint8_t motorCount)
{
    UNUSED(motorConfig);

    if (motorCount > 4) {
        return NULL;
    }

    for (int motorIndex = 0; motorIndex < MAX_SUPPORTED_MOTORS && motorIndex < motorCount; motorIndex++) {
        motors[motorIndex].enabled = true;
    }
    motorPwmDevice.count = motorCount; // Never used, but seemingly a right thing to set it anyways.
    motorPwmDevice.initialized = true;
    motorPwmDevice.enabled = false;

    return &motorPwmDevice;
}

// ADC part
uint16_t adcGetChannel(uint8_t channel) {
    UNUSED(channel);
    return 0;
}

// stack part
char _estack;
char _Min_Stack_Size;

// fake EEPROM
static FILE *eepromFd = NULL;

#if defined(_WIN32) || defined(__MINGW32__)
// From <windows.h>, which this file does not include (its macros collide with
// the firmware's).
__declspec(dllimport) int __stdcall MoveFileExA(const char *existing, const char *replacement, unsigned long flags);
#define SIM_MOVEFILE_REPLACE_EXISTING 0x1
#endif

// Writes the whole store through a temporary file renamed over eeprom.bin, so a
// process killed in the middle of a save leaves the previous store intact
// instead of a torn one, which the next start would reject and replace with
// defaults. Ported from Rotorflight's SITL (rotorflight-firmware#596).
static bool eepromWriteFile(void)
{
    static const char tmpName[] = EEPROM_FILENAME ".tmp";
    FILE *f = fopen(tmpName, "wb");
    if (f == NULL) {
        fprintf(stderr, "[FLASH] cannot create '%s': %s\n", tmpName, strerror(errno));
        return false;
    }
    const bool written = fwrite(eepromData, sizeof(eepromData), 1, f) == 1 && fflush(f) == 0;
    fclose(f);
    if (!written) {
        fprintf(stderr, "[FLASH] write to '%s' failed: %s\n", tmpName, strerror(errno));
        remove(tmpName);
        return false;
    }
#if defined(_WIN32) || defined(__MINGW32__)
    if (!MoveFileExA(tmpName, EEPROM_FILENAME, SIM_MOVEFILE_REPLACE_EXISTING)) {
#else
    if (rename(tmpName, EEPROM_FILENAME) != 0) {
#endif
        fprintf(stderr, "[FLASH] cannot replace '%s'\n", EEPROM_FILENAME);
        return false;
    }
    return true;
}

void FLASH_Unlock(void) {
    if (eepromFd != NULL) {
        fprintf(stderr, "[FLASH_Unlock] eepromFd != NULL\n");
        return;
    }

    // open or create (binary mode - text mode on Windows corrupts binary
    // data via CRLF/EOF-byte translation)
    eepromFd = fopen(EEPROM_FILENAME,"rb+");
    if (eepromFd != NULL) {
        // obtain file size:
        fseek(eepromFd , 0 , SEEK_END);
        size_t lSize = ftell(eepromFd);
        rewind(eepromFd);

        // A file of a different size is still usable: the config is validated by
        // its header/CRC, and FLASH_Lock() rewrites it at exactly EEPROM_SIZE.
        size_t n = fread(eepromData, 1, sizeof(eepromData), eepromFd);
        if (n == sizeof(eepromData) || n == lSize) {
            printf("[FLASH_Unlock] loaded '%s', size = %zu / %zu\n", EEPROM_FILENAME, lSize, sizeof(eepromData));
            if (lSize != sizeof(eepromData)) {
                fprintf(stderr, "[FLASH_Unlock] '%s' is %zu bytes, expected %zu - it is rewritten at the expected size on the next save\n",
                    EEPROM_FILENAME, lSize, sizeof(eepromData));
            }
        } else {
            fprintf(stderr, "[FLASH_Unlock] failed to load '%s'\n", EEPROM_FILENAME);
            return;
        }
    } else {
        printf("[FLASH_Unlock] created '%s', size = %zu\n", EEPROM_FILENAME, sizeof(eepromData));
        if ((eepromFd = fopen(EEPROM_FILENAME, "wb+")) == NULL) {
            fprintf(stderr, "[FLASH_Unlock] failed to create '%s'\n", EEPROM_FILENAME);
            return;
        }
        if (fwrite(eepromData, sizeof(eepromData), 1, eepromFd) != 1) {
            fprintf(stderr, "[FLASH_Unlock] write failed: %s\n", strerror(errno));
        }
    }
}

void FLASH_Lock(void) {
    // flush & close
    if (eepromFd != NULL) {
        // Written whole at EEPROM_SIZE, so an oversized file from elsewhere shrinks.
        fclose(eepromFd);
        eepromFd = NULL;
        if (eepromWriteFile()) {
            printf("[FLASH_Lock] saved '%s'\n", EEPROM_FILENAME);
        }
    } else {
        fprintf(stderr, "[FLASH_Lock] eeprom is not unlocked\n");
    }
}

FLASH_Status FLASH_ErasePage(uintptr_t Page_Address) {
    UNUSED(Page_Address);
//    printf("[FLASH_ErasePage]%x\n", Page_Address);
    return FLASH_COMPLETE;
}

FLASH_Status FLASH_ProgramWord(uintptr_t addr, uint32_t value) {
    if ((addr >= (uintptr_t)eepromData) && (addr < (uintptr_t)ARRAYEND(eepromData))) {
        *((uint32_t*)addr) = value;
        printf("[FLASH_ProgramWord]%p = %08x\n", (void*)addr, *((uint32_t*)addr));
    } else {
            printf("[FLASH_ProgramWord]%p out of range!\n", (void*)addr);
    }
    return FLASH_COMPLETE;
}

void IOConfigGPIO(IO_t io, ioConfig_t cfg)
{
    UNUSED(io);
    UNUSED(cfg);
    printf("IOConfigGPIO\n");
}

void spektrumBind(rxConfig_t *rxConfig)
{
    UNUSED(rxConfig);
    printf("spektrumBind\n");
}

void unusedPinsInit(void)
{
    printf("unusedPinsInit\n");
}
