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

#include <cstring>
#include <vector>

extern "C" {
#include "platform.h"
#include "drivers/accgyro/accgyro_spi_bmi423.h"
#include "drivers/accgyro/gyro_sync.h"
#include "drivers/system.h"
#include "drivers/time.h"
#include "pg/accel.h"
}

#include "gtest/gtest.h"

// Existing persisted and MSP hardware IDs must not move when adding a sensor.
static_assert(GYRO_IIM42652 == 24 && GYRO_BMI423 == 25);
static_assert(ACC_IIM42652 == 25 && ACC_BMI423 == 26);

// Register addresses and values from BST-BMI423-DS002-03
enum {
    CHIP_ID = 0x00,
    ERR_REG = 0x07,
    STATUS = 0x08,
    FILTER_CONF = 0x25,
    ACC_CONF = 0x26,
    GYR_CONF = 0x27,
    IO_INT_CTRL = 0x33,
    INT_CONF = 0x34,
    INT_MAP_HW = 0x35,
    LEG_ERR_REG = 0x54,
    LEG_STATUS = 0x55,
    LEG_ACC_DATA_X = 0x56,
    LEG_GYR_DATA_X = 0x59,
    LEGACY_CONF = 0x7B,
    CMD = 0x7E,
};

static const uint16_t SOFT_RESET = 0xDEAF;
static const uint16_t DRDY_GYR = 0x0008;
static const uint16_t DRDY_ACC = 0x0010;
static const uint16_t POR_DETECTED = 0x0080;
static const uint16_t CMD_RDY = 0x0002;
static const uint8_t COMMAND_BYTE = 0xa5; // rx byte clocked in during the address phase
static const uint8_t DUMMY_BYTE = 0x5a;   // the two dummy bytes ahead of every read
static const uint8_t I2C_GARBAGE = 0xee;  // returned while the interface is not in SPI mode

// Gyro ODR after gyroSetSampleRate(): 3.2 kHz on the slower MCUs, 6.4 kHz otherwise
#if defined(STM32F4) || defined(STM32F7) || defined(STM32G4)
static const uint16_t GYR_ODR = 0x0d;
#else
static const uint16_t GYR_ODR = 0x0e;
#endif
// High performance, BW 200 Hz, 2000 dps
static const uint16_t GYR_CONF_NORMAL = 0xe240 | GYR_ODR;

struct Write {
    uint8_t reg;
    std::vector<uint16_t> words;
};

// Register level model of a BMI423 on the SPI bus
static struct {
    uint16_t regs[128];
    bool spiMode;
    uint64_t nowUs;
    uint64_t spiReadyUs;       // the interface switches to SPI 200 us after a CSB edge
    uint64_t idleUntilUs;      // 2 us idle time after a write
    uint64_t dataReadyUs;      // first sample once both sensors are enabled
    unsigned startupMs;
    unsigned softResets;
    unsigned idleViolations;
    unsigned statusReads;
    bool ignoreSoftReset;
    bool alternateDataReady;   // report the gyro and accelerometer flags on separate reads
    bool neverReady;
    uint16_t chipIdAfterReset;
    uint16_t errAfterReset;
    uint16_t errWhenRunning;
    unsigned dropWritesTo;     // drop this many writes to dropReg
    uint8_t dropReg;
    std::vector<Write> writes;
} bmi;

static void bmiPowerOnReset()
{
    memset(bmi.regs, 0, sizeof(bmi.regs));
    bmi.regs[CHIP_ID] = bmi.chipIdAfterReset;
    bmi.regs[ERR_REG] = bmi.errAfterReset;
    bmi.regs[STATUS] = POR_DETECTED | CMD_RDY;
    bmi.regs[LEG_STATUS] = POR_DETECTED | CMD_RDY;
    bmi.regs[FILTER_CONF] = 0x0202;
    bmi.regs[ACC_CONF] = 0x0028;
    bmi.regs[GYR_CONF] = 0x0058;
    for (unsigned reg = LEG_ACC_DATA_X; reg < LEG_GYR_DATA_X + 3; reg++) {
        bmi.regs[reg] = 0x8000;
    }
    bmi.spiMode = false;
    bmi.dataReadyUs = UINT64_MAX;
}

static bool sensorsEnabled()
{
    return (bmi.regs[ACC_CONF] >> 13) && (bmi.regs[GYR_CONF] >> 13);
}

// Every transaction starts with a CSB edge. Returns whether the device answers in SPI mode.
static bool bmiTransaction()
{
    if (bmi.nowUs < bmi.idleUntilUs) {
        bmi.idleViolations++;
    }
    if (!bmi.spiMode) {
        bmi.spiMode = true;
        bmi.spiReadyUs = bmi.nowUs + 200;
        return false;
    }
    return bmi.nowUs >= bmi.spiReadyUs;
}

static uint16_t bmiReadRegister(uint8_t reg)
{
    uint16_t value = bmi.regs[reg];
    switch (reg) {
    case STATUS:
        bmi.regs[STATUS] &= ~(POR_DETECTED | DRDY_GYR | DRDY_ACC);
        break;
    case LEG_STATUS:
        if (!bmi.neverReady && sensorsEnabled() && bmi.nowUs >= bmi.dataReadyUs) {
            if (bmi.alternateDataReady) {
                value |= (bmi.statusReads++ & 1) ? DRDY_ACC : DRDY_GYR;
            } else {
                value |= DRDY_GYR | DRDY_ACC;
            }
        }
        bmi.regs[LEG_STATUS] &= ~POR_DETECTED;
        break;
    case LEG_ERR_REG:
        if (sensorsEnabled()) {
            value |= bmi.errWhenRunning;
        }
        break;
    case CMD:
        value = 0;
        break;
    }
    return value;
}

// Reads len bytes from reg: two dummy bytes, then the registers LSB first
static void bmiRead(uint8_t reg, uint8_t *data, unsigned len)
{
    if (!bmiTransaction()) {
        memset(data, I2C_GARBAGE, len);
        return;
    }
    uint16_t word = 0;
    for (unsigned index = 0; index < len; index++) {
        if (index < 2) {
            data[index] = DUMMY_BYTE;
        } else if (index & 1) {
            data[index] = word >> 8;
        } else {
            // Each register is read, with its side effects, once per word
            word = bmiReadRegister(reg + (index - 2) / 2);
            data[index] = word & 0xff;
        }
    }
}

static void bmiWrite(uint8_t reg, const uint8_t *data, unsigned len)
{
    const bool spi = bmiTransaction();
    bmi.idleUntilUs = bmi.nowUs + 2;
    if (!spi) {
        return;
    }

    Write write = {reg, {}};
    // The device only takes complete words; an odd trailing byte is discarded
    for (unsigned index = 0; index + 1 < len; index += 2) {
        write.words.push_back(data[index] | (data[index + 1] << 8));
    }
    if (reg == bmi.dropReg && bmi.dropWritesTo) {
        bmi.dropWritesTo--;
        return;
    }
    bmi.writes.push_back(write);

    for (unsigned index = 0; index < write.words.size(); index++) {
        const uint8_t address = reg + index;
        const uint16_t value = write.words[index];
        if (address == CMD) {
            if (value == SOFT_RESET && !bmi.ignoreSoftReset) {
                bmi.softResets++;
                bmiPowerOnReset();
                return;
            }
            continue;
        }
        bmi.regs[address] = value;
    }

    if (sensorsEnabled() && bmi.dataReadyUs == UINT64_MAX) {
        bmi.dataReadyUs = bmi.nowUs + bmi.startupMs * 1000ULL;
    }
}

static const uint8_t *rx_buffer_end; // end of the 16 byte device receive buffer
static unsigned failure_mode_count;
static unsigned exti_init_count;
static unsigned sequence_count;
static unsigned wait_count;
static uint32_t spi_frequency;
static bool dma_available;

class Bmi423 : public ::testing::Test {
protected:
    gyroDev_t gyro = {};
    accDev_t acc = {};
    // As in gyro_init.c: the device buffers are the two halves of a 32 byte buffer
    alignas(4) uint8_t buffer[32] = {};
    uint8_t *tx_buffer = &buffer[0];
    uint8_t *rx_buffer = &buffer[16];

    void SetUp() override
    {
        memset(bmi.regs, 0, sizeof(bmi.regs));
        bmi.nowUs = 0;
        bmi.spiReadyUs = bmi.idleUntilUs = 0;
        bmi.startupMs = 53; // typical gyro start-up time, Table 6
        bmi.softResets = bmi.idleViolations = bmi.statusReads = 0;
        bmi.ignoreSoftReset = bmi.alternateDataReady = bmi.neverReady = false;
        bmi.chipIdAfterReset = BMI423_CHIP_ID_CONST;
        bmi.errAfterReset = bmi.errWhenRunning = 0;
        bmi.dropWritesTo = 0;
        bmi.dropReg = 0;
        bmi.writes.clear();
        bmiPowerOnReset();

        failure_mode_count = exti_init_count = sequence_count = wait_count = 0;
        spi_frequency = 0;
        dma_available = false;

        gyro.dev.txBuf = tx_buffer;
        gyro.dev.rxBuf = rx_buffer;
        rx_buffer_end = rx_buffer + 16;
        gyro.mpuDetectionResult.sensor = BMI_423_SPI;
        acc.mpuDetectionResult.sensor = BMI_423_SPI;
        acc.gyro = &gyro;
        ASSERT_TRUE(bmi423SpiGyroDetect(&gyro));
        ASSERT_TRUE(bmi423SpiAccDetect(&acc));
    }

    void init()
    {
        gyroSetSampleRate(&gyro);
        gyro.initFn(&gyro);
        acc.initFn(&acc);
    }

    unsigned writeCount(uint8_t reg, uint16_t value)
    {
        unsigned count = 0;
        for (const auto &write : bmi.writes) {
            count += write.reg == reg && write.words.size() == 1 && write.words[0] == value;
        }
        return count;
    }

    void setSample()
    {
        const int16_t sample[] = {2048, -2048, 32767, 0x1234, -12345, -32768};
        for (unsigned index = 0; index < 6; index++) {
            bmi.regs[LEG_ACC_DATA_X + index] = (uint16_t)sample[index];
        }
    }

    void expectSample()
    {
        EXPECT_EQ(2048, acc.ADCRaw[X]);
        EXPECT_EQ(-2048, acc.ADCRaw[Y]);
        EXPECT_EQ(32767, acc.ADCRaw[Z]);
        EXPECT_EQ(0x1234, gyro.gyroADCRaw[X]);
        EXPECT_EQ(-12345, gyro.gyroADCRaw[Y]);
        EXPECT_EQ(-32768, gyro.gyroADCRaw[Z]);
    }

    void expectNotConfigured()
    {
        EXPECT_EQ(1u, failure_mode_count);
        EXPECT_EQ(0u, exti_init_count);
    }
};

TEST_F(Bmi423, DetectsOnlyMatchingChip)
{
    for (unsigned id = 0; id <= 255; id++) {
        bmiPowerOnReset(); // the interface starts in I2C mode
        bmi.regs[CHIP_ID] = 0x5500 | id; // the upper byte is reserved
        EXPECT_EQ(id == BMI423_CHIP_ID_CONST ? BMI_423_SPI : MPU_NONE, bmi423SpiDetect(&gyro.dev));
    }
    // Detection must not disturb the other sensors probed on the same chip select
    EXPECT_TRUE(bmi.writes.empty());
    EXPECT_EQ(0u, bmi.softResets);

    gyro.mpuDetectionResult.sensor = BMI_323_SPI;
    acc.mpuDetectionResult.sensor = BMI_323_SPI;
    EXPECT_FALSE(bmi423SpiGyroDetect(&gyro));
    EXPECT_FALSE(bmi423SpiAccDetect(&acc));
}

TEST_F(Bmi423, DetectsAnInterfaceAlreadyInSpiMode)
{
    // After an MCU-only reset the IMU is still in SPI mode
    bmi.spiMode = true;
    EXPECT_EQ(BMI_423_SPI, bmi423SpiDetect(&gyro.dev));
}

TEST_F(Bmi423, InitializesSixteenBitHighPerformanceConfiguration)
{
    init();

    EXPECT_EQ(0u, failure_mode_count);
    EXPECT_EQ(1u, bmi.softResets);
    EXPECT_EQ(10000000u, spi_frequency);
    EXPECT_EQ(0u, bmi.idleViolations);

    EXPECT_EQ(0x0001, bmi.regs[LEGACY_CONF]); // 16 bit representation
    EXPECT_EQ(0x0005, bmi.regs[IO_INT_CTRL]); // INT1 output enabled, push-pull, active high
    EXPECT_EQ(0x0003, bmi.regs[INT_CONF]);    // INT1 long pulses
    EXPECT_EQ(0x0004, bmi.regs[INT_MAP_HW]);  // gyro data ready on INT1
    EXPECT_EQ(0x0202, bmi.regs[FILTER_CONF]); // 2nd order IIR filters
    EXPECT_EQ(0xe23b, bmi.regs[ACC_CONF]);    // high performance, BW 200 Hz, 16 g, 800 Hz
    EXPECT_EQ(GYR_CONF_NORMAL, bmi.regs[GYR_CONF]);

    // FILTER_CONF is written in the same burst as, and ahead of, ACC_CONF and GYR_CONF,
    // and that burst enables the sensors only after the representation and interrupt setup.
    ASSERT_FALSE(bmi.writes.empty());
    const Write &last = bmi.writes.back();
    EXPECT_EQ(FILTER_CONF, last.reg);
    EXPECT_EQ(std::vector<uint16_t>({0x0202, 0xe23b, GYR_CONF_NORMAL}), last.words);
    EXPECT_EQ(1u, writeCount(LEGACY_CONF, 0x0001));
    EXPECT_EQ(1u, writeCount(INT_MAP_HW, 0x0004));
    EXPECT_EQ(1u, writeCount(CMD, SOFT_RESET));

    // Init returns once both sensors have delivered a sample
    EXPECT_GE(bmi.nowUs, bmi.dataReadyUs);
    EXPECT_LT(bmi.nowUs, bmi.dataReadyUs + 2000);

    EXPECT_EQ(1u, exti_init_count);
    EXPECT_FLOAT_EQ(GYRO_SCALE_2000DPS, gyro.scale);
    EXPECT_FLOAT_EQ(0.061035156f, gyro.scale); // 61.035 mdps/LSB, Table 13
    EXPECT_EQ(2048, acc.acc_1G);               // 488.28 ug/LSB, Table 12
    EXPECT_EQ(LEG_ACC_DATA_X, gyro.accDataReg);
    EXPECT_EQ(LEG_GYR_DATA_X, gyro.gyroDataReg);
}

TEST_F(Bmi423, SetsSampleRatesPerMcu)
{
    gyroSetSampleRate(&gyro);
    EXPECT_EQ(GYRO_RATE_6400_Hz, gyro.gyroRateKHz);
    EXPECT_EQ(800, gyro.accSampleRateHz);
#if defined(STM32F4) || defined(STM32F7) || defined(STM32G4)
    EXPECT_EQ(3200, gyro.gyroSampleRateHz);
    EXPECT_EQ(1, gyro.mpuDividerDrops);
#else
    EXPECT_EQ(6400, gyro.gyroSampleRateHz);
    EXPECT_EQ(0, gyro.mpuDividerDrops);
#endif
    gyro.initFn(&gyro);
    // The sensor ODR follows the loop rate, otherwise the EXTI runs at the full 6.4 kHz
    EXPECT_EQ(GYR_ODR, bmi.regs[GYR_CONF] & 0x0f);
}

TEST_F(Bmi423, LowersGyroOdrByTheSampleRateDivider)
{
    const struct { uint8_t dividerDrops; uint8_t odr; } cases[] = {
        { 0, 0x0e }, { 1, 0x0d }, { 3, 0x0c },
    };
    for (const auto &c : cases) {
        gyro.mpuDividerDrops = c.dividerDrops;
        gyro.initFn(&gyro);
        EXPECT_EQ(c.odr, bmi.regs[GYR_CONF] & 0x0f);
        EXPECT_EQ(0x0b, bmi.regs[ACC_CONF] & 0x0f); // the accelerometer stays at 800 Hz
    }
    EXPECT_EQ(0u, failure_mode_count);
}

TEST_F(Bmi423, AppliesPerDeviceHardwareFilter)
{
    const struct { uint16_t filterConf; uint16_t gyrConf; } expected[] = {
        { 0x0202, 0xe24e }, // normal: 200 Hz, 2nd order
        { 0x0202, 0xe2ce }, // option 1: 400 Hz, 2nd order
        { 0x0202, 0xe04e }, // option 2: ODR/2 (800 Hz), 2nd order
#ifdef USE_GYRO_DLPF_EXPERIMENTAL
        { 0x0102, 0xe04e }, // experimental: ODR/2 (800 Hz), 1st order
#endif
    };
    static_assert(sizeof(expected) / sizeof(expected[0]) == GYRO_HARDWARE_LPF_COUNT);
    for (unsigned filter = 0; filter < GYRO_HARDWARE_LPF_COUNT; filter++) {
        gyro.hardware_lpf = filter;
        gyro.initFn(&gyro);
        EXPECT_EQ(expected[filter].filterConf, bmi.regs[FILTER_CONF]);
        EXPECT_EQ(expected[filter].gyrConf, bmi.regs[GYR_CONF]);
    }
    EXPECT_EQ(0u, failure_mode_count);
}

TEST_F(Bmi423, FallsBackToTheNormalFilterForAnOutOfRangeSetting)
{
    gyro.hardware_lpf = GYRO_HARDWARE_LPF_COUNT;
    gyro.initFn(&gyro);
    EXPECT_EQ(0x0202, bmi.regs[FILTER_CONF]);
    EXPECT_EQ(0xe24e, bmi.regs[GYR_CONF]);
    EXPECT_EQ(0u, failure_mode_count);
}

TEST_F(Bmi423, ResetsASensorLeftRunningByTheMcu)
{
    // Previous firmware left the IMU in SPI mode, sampling with another configuration
    bmi.spiMode = true;
    bmi.regs[LEGACY_CONF] = 0;
    bmi.regs[ACC_CONF] = 0x7029;
    bmi.regs[GYR_CONF] = 0x7059;
    bmi.regs[INT_MAP_HW] = 0x00ff;
    bmi.regs[STATUS] = CMD_RDY; // no POR flag left from power-up

    init();

    EXPECT_EQ(0u, failure_mode_count);
    EXPECT_EQ(1u, bmi.softResets);
    EXPECT_EQ(0x0001, bmi.regs[LEGACY_CONF]);
    EXPECT_EQ(0x0004, bmi.regs[INT_MAP_HW]);
    EXPECT_EQ(GYR_CONF_NORMAL, bmi.regs[GYR_CONF]);
}

TEST_F(Bmi423, ReconfiguresAfterEveryReset)
{
    // The 16 bit representation is lost with every reset and has to be enabled again
    gyro.initFn(&gyro);
    gyro.initFn(&gyro);
    EXPECT_EQ(2u, bmi.softResets);
    EXPECT_EQ(2u, writeCount(LEGACY_CONF, 0x0001));
    EXPECT_EQ(0x0001, bmi.regs[LEGACY_CONF]);
    EXPECT_EQ(0u, failure_mode_count);
}

TEST_F(Bmi423, CollectsTheDataReadyFlagsAcrossStatusReads)
{
    // Reading LEG_STATUS clears both flags, so they can arrive in different reads
    bmi.alternateDataReady = true;
    gyro.initFn(&gyro);
    EXPECT_EQ(0u, failure_mode_count);
    EXPECT_EQ(1u, exti_init_count);
}

TEST_F(Bmi423, RetriesAfterADroppedWrite)
{
    bmi.dropReg = LEGACY_CONF;
    bmi.dropWritesTo = 1;
    gyro.initFn(&gyro);
    EXPECT_EQ(0u, failure_mode_count);
    EXPECT_EQ(2u, bmi.softResets);
    EXPECT_EQ(0x0001, bmi.regs[LEGACY_CONF]);
    EXPECT_EQ(1u, exti_init_count);
}

TEST_F(Bmi423, RetriesAfterADroppedSensorConfiguration)
{
    bmi.dropReg = FILTER_CONF;
    bmi.dropWritesTo = 2;
    gyro.initFn(&gyro);
    EXPECT_EQ(0u, failure_mode_count);
    EXPECT_EQ(3u, bmi.softResets);
    EXPECT_EQ(0xe24e, bmi.regs[GYR_CONF]);
}

TEST_F(Bmi423, ReportsInitFailureWhenTheResetNeverHappens)
{
    // Without a reset the POR flag stays clear, so the reset check cannot pass
    bmi.spiMode = true;
    bmi.regs[STATUS] = CMD_RDY;
    bmi.ignoreSoftReset = true;
    gyro.initFn(&gyro);
    expectNotConfigured();
    EXPECT_EQ(0u, bmi.regs[LEGACY_CONF]); // the configuration was never applied
    EXPECT_EQ(0, bmi.regs[GYR_CONF] >> 13);
}

TEST_F(Bmi423, ReportsInitFailureForAnotherChipAfterTheReset)
{
    bmi.chipIdAfterReset = 0x0043; // a BMI323 answers the reset, not a BMI423
    gyro.initFn(&gyro);
    expectNotConfigured();
    EXPECT_EQ(3u, bmi.softResets);
    EXPECT_EQ(0, bmi.regs[GYR_CONF] >> 13);
}

TEST_F(Bmi423, ReportsInitFailureOnAFatalError)
{
    bmi.errAfterReset = 0x0001; // ERR_REG.fatal_err: boot failure
    gyro.initFn(&gyro);
    expectNotConfigured();
    EXPECT_EQ(3u, bmi.softResets);
    EXPECT_EQ(0, bmi.regs[GYR_CONF] >> 13);
}

TEST_F(Bmi423, IgnoresReservedErrorBits)
{
    bmi.errAfterReset = 0xff9c; // reserved, NVM programming and I3C bits only
    bmi.errWhenRunning = 0xff9c;
    gyro.initFn(&gyro);
    EXPECT_EQ(0u, failure_mode_count);
}

TEST_F(Bmi423, ReportsInitFailureWhenNoDataArrives)
{
    bmi.neverReady = true;
    gyro.initFn(&gyro);
    expectNotConfigured();
    EXPECT_EQ(3u, bmi.softResets);
    // Each attempt waits for the bounded start-up time before giving up
    EXPECT_GE(bmi.nowUs, 3 * 200 * 1000ULL);
    EXPECT_LT(bmi.nowUs, 3 * 210 * 1000ULL);
}

TEST_F(Bmi423, ReportsInitFailureOnAnErrorOnceRunning)
{
    const uint16_t errors[] = {0x0002, 0x0020, 0x0040}; // gyr_err, acc_conf_err, gyr_conf_err
    for (const uint16_t error : errors) {
        failure_mode_count = exti_init_count = 0;
        bmi.errWhenRunning = error;
        gyro.initFn(&gyro);
        expectNotConfigured();
    }
}

TEST_F(Bmi423, ReadsSignedLittleEndianSamplesWithoutDma)
{
    gyro.initFn(&gyro);
    setSample();
    for (auto mode : {GYRO_EXTI_NO_INT, GYRO_EXTI_INT}) {
        gyro.gyroModeSPI = mode;
        memset(rx_buffer, 0, 16);
        ASSERT_TRUE(gyro.readFn(&gyro));
        ASSERT_TRUE(acc.readFn(&acc));
        expectSample();
    }
    EXPECT_EQ(4u, sequence_count);
    EXPECT_EQ(sequence_count, wait_count);
}

TEST_F(Bmi423, DoesNotReadDuringInitialisation)
{
    gyro.gyroModeSPI = GYRO_EXTI_INIT;
    acc.ADCRaw[X] = 7;
    ASSERT_TRUE(acc.readFn(&acc));
    EXPECT_EQ(7, acc.ADCRaw[X]);
    EXPECT_EQ(0u, sequence_count);
}

TEST_F(Bmi423, IgnoresAnUnknownAcquisitionMode)
{
    gyro.gyroModeSPI = (gyroModeSPI_e)99;
    gyro.gyroADCRaw[X] = acc.ADCRaw[X] = 7;
    EXPECT_TRUE(gyro.readFn(&gyro));
    EXPECT_TRUE(acc.readFn(&acc));
    EXPECT_EQ(7, gyro.gyroADCRaw[X]);
    EXPECT_EQ(7, acc.ADCRaw[X]);
    EXPECT_EQ(0u, sequence_count);
}

TEST_F(Bmi423, FallsBackWhenInterruptsAreMissing)
{
    gyro.initFn(&gyro);
    dma_available = true;
    gyro.detectedEXTI = 1000;
    // The first call only configures acquisition, so it reports that no sample was read
    ASSERT_FALSE(gyro.readFn(&gyro));
    EXPECT_EQ(GYRO_EXTI_NO_INT, gyro.gyroModeSPI);
    EXPECT_EQ(0u, sequence_count);
    setSample();
    gyro.readFn(&gyro);
    acc.readFn(&acc);
    expectSample();
}

TEST_F(Bmi423, FallsBackWhenDmaIsUnavailable)
{
    gyro.detectedEXTI = 1001;
    ASSERT_FALSE(gyro.readFn(&gyro));
    EXPECT_EQ(GYRO_EXTI_INT, gyro.gyroModeSPI);
}

#ifdef USE_DMA
TEST_F(Bmi423, ReadsCombinedDmaFrameAtCorrectOffsets)
{
    gyro.initFn(&gyro);
    dma_available = true;
    gyro.detectedEXTI = 1001;
    ASSERT_FALSE(gyro.readFn(&gyro));
    ASSERT_EQ(GYRO_EXTI_INT_DMA, gyro.gyroModeSPI);
    EXPECT_EQ(0xd6, tx_buffer[0]); // LEG_ACC_DATA_X, read
    // Address and two dummy bytes, with CS held low for the samples that follow
    EXPECT_EQ(3, gyro.segments[0].len);
    EXPECT_EQ(&rx_buffer[1], gyro.segments[0].u.buffers.rxData);
    EXPECT_EQ(tx_buffer, gyro.segments[0].u.buffers.txData);
    EXPECT_FALSE(gyro.segments[0].negateCS);
    EXPECT_EQ(nullptr, gyro.segments[0].callback);
    // Six words at an even address with an even length, so the F4 SPI DMA writes whole
    // halfwords and an unsynchronised read never sees half of a new sample
    EXPECT_EQ(12, gyro.segments[1].len);
    EXPECT_EQ(&rx_buffer[4], gyro.segments[1].u.buffers.rxData);
    EXPECT_EQ(0u, (uintptr_t)gyro.segments[1].u.buffers.rxData & 1);
    EXPECT_EQ(&tx_buffer[3], gyro.segments[1].u.buffers.txData);
    EXPECT_TRUE(gyro.segments[1].negateCS);
    EXPECT_EQ(mpuIntcallback, gyro.segments[1].callback);
    EXPECT_EQ(0, gyro.segments[2].len);
    EXPECT_EQ((uint32_t)(uintptr_t)&gyro, gyro.dev.callbackArg);
    setSample();
    spiSequence(&gyro.dev, gyro.segments); // simulate the EXTI-triggered transfer
    ASSERT_TRUE(gyro.readFn(&gyro));
    ASSERT_TRUE(acc.readFn(&acc));
    expectSample();
    EXPECT_EQ(1u, sequence_count);
    EXPECT_EQ(0u, wait_count); // consume the completed DMA buffer without a new transaction
}
#else
TEST_F(Bmi423, FallsBackWhenDmaIsNotCompiled)
{
    dma_available = true;
    gyro.detectedEXTI = 1001;
    ASSERT_FALSE(gyro.readFn(&gyro));
    EXPECT_EQ(GYRO_EXTI_INT, gyro.gyroModeSPI);
}
#endif

extern "C" {
void spiReadRegBuf(const extDevice_t *, uint8_t reg, uint8_t *data, uint8_t length)
{
    EXPECT_TRUE(reg & 0x80);
    bmiRead(reg & 0x7f, data, length);
}

void spiWriteRegBuf(const extDevice_t *, uint8_t reg, uint8_t *data, uint32_t length)
{
    EXPECT_FALSE(reg & 0x80);
    // A single byte, or an odd trailing byte, would be discarded by the device
    EXPECT_GT(length, 0u);
    EXPECT_EQ(0u, length % 2);
    bmiWrite(reg, data, length);
}

void spiSequence(const extDevice_t *, busSegment_t *segments)
{
    sequence_count++;
    // As on the bus, segments that keep CS low form a single transaction with the device
    uint8_t rx[32];
    unsigned length = 0;
    busSegment_t *segment = segments;
    for (; segment->len; segment++) {
        ASSERT_NE(nullptr, segment->u.buffers.rxData);
        // Every segment has to fit the 16 byte device receive buffer
        ASSERT_LE(segment->u.buffers.rxData + segment->len, rx_buffer_end);
        length += segment->len;
        if (segment[1].len) {
            // CS stays low and only the final segment reports completion
            ASSERT_FALSE(segment->negateCS);
            ASSERT_EQ(nullptr, segment->callback);
        } else {
            ASSERT_TRUE(segment->negateCS);
        }
    }
    ASSERT_LE(length, sizeof(rx));
    const uint8_t command = segments[0].u.buffers.txData[0];
    ASSERT_TRUE(command & 0x80);
    rx[0] = COMMAND_BYTE;
    bmiRead(command & 0x7f, &rx[1], length - 1);

    unsigned offset = 0;
    for (segment = segments; segment->len; segment++) {
        memcpy(segment->u.buffers.rxData, &rx[offset], segment->len);
        offset += segment->len;
    }
}

void spiWait(const extDevice_t *) { wait_count++; }
uint16_t spiCalculateDivider(uint32_t frequency) { spi_frequency = frequency; return 16; }
void spiSetClkDivisor(const extDevice_t *, uint16_t) {}
bool spiUseDMA(const extDevice_t *) { return dma_available; }
void delay(timeMs_t ms) { bmi.nowUs += ms * 1000ULL; }
void delayMicroseconds(uint32_t us) { bmi.nowUs += us; }
void mpuGyroInit(gyroDev_t *) { exti_init_count++; }
void failureMode(failureMode_e) { failure_mode_count++; }
busStatus_e mpuIntcallback(uint32_t) { return BUS_READY; }
}
