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

// Bosch BMI423 driver. Section, table and register references are to the
// datasheet BST-BMI423-DS002-03.
//
// The BMI423 has 16 bit registers with 8 bit addresses. A SPI read returns two
// dummy bytes before the first register (6.2.2), and a write has to send both
// bytes of each register or the device discards it. The driver uses the 16 bit
// data representation (LEGACY_CONF), which matches the 16 bit sensor pipeline.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_ACCGYRO_BMI423

#include "common/utils.h"

#include "drivers/accgyro/accgyro.h"
#include "drivers/accgyro/accgyro_mpu.h"
#include "drivers/accgyro/accgyro_spi_bmi423.h"
#include "drivers/bus_spi.h"
#include "drivers/system.h"
#include "drivers/time.h"

// Table 1: 10 MHz for VDDIO >= 1.62 V
#define BMI423_MAX_SPI_CLK_HZ               10000000

// 6.2.1: the interface switches to SPI 200 us after a rising edge on CSB
#define BMI423_SPI_SWITCH_US                250
// 5.11.5: a soft reset has the power-on timing, 1.2 ms (Table 2)
#define BMI423_SOFT_RESET_MS                2
// 6.3.1: at least 2 us of interface idle time after a write
#define BMI423_WRITE_IDLE_US                2
// Table 6: the gyro starts up in 53 ms, and reports a failure within 350 ms (5.5)
#define BMI423_STARTUP_TIMEOUT_MS           200
#define BMI423_INIT_ATTEMPTS                3

#define GYRO_EXTI_DETECT_THRESHOLD          1000

// A read returns the address byte and two dummy bytes ahead of the data (6.2.2)
#define BMI423_READ_DUMMY_BYTES             2
#define BMI423_READ_PREFIX_LEN              (1 + BMI423_READ_DUMMY_BYTES)
#define BMI423_SPI_READ                     0x80

// Register map (7.1)
#define BMI423_REG_CHIP_ID                  0x00
#define BMI423_REG_ERR_REG                  0x07
#define BMI423_REG_STATUS                   0x08
#define BMI423_REG_FILTER_CONF              0x25
#define BMI423_REG_ACC_CONF                 0x26
#define BMI423_REG_GYR_CONF                 0x27
#define BMI423_REG_IO_INT_CTRL              0x33
#define BMI423_REG_INT_CONF                 0x34
#define BMI423_REG_INT_MAP_HW               0x35
#define BMI423_REG_LEG_ERR_REG              0x54
#define BMI423_REG_LEG_STATUS               0x55
#define BMI423_REG_LEG_ACC_DATA_X           0x56
#define BMI423_REG_LEG_GYR_DATA_X           0x59
#define BMI423_REG_LEGACY_CONF              0x7B
#define BMI423_REG_CMD                      0x7E

// ERR_REG and LEG_ERR_REG: fatal_err, gyr_err, acc_conf_err, gyr_conf_err.
// The reserved bits can be ignored (5.11.4).
#define BMI423_ERR_FATAL                    0x0001
#define BMI423_ERR_GYR                      0x0002
#define BMI423_ERR_ACC_CONF                 0x0020
#define BMI423_ERR_GYR_CONF                 0x0040
#define BMI423_ERR_MASK                     (BMI423_ERR_FATAL | BMI423_ERR_GYR | BMI423_ERR_ACC_CONF | BMI423_ERR_GYR_CONF)

// STATUS and LEG_STATUS
#define BMI423_STATUS_CMD_RDY               0x0002
#define BMI423_STATUS_DRDY_GYR              0x0008
#define BMI423_STATUS_DRDY_ACC              0x0010
#define BMI423_STATUS_POR_DETECTED          0x0080

#define BMI423_CMD_SOFT_RESET               0xDEAF

#define BMI423_LEGACY_CONF_16BIT            0x0001

// FILTER_CONF
#define BMI423_FILTER_IIR_1ST_ORDER         1
#define BMI423_FILTER_IIR_2ND_ORDER         2
#define BMI423_FILTER_ACC_SHIFT             0
#define BMI423_FILTER_GYR_SHIFT             8

// ACC_CONF and GYR_CONF
#define BMI423_CONF_ODR_SHIFT               0
#define BMI423_CONF_RANGE_SHIFT             4
#define BMI423_CONF_BW_SHIFT                7
#define BMI423_CONF_MODE_SHIFT              13
#define BMI423_CONF_MODE_HIGH_PERFORMANCE   7
#define BMI423_ODR_800HZ                    0x0B
#define BMI423_ODR_6400HZ                   0x0E
#define BMI423_BW_ODR_HALF                  0 // ODR/2, at most 800 Hz
#define BMI423_BW_200HZ                     4
#define BMI423_BW_400HZ                     5
#define BMI423_ACC_RANGE_16G                3 // 16 bit representation only
#define BMI423_GYR_RANGE_2000DPS            4 // 16 bit representation only

// IO_INT_CTRL: INT1 push-pull, active high, output enabled
#define BMI423_INT1_LVL_ACTIVE_HIGH         0x0001
#define BMI423_INT1_OUTPUT_EN               0x0004
// INT_CONF: INT1 in long pulsed mode (39 us, Table 28), for the rising edge EXTI
#define BMI423_INT1_MODE_PULSED_LONG        0x0003
// INT_MAP_HW: gyro data ready on INT1
#define BMI423_GYR_DRDY_INT1                0x0004

typedef struct {
    uint8_t bandwidth;
    uint8_t filterType;
} bmi423GyroLpf_t;

static uint16_t bmi423ReadReg(const extDevice_t *dev, uint8_t reg)
{
    uint8_t data[BMI423_READ_DUMMY_BYTES + sizeof(uint16_t)];

    spiReadRegBuf(dev, reg | BMI423_SPI_READ, data, sizeof(data));

    return data[BMI423_READ_DUMMY_BYTES] | (data[BMI423_READ_DUMMY_BYTES + 1] << 8);
}

static void bmi423WriteRegs(const extDevice_t *dev, uint8_t reg, const uint16_t *values, unsigned count)
{
    uint8_t data[3 * sizeof(uint16_t)];

    for (unsigned index = 0; index < count; index++) {
        data[2 * index] = values[index] & 0xff;
        data[2 * index + 1] = values[index] >> 8;
    }

    spiWriteRegBuf(dev, reg, data, 2 * count);
    delayMicroseconds(BMI423_WRITE_IDLE_US);
}

// Writes consecutive registers in one burst, then reads them back
static bool bmi423WriteRegsVerified(const extDevice_t *dev, uint8_t reg, const uint16_t *values, unsigned count)
{
    uint8_t data[BMI423_READ_DUMMY_BYTES + 3 * sizeof(uint16_t)];

    bmi423WriteRegs(dev, reg, values, count);
    spiReadRegBuf(dev, reg | BMI423_SPI_READ, data, BMI423_READ_DUMMY_BYTES + 2 * count);

    for (unsigned index = 0; index < count; index++) {
        const uint8_t *word = &data[BMI423_READ_DUMMY_BYTES + 2 * index];
        if ((word[0] | (word[1] << 8)) != values[index]) {
            return false;
        }
    }

    return true;
}

static bool bmi423WriteRegVerified(const extDevice_t *dev, uint8_t reg, uint16_t value)
{
    return bmi423WriteRegsVerified(dev, reg, &value, 1);
}

// The interface starts in I2C mode after power-up and after a soft reset. A
// read toggles CSB, which switches it to SPI; the data of that read is invalid.
static void bmi423EnableSpi(const extDevice_t *dev)
{
    bmi423ReadReg(dev, BMI423_REG_CHIP_ID);
    delayMicroseconds(BMI423_SPI_SWITCH_US);
}

static bool bmi423ChipIdMatches(const extDevice_t *dev)
{
    // The upper byte of CHIP_ID is reserved
    return (bmi423ReadReg(dev, BMI423_REG_CHIP_ID) & 0xff) == BMI423_CHIP_ID_CONST;
}

uint8_t bmi423SpiDetect(const extDevice_t *dev)
{
    bmi423EnableSpi(dev);

    if (!bmi423ChipIdMatches(dev)) {
        return MPU_NONE;
    }

    return BMI_423_SPI;
}

static bool bmi423Reset(const extDevice_t *dev)
{
    // An MCU-only reset can leave the IMU running with the previous configuration.
    // Reading STATUS clears a POR flag left from power-up, so that a set flag after
    // the soft reset shows the reset took place.
    bmi423EnableSpi(dev);
    bmi423ReadReg(dev, BMI423_REG_STATUS);

    const uint16_t softReset = BMI423_CMD_SOFT_RESET;
    bmi423WriteRegs(dev, BMI423_REG_CMD, &softReset, 1);
    delay(BMI423_SOFT_RESET_MS);

    bmi423EnableSpi(dev);
    if (!bmi423ChipIdMatches(dev)) {
        return false;
    }

    // Figure 2: no error, and the POR flag set by the reset
    if (bmi423ReadReg(dev, BMI423_REG_ERR_REG) & BMI423_ERR_MASK) {
        return false;
    }

    const uint16_t status = bmi423ReadReg(dev, BMI423_REG_STATUS);
    return (status & (BMI423_STATUS_POR_DETECTED | BMI423_STATUS_CMD_RDY)) ==
           (BMI423_STATUS_POR_DETECTED | BMI423_STATUS_CMD_RDY);
}

static bool bmi423WaitForData(const extDevice_t *dev)
{
    // Reading LEG_STATUS clears the data ready flags, so collect them across reads
    const uint16_t dataReady = BMI423_STATUS_DRDY_GYR | BMI423_STATUS_DRDY_ACC;
    uint16_t status = 0;

    for (unsigned elapsedMs = 0; elapsedMs <= BMI423_STARTUP_TIMEOUT_MS; elapsedMs++) {
        status |= bmi423ReadReg(dev, BMI423_REG_LEG_STATUS);
        if ((status & dataReady) == dataReady) {
            return !(bmi423ReadReg(dev, BMI423_REG_LEG_ERR_REG) & BMI423_ERR_MASK);
        }
        if (elapsedMs < BMI423_STARTUP_TIMEOUT_MS) {
            delay(1);
        }
    }

    return false;
}

static bool bmi423Configure(const extDevice_t *dev, uint8_t hardware_lpf, uint8_t gyroOdr)
{
    // Table 15: these bandwidths are valid for every gyro ODR from 1.6 kHz to 6.4 kHz.
    // The normal setting is the one closest to the MPU6000's 250 Hz.
    static const bmi423GyroLpf_t lpfOptions[GYRO_HARDWARE_LPF_COUNT] = {
        [GYRO_HARDWARE_LPF_NORMAL] = { BMI423_BW_200HZ, BMI423_FILTER_IIR_2ND_ORDER },
        [GYRO_HARDWARE_LPF_OPTION_1] = { BMI423_BW_400HZ, BMI423_FILTER_IIR_2ND_ORDER },
        [GYRO_HARDWARE_LPF_OPTION_2] = { BMI423_BW_ODR_HALF, BMI423_FILTER_IIR_2ND_ORDER },
#ifdef USE_GYRO_DLPF_EXPERIMENTAL
        // The unfiltered bypass is limited to 6.4 kHz, so use the shallowest filter instead
        [GYRO_HARDWARE_LPF_EXPERIMENTAL] = { BMI423_BW_ODR_HALF, BMI423_FILTER_IIR_1ST_ORDER },
#endif
    };

    // MSP_SET_FILTER_CONFIG stores gyro_hardware_lpf unchecked; fall back to the default
    if (hardware_lpf >= GYRO_HARDWARE_LPF_COUNT) {
        hardware_lpf = GYRO_HARDWARE_LPF_NORMAL;
    }

    if (!bmi423Reset(dev)) {
        return false;
    }

    const struct {
        uint8_t reg;
        uint16_t value;
    } config[] = {
        // 16 bit representation, which has to be set again after every reset (5.6.3)
        { BMI423_REG_LEGACY_CONF, BMI423_LEGACY_CONF_16BIT },
        { BMI423_REG_IO_INT_CTRL, BMI423_INT1_OUTPUT_EN | BMI423_INT1_LVL_ACTIVE_HIGH },
        { BMI423_REG_INT_CONF, BMI423_INT1_MODE_PULSED_LONG },
        { BMI423_REG_INT_MAP_HW, BMI423_GYR_DRDY_INT1 },
    };

    for (unsigned index = 0; index < ARRAYLEN(config); index++) {
        if (!bmi423WriteRegVerified(dev, config[index].reg, config[index].value)) {
            return false;
        }
    }

    const bmi423GyroLpf_t *lpf = &lpfOptions[hardware_lpf];

    // FILTER_CONF only takes effect when ACC_CONF and GYR_CONF are written after it, and the
    // three are best written together (5.6.3). They are consecutive, so one burst does both.
    const uint16_t sensorConfig[] = {
        // FILTER_CONF: 2nd order accelerometer filter, the selected gyro filter
        (BMI423_FILTER_IIR_2ND_ORDER << BMI423_FILTER_ACC_SHIFT) |
        (lpf->filterType << BMI423_FILTER_GYR_SHIFT),
        // ACC_CONF: high performance, 800 Hz, bandwidth ODR/4, +/-16 g
        (BMI423_CONF_MODE_HIGH_PERFORMANCE << BMI423_CONF_MODE_SHIFT) |
        (BMI423_BW_200HZ << BMI423_CONF_BW_SHIFT) |
        (BMI423_ACC_RANGE_16G << BMI423_CONF_RANGE_SHIFT) |
        (BMI423_ODR_800HZ << BMI423_CONF_ODR_SHIFT),
        // GYR_CONF: high performance, selected ODR and bandwidth, +/-2000 dps
        (BMI423_CONF_MODE_HIGH_PERFORMANCE << BMI423_CONF_MODE_SHIFT) |
        (lpf->bandwidth << BMI423_CONF_BW_SHIFT) |
        (BMI423_GYR_RANGE_2000DPS << BMI423_CONF_RANGE_SHIFT) |
        (gyroOdr << BMI423_CONF_ODR_SHIFT),
    };

    return bmi423WriteRegsVerified(dev, BMI423_REG_FILTER_CONF, sensorConfig, ARRAYLEN(sensorConfig)) &&
           bmi423WaitForData(dev);
}

static void bmi423AccInit(accDev_t *acc)
{
    // +/-16 g in the 16 bit representation: 488.28 ug/LSB (Table 12)
    acc->acc_1G = 512 * 4;
}

static bool bmi423AccReadSPI(accDev_t *acc)
{
    gyroDev_t *gyro = acc->gyro;
    int16_t *accData = (int16_t *)gyro->dev.rxBuf;

    switch (gyro->gyroModeSPI) {
    case GYRO_EXTI_INT:
    case GYRO_EXTI_NO_INT:
    {
        gyro->dev.txBuf[0] = BMI423_REG_LEG_ACC_DATA_X | BMI423_SPI_READ;

        busSegment_t segments[] = {
                {.u.buffers = {NULL, NULL}, BMI423_READ_PREFIX_LEN + 3 * sizeof(int16_t), true, NULL},
                {.u.link = {NULL, NULL}, 0, true, NULL},
        };
        segments[0].u.buffers.txData = gyro->dev.txBuf;
        segments[0].u.buffers.rxData = &gyro->dev.rxBuf[1];

        spiSequence(&gyro->dev, &segments[0]);

        // Wait for completion
        spiWait(&gyro->dev);

        // The address and dummy bytes fill rxBuf[1..3], so the samples start word aligned
        acc->ADCRaw[X] = accData[2];
        acc->ADCRaw[Y] = accData[3];
        acc->ADCRaw[Z] = accData[4];
        break;
    }

    case GYRO_EXTI_INT_DMA:
    {
        // The gyro DMA frame starts with the accelerometer. If the read was triggered in the
        // interrupt, don't wait: the worst case is a sample from the previous frame.
        acc->ADCRaw[X] = accData[2];
        acc->ADCRaw[Y] = accData[3];
        acc->ADCRaw[Z] = accData[4];
        break;
    }

    case GYRO_EXTI_INIT:
    default:
        break;
    }

    return true;
}

bool bmi423SpiAccDetect(accDev_t *acc)
{
    if (acc->mpuDetectionResult.sensor != BMI_423_SPI) {
        return false;
    }

    acc->initFn = bmi423AccInit;
    acc->readFn = bmi423AccReadSPI;

    return true;
}

static void bmi423GyroInit(gyroDev_t *gyro)
{
    const extDevice_t *dev = &gyro->dev;

    spiSetClkDivisor(dev, spiCalculateDivider(BMI423_MAX_SPI_CLK_HZ));

    // Each ODR code step halves the rate (6.4 kHz, 3.2 kHz, ...), see gyroSetSampleRate()
    const uint8_t gyroOdr = BMI423_ODR_6400HZ - llog2(gyro->mpuDividerDrops + 1);

    bool configured = false;
    for (unsigned attempt = 0; attempt < BMI423_INIT_ATTEMPTS && !configured; attempt++) {
        configured = bmi423Configure(dev, gyro->hardware_lpf, gyroOdr);
    }
    if (!configured) {
        failureMode(FAILURE_GYRO_INIT_FAILED);
        return;
    }

    // +/-2000 dps in the 16 bit representation: 61.035 mdps/LSB (Table 13)
    gyro->scale = GYRO_SCALE_2000DPS;

    mpuGyroInit(gyro);
    gyro->accDataReg = BMI423_REG_LEG_ACC_DATA_X;
    gyro->gyroDataReg = BMI423_REG_LEG_GYR_DATA_X;
}

static bool bmi423GyroReadSPI(gyroDev_t *gyro)
{
    int16_t *gyroData = (int16_t *)gyro->dev.rxBuf;

    switch (gyro->gyroModeSPI) {
    case GYRO_EXTI_INIT:
    {
        // The bytes clocked out after the address are ignored by the device
        memset(gyro->dev.txBuf, 0x00, 16);

        // We need some offset from the gyro interrupts to ensure sampling after the interrupt
        gyro->gyroDmaMaxDuration = 5;

        // Check that minimum number of interrupts have been detected
        if (gyro->detectedEXTI > GYRO_EXTI_DETECT_THRESHOLD) {
#ifdef USE_DMA
            if (spiUseDMA(&gyro->dev)) {
                gyro->dev.callbackArg = (uint32_t)(uintptr_t)gyro;
                // Read the three accelerometer words immediately followed by the three gyro words.
                // The address and dummy bytes go in their own segment, with CS held low, so that
                // the samples arrive at an even address with an even length. The F4 SPI DMA then
                // writes whole halfwords, and a read that does not wait for the DMA never sees
                // half of a new sample.
                gyro->dev.txBuf[0] = BMI423_REG_LEG_ACC_DATA_X | BMI423_SPI_READ;
                gyro->segments[0].len = BMI423_READ_PREFIX_LEN;
                gyro->segments[0].callback = NULL;
                gyro->segments[0].u.buffers.txData = gyro->dev.txBuf;
                gyro->segments[0].u.buffers.rxData = &gyro->dev.rxBuf[1];
                gyro->segments[0].negateCS = false;
                gyro->segments[1].len = 6 * sizeof(int16_t);
                gyro->segments[1].callback = mpuIntcallback;
                gyro->segments[1].u.buffers.txData = &gyro->dev.txBuf[BMI423_READ_PREFIX_LEN];
                gyro->segments[1].u.buffers.rxData = &gyro->dev.rxBuf[1 + BMI423_READ_PREFIX_LEN];
                gyro->segments[1].negateCS = true;
                gyro->segments[2].len = 0;
                gyro->gyroModeSPI = GYRO_EXTI_INT_DMA;
            } else
#endif
            {
                // Interrupts are present, but no DMA
                gyro->gyroModeSPI = GYRO_EXTI_INT;
            }
        } else {
            gyro->gyroModeSPI = GYRO_EXTI_NO_INT;
        }
        // This call configures acquisition; no sensor data has been read yet
        return false;
    }

    case GYRO_EXTI_INT:
    case GYRO_EXTI_NO_INT:
    {
        gyro->dev.txBuf[0] = BMI423_REG_LEG_GYR_DATA_X | BMI423_SPI_READ;

        busSegment_t segments[] = {
                {.u.buffers = {NULL, NULL}, BMI423_READ_PREFIX_LEN + 3 * sizeof(int16_t), true, NULL},
                {.u.link = {NULL, NULL}, 0, true, NULL},
        };
        segments[0].u.buffers.txData = gyro->dev.txBuf;
        segments[0].u.buffers.rxData = &gyro->dev.rxBuf[1];

        spiSequence(&gyro->dev, &segments[0]);

        // Wait for completion
        spiWait(&gyro->dev);

        gyro->gyroADCRaw[X] = gyroData[2];
        gyro->gyroADCRaw[Y] = gyroData[3];
        gyro->gyroADCRaw[Z] = gyroData[4];
        break;
    }

    case GYRO_EXTI_INT_DMA:
    {
        // If read was triggered in interrupt don't bother waiting. The worst that could happen is that we pick
        // up an old value.
        gyro->gyroADCRaw[X] = gyroData[5];
        gyro->gyroADCRaw[Y] = gyroData[6];
        gyro->gyroADCRaw[Z] = gyroData[7];
        break;
    }

    default:
        break;
    }

    return true;
}

bool bmi423SpiGyroDetect(gyroDev_t *gyro)
{
    if (gyro->mpuDetectionResult.sensor != BMI_423_SPI) {
        return false;
    }

    gyro->initFn = bmi423GyroInit;
    gyro->readFn = bmi423GyroReadSPI;

    return true;
}

#endif // USE_ACCGYRO_BMI423
