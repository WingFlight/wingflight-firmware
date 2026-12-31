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

#pragma once

/*
 * Common definitions for all RP2350/RP2354 targets.
 * Ported from betaflight/src/platform/PICO/target/common/target_RP2350.h
 * and betaflight/src/platform/PICO/target/{RP2350A,RP2350B}/target.h,
 * merged into wingflight's unified-target layout (one target.mk dispatches
 * on TARGET=RP2350A/RP2350B/RP2354A/RP2354B, see RP2350_UNIFIED/target.mk).
 */

#define USE_UNIFIED_TARGET

#if defined(RP2350A)
#define TARGET_BOARD_IDENTIFIER "235A"
#define USBD_PRODUCT_STRING     "Wingflight - RP2350A"
#define UARTHARDWARE_MAX_PINS 8
#define MAX_SPI_PIN_SEL 4
#elif defined(RP2350B)
#define TARGET_BOARD_IDENTIFIER "235B"
#define USBD_PRODUCT_STRING     "Wingflight - RP2350B"
#define UARTHARDWARE_MAX_PINS 12
#define MAX_SPI_PIN_SEL 6
#elif defined(RP2354A)
// Derived from RP2350A: same package/pinout, on-die 2MB flash instead of external QSPI.
#define TARGET_BOARD_IDENTIFIER "254A"
#define USBD_PRODUCT_STRING     "Wingflight - RP2354A"
#define UARTHARDWARE_MAX_PINS 8
#define MAX_SPI_PIN_SEL 4
#elif defined(RP2354B)
// Derived from RP2350B: same package/pinout, on-die 2MB flash instead of external QSPI.
#define TARGET_BOARD_IDENTIFIER "254B"
#define USBD_PRODUCT_STRING     "Wingflight - RP2354B"
#define UARTHARDWARE_MAX_PINS 12
#define MAX_SPI_PIN_SEL 6
#else
#error "No RP2350/RP2354 variant defined. TARGET must be one of RP2350A, RP2350B, RP2354A, RP2354B."
#endif

// USE_MULTICORE turns on the multicore API (core 1 + dispatch). Core 0 stays
// the single-threaded flight-control loop, interrupts included; core 1 takes
// the asynchronous, host-paced work that would otherwise jitter it - the USB
// device stack and its transmit queue - plus any registered work-buffer
// consumers.
// ENABLE_MULTICORE_INIT additionally runs the FC init phases on core 1; that
// is boot-time only, brings no runtime benefit, and stays off.
#define USE_MULTICORE
//#define ENABLE_MULTICORE_INIT

// RP2350 has 2 real hardware UART peripherals: uart0/uart1, mapped here to
// wingflight's 1-based UARTDevice_e naming as UARTDEV_1/UARTDEV_2, matching
// STM32 targets' convention. PIO-based extra UARTs are exposed as
// SOFTSERIAL1/2 (see the USE_SOFTSERIAL block below), not as further
// hardware-UART numbers like betaflight's USE_PIOUART0/1.
#define USE_UART1
#define USE_UART2

// RP2350's PL011 UARTs have no native single-wire half-duplex mode (unlike
// STM32's USART) and a given instance's TX/RX are always two distinct,
// fixed GPIOs - so SERIAL_BIDIR on UART1/UART2 requires an external SPST
// analog switch joining those two pins, gated by one more GPIO. This just
// exposes that gate pin as a CLI resource (`resource SERIAL_BIDIR_EN <n>
// <pin>`, n=1/2); boards without the switch simply leave it unset (NONE)
// and fall back to a bare wire-tie, matching the pre-existing behavior. See
// drivers/serial_uart_pico.c.
#define USE_SERIAL_BIDIR_SWITCH
// "Soft serial" on PICO = extra UARTs bit-banged by PIO state machines
// (drivers/serial_softserial_pico.c) on the PIO_UART_INDEX block - not
// timer-interrupt bit-banging like STM32, so they are not limited to low
// baud rates. Pins via the standard CLI resources (resource SERIAL_TX/RX
// 11 and 12).
#define USE_SOFTSERIAL1
#define USE_SOFTSERIAL2
#define SERIAL_PORT_COUNT 5 // USB VCP + 2 hardware UARTs + 2 PIO soft serial

#define USE_SPI
#define SPIDEV_COUNT 2
#define USE_SPI_DEVICE_0
#define USE_SPI_DEVICE_1
#define USE_SPI_DMA_ENABLE_LATE

// QMI/QuadSPI driver (drivers/bus_quadspi_pico.c) is compiled but dormant:
// USE_QUADSPI (+ USE_QUADSPI_DEVICE_1, see fc/init.c) is deliberately not
// defined - blackbox storage uses external SPI flash / SD-SPI,
// not the QMI window. QUADSPIDEV_COUNT comes
// from drivers/bus_quadspi.h once USE_QUADSPI is enabled.

#define USE_I2C
#define I2C_FULL_RECONFIGURABILITY
#define I2CDEV_COUNT 2
#define USE_I2C_DEVICE_0
#define USE_I2C_DEVICE_1

#define USE_ADC

// Generic, auto-detecting sensor/storage set - mirrors STM32_UNIFIED's
// target.h. Board-specific pin/bus assignment (GYRO_CS/GYRO_EXTI resources,
// gyro_1_bustype/gyro_1_spibus, baro_hardware, flash_spi_bus, etc.) happens
// entirely via the runtime CLI config, not compile-time target code - see
// wingflight-targets' example .config files. Compiling every known chip
// driver in and letting runtime detection pick the right one is the
// intended model, same as every STM32 unified target.
#define USE_ACC
#define USE_GYRO

#undef USE_ACC_MPU6050
#undef USE_GYRO_MPU6050
#undef USE_ACC_MPU6500
#undef USE_GYRO_MPU6500
#define USE_ACC_SPI_MPU6500
#define USE_GYRO_SPI_MPU6500
#define USE_ACC_SPI_MPU6000
#define USE_GYRO_SPI_MPU6000
#define USE_ACC_SPI_ICM20689
#define USE_GYRO_SPI_ICM20689
#undef USE_ACCGYRO_LSM6DSO
#undef USE_ACCGYRO_BMI160
#define USE_ACCGYRO_BMI270
#define USE_ACCGYRO_SPI_BMI323
#define USE_ACCGYRO_SPI_BMI088
#define USE_GYRO_SPI_ICM42605
#define USE_GYRO_SPI_ICM42688P
#define USE_ACC_SPI_ICM42605
#define USE_ACC_SPI_ICM42688P

#define USE_MAG
#define USE_MAG_DATA_READY_SIGNAL
#define USE_MAG_HMC5883
#define USE_MAG_SPI_HMC5883
#define USE_MAG_QMC5883
#define USE_MAG_LIS3MDL
#define USE_MAG_AK8963
#define USE_MAG_MPU925X_AK8963
#define USE_MAG_SPI_AK8963
#define USE_MAG_AK8975

#define USE_BARO
#define USE_BARO_MS5611
#define USE_BARO_SPI_MS5611
#define USE_BARO_BMP085
#define USE_BARO_BMP280
#define USE_BARO_SPI_BMP280
#define USE_BARO_BMP388
#define USE_BARO_SPI_BMP388
#define USE_BARO_LPS
#define USE_BARO_SPI_LPS
#define USE_BARO_QMP6988
#define USE_BARO_SPI_QMP6988
#define USE_BARO_DPS310
#define USE_BARO_SPI_DPS310
#define USE_BARO_BMP581
#define USE_BARO_SPI_BMP581

// Blackbox storage: a dedicated external SPI flash chip and/or an SD card
// over SPI, not the on-die/QSPI flash the firmware runs from. Erasing that
// stalls code fetches on both cores, and RP2354 has only 2MB of it. SDIO is
// STM32-hardware-specific and not applicable to PICO, so SPI-only for the
// SD card, matching the `SDCARD_SPI`/`ONBOARDFLASH` FEATURES in
// RP2350_UNIFIED/target.mk (not `SDCARD_SDIO`).
#define USE_SDCARD
#define USE_SDCARD_SPI
#define USE_SDCARD_BENCH        // CLI sd_bench, remove to leave it out of the build

#define USE_FLASHFS
#define USE_FLASHFS_LOOP
#define USE_FLASH_TOOLS
#define USE_FLASH_M25P16
#define USE_FLASH_W25N01G
#define USE_FLASH_W25M
#define USE_FLASH_W25M512
#define USE_FLASH_W25M02G
#define USE_FLASH_W25Q128FV

#define USE_VCP

// USB-MSC over TinyUSB (drivers/usb_pico/usb_msc_pico.c implements the
// tud_msc_* callbacks against the SD-SPI / flashfs-emfat storage backends,
// wired via make/mcu/RP2350.mk's MSC_SRC). Must be defined here explicitly:
// common_pre.h only defines USE_USB_MSC inside its per-STM32-family blocks,
// which PICO never enters.
#define USE_USB_MSC

// Same per-STM32-family-block trap as USE_USB_MSC: without this,
// system_rp2350.c's systemReset(reason) compiles out the
// persistentObjectWrite() of the reset reason, so systemResetToMsc() (the
// configurator's "reboot into mass storage" path) could never be detected
// after the reboot by mscCheckBootAndReset(). The SRAM-backed store
// (drivers/persistent_rp2350.c, .uninitialized_data NOLOAD section in the
// pico linker scripts) is compiled either way - only this gate was missing.
#define USE_PERSISTENT_OBJECTS

// More flags common_pre.h only grants inside its per-STM32-family blocks,
// all platform-agnostic and applicable here:
// - RPM filter + dynamic notch: the two main gyro filtering features; RPM
//   filter is fed by the bidirectional-DSHOT eRPM telemetry this port
//   already implements.
// - DSHOT telemetry stats: per-motor invalid-packet percentages for
//   CLI/MSP - without it those report "NO DATA".
// - Late task statistics: scheduler bookkeeping used by tasks/status CLI.
#define USE_RPM_FILTER
#define USE_DYN_NOTCH_FILTER
#define USE_DSHOT_TELEMETRY_STATS
#define USE_LATE_TASK_STATISTICS

// Board-config-as-custom-defaults (the wingflight-targets .config
// distribution model, same as STM32_UNIFIED): a dedicated
// FLASH_CUSTOM_DEFAULTS region (16K, NOLOAD - stays erased unless a build
// tool/configurator writes a "## Wingflight Custom Defaults"-prefixed blob
// there) that cli.c's resetConfigToCustomDefaults() applies on `defaults`.
#define USE_CUSTOM_DEFAULTS

// Same generic feature set as STM32_UNIFIED's target.h.
#define USE_BEEPER                      // drivers/sound_beeper.c; frequency mode via pwm_beeper_pico.c
#define USE_GYRO_CLK                    // gyro CLKIN square wave from a PWM slice, drivers/gyro_clkin_pico.c
#define USE_USB_DETECT                  // plain GPIO input, drivers/usb_io.c
#define USE_FREQ_SENSOR                 // RPM inputs: GPIO edge IRQ + cycle counter, drivers/freq_pico.c
#define USE_ESCSERIAL                   // ESC passthrough on motor pins via PIO soft serial, drivers/serial_escserial_pico.c
#define USE_TELEMETRY_CASTLE            // Castle Link Live on motor 1 via PIO, drivers/castle_telemetry_pico.c
#define USE_SERVO_GEOMETRY_CORRECTION
#undef  USE_GYRO_DLPF_EXPERIMENTAL
#undef  USE_CRSF_V3
#undef  USE_RCDEVICE

// Keeps the RTC across a reboot into USB mass storage, so log files get real
// timestamps. Only needs RTC time, flashfs, MSC and persistent objects, all of
// which PICO has; common_pre.h grants it inside the STM32 family blocks only.
#define USE_PERSISTENT_MSC_RTC

// SBUS2 telemetry slots (Futaba): plain serial, 8E2 on the hardware UARTs.
// common_pre.h grants it inside the STM32F7/H7 blocks only.
#define USE_TELEMETRY_SBUS2

#undef USE_TRANSPONDER
#undef USE_TIMER
#undef USE_RCC

// Assume on-board flash (see linker files)
#define CONFIG_IN_FLASH

// Pico flash writes are all aligned and in batches of pico-sdk's FLASH_PAGE_SIZE (256 bytes program granularity).
// Use a literal here (not pico-sdk's FLASH_PAGE_SIZE macro) since hardware/flash.h is not included at this point.
#define FLASH_CONFIG_STREAMER_BUFFER_SIZE   256

/* DMA Settings */
// DMA completion interrupts stay on core 0. Every DMA user here is part of
// the control path (gyro SPI, DShot, LED strip), and the shared SPI bus queue
// in bus_spi.c serialises spiSequence() against its completion handler with
// ATOMIC_BLOCK - BASEPRI masking, which only holds off interrupts on the core
// that sets it. Completing transfers on core 1 would let a transaction be
// queued on core 0 while core 1 consumes the link it is being appended to.
// Core 1's job is the host-paced, non-control work: USB and its transmit
// queue (see USE_MULTICORE above).
#define DMA_IRQ_CORE_NUM 0
#undef USE_DMA_SPEC // not yet required - possibly won't be used at all

#define USE_DSHOT
#undef USE_DSHOT_BITBANG
#define USE_DSHOT_TELEMETRY

// 0, 1 or 2 for pio0, pio1, pio2
// These can be predefined in config.h
// Four state machines (sm) per pio block
// Defaults
// pio0 -> dshot for motors 1,2,3,4
// pio1 -> PIOUART0, PIOUART1
// pio2 -> LED STRIP
#ifndef PIO_DSHOT_INDEX
#define PIO_DSHOT_INDEX    0
#endif

// PIO block hosting the soft-serial UARTs (SOFTSERIAL1/2, up to 4 state
// machines: 2 ports x TX+RX) - see drivers/serial_softserial_pico.c.
#ifndef PIO_UART_INDEX
#define PIO_UART_INDEX     1
#endif

#ifndef PIO_LEDSTRIP_INDEX
#define PIO_LEDSTRIP_INDEX 2
#endif

#ifdef REMOVE_MSP_DISPLAYPORT
#undef USE_MSP_DISPLAYPORT
#endif

// OSD framebuffer support (betaflight PICO/osd/*) intentionally not ported - dropped per project scope.
#undef USE_OSD
#undef USE_FRSKYOSD
#undef USE_MSP_DISPLAYPORT

// LED strip stays enabled (common_pre.h default): light_ws2811strip_pico.c
// was rewritten against wingflight's real contract - the shared
// one-word-per-bit ledStripDMABuffer stream is consumed directly by a PIO
// state machine shifting right with an autopull threshold of 1 (each DMA'd
// word yields its LSB as the wire bit, BIT_COMPARE_1=1/BIT_COMPARE_0=0), so
// the shared core loop needed no PICO branch at all.

// Not applicable to PICO. Receivers, telemetry, GPS rescue/nav and multi-gyro
// are platform independent and stay enabled (common_pre.h defaults) - they
// only need the generic serial/IO API.
#undef USE_RX_SPI                       // SPI receivers (CC2500, ELRS, SX1280): no PICO support
#undef USE_RX_CC2500
#undef USE_RX_EXPRESSLRS
#undef USE_RX_SX1280
#undef USE_PPM                          // PPM/PWM receiver input needs STM32 timer input capture
#undef USE_PWM
#undef USE_RX_PWM
#undef USE_RX_PPM

// USE_TELEMETRY_SMARTPORT stays ENABLED (common_pre.h default): FBUS/FPORT2
// telemetry (rx/fbus.c) is built entirely on it - without it the FBUS driver
// compiles out its downlink handling and never answers the receiver's polls.
// USE_BLACKBOX stays enabled (common_pre.h default) now that a real storage
// backend is in scope - see the SDCARD/FLASH block above.

// ESC 4-way / AM32/BLHeli forward-programming stays enabled (common_pre.h
// defaults + common_post.h's USE_SERIAL_4WAY_BLHELI_INTERFACE derivation):
// io/serial_4way*.c turned out to be written entirely against the generic
// IO API (IORead/IOHi/IOLo/IOConfigGPIO + micros() bit timing), all of
// which PICO now implements - only Bit_RESET (serial_4way.c) and motor-pin
// registration/function-restore (dshot_pico.c/pwm_motor_pico.c) needed
// PICO-specific handling.
// USE_SERIAL_PASSTHROUGH stays ENABLED (common_pre.h default). It was previously
// #undef'd here with no stated reason; cliSerialPassthrough() needs only the
// generic serial API (openSerialPort/serialSetBaudRate/serialPassthrough) plus
// IOGetByTag/IOConfigGPIO, all of which PICO implements - the same basis on which
// ESC 4-way programming is kept enabled above. Verified on RP2350 hardware: a
// GP0<->GP1 loopback through the passthrough echoes back byte-for-byte.
#undef USE_RANGEFINDER_HCSR04              // STM32_UNIFIED leaves these out too
#undef USE_VTX_RTC6705
#undef USE_VTX_RTC6705_SOFTSPI

#undef USE_CAMERA_CONTROL

#undef USE_RPM_LIMIT
