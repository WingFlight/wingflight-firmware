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

/*
 * Stubs for everything cli/cli.c links besides the command parser and the
 * parameter groups: motors, servos, mixer, receiver, scheduler, LED strip,
 * beeper, serial and EEPROM. The cliSet() tests don't reach any of them.
 */

#pragma once

extern "C" {
#include "build/version.h"
#include "config/config.h"
#include "drivers/buf_writer.h"
#include "drivers/system.h"
#include "drivers/timer.h"
#include "fc/core.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/logic_condition.h"
#include "flight/mixer.h"
#include "flight/servos.h"
#include "io/beeper.h"
#include "io/gps.h"
#include "io/ledstrip.h"
#include "io/serial.h"
#include "msp/msp_box.h"
#include "pg/servo_name.h"
#include "rx/rx.h"
#include "scheduler/scheduler.h"
#include "sensors/battery.h"

const char * const targetName = "UNITTEST";
const char * const buildDate = "Jan 01 2000";
const char * const buildTime = "00:00:00";
const char * const shortGitRevision = "unittest";
const char * armingDisableFlagNames[ARMING_DISABLE_FLAGS_COUNT];
const uint32_t baudRates[] = { 0, 9600, 19200, 38400, 57600, 115200, 230400, 250000, 400000 };
const char rcChannelLetters[] = "AERCT12345678";
uint8_t debugMode;
int32_t schedLoopStartCycles;
int32_t taskGuardCycles;

// Parameter group defaults that live in files not linked here
void pgResetFn_ledStripConfig(ledStripConfig_t *) {}
void pgResetFn_ledStripStatusModeConfig(ledStripStatusModeConfig_t *) {}
void pgResetFn_rxFailsafeChannelConfigs(rxFailsafeChannelConfig_t *) {}
void pgResetFn_serialConfig(serialConfig_t *) {}

timeMs_t millis(void) { return 0; }
void systemReset(int) {}

bool dampedLockChannelAvailable(int, uint8_t) { return true; }
void adjustmentRangeReset(int) {}
void analyzeModeActivationConditions(void) {}
bool isModeActivationConditionConfigured(const modeActivationCondition_t *, const modeActivationCondition_t *) { return false; }
void changeControlRateProfile(uint8_t) {}
void changePidProfile(uint8_t) {}
uint8_t getCurrentControlRateProfileIndex(void) { return 0; }
uint8_t getCurrentPidProfileIndex(void) { return 0; }

void beeper(beeperMode_e) {}
void beeperSilence(void) {}
beeperMode_e beeperModeForTableIndex(int) { return BEEPER_SILENCE; }
uint32_t beeperModeMaskForTableIndex(int) { return 0; }
const char *beeperNameForTableIndex(int) { return NULL; }
int beeperTableEntryCount(void) { return 0; }

void bufWriterAppend(bufWriter_t *, uint8_t) {}
void bufWriterFlush(bufWriter_t *) {}
void bufWriterInit(bufWriter_t *, uint8_t *, int, bufWrite_t, void *) {}

// A build with ARM and ANGLE only
static char armName[] = "ARM", angleName[] = "ANGLE";
static const box_t stubBoxes[] = { { armName, BOXARM, 0 }, { angleName, BOXANGLE, 1 } };
const box_t *findBoxByBoxId(boxId_e id)
{
    for (const box_t &box : stubBoxes) if (box.boxId == id) return &box;
    return NULL;
}
const box_t *findBoxByPermanentId(uint8_t id)
{
    for (const box_t &box : stubBoxes) if (box.permanentId == id) return &box;
    return NULL;
}

void generateLedConfig(ledConfig_t *, char *, size_t) {}
static bool parserArgWasNull;
static bool parserIndexWasNegative;
bool parseColor(int index, const char *config) { parserArgWasNull |= !config; parserIndexWasNegative |= index < 0; return false; }
bool parseLedStripConfig(int index, const char *config) { parserArgWasNull |= !config; parserIndexWasNegative |= index < 0; return false; }
bool setModeColor(ledModeIndex_e, int, int) { return false; }

armingDisableFlags_e getArmingDisableFlags(void) { return (armingDisableFlags_e)0; }
void setArmingDisabled(armingDisableFlags_e) {}

uint8_t getAverageCPULoadPercent(void) { return 0; }
timeDelta_t getTaskDeltaTimeUs(taskId_e) { return 0; }
void getTaskInfo(taskId_e, taskInfo_t *) {}
void getCheckFuncInfo(cfCheckFuncInfo_t *) {}
void schedulerResetCheckFunctionMaxExecutionTime(void) {}
void schedulerResetTaskMaxExecutionTime(taskId_e) {}

float getAverageRxRefreshRate(void) { return 0; }
uint getCurrentRxRefreshRate(void) { return 0; }
bool rxIsReceivingSignal(void) { return false; }
void parseRcChannels(const char *, struct rxConfig_s *) {}

uint8_t getBatteryCellCount(void) { return 0; }
const char *getBatteryStateString(void) { return ""; }
uint16_t getBatteryVoltage(void) { return 0; }

uint16_t getEEPROMConfigSize(void) { return 0; }
size_t getEEPROMStorageSize(void) { return 0; }
void writeEEPROM(void) {}
void writeUnmodifiedConfigToEEPROM(void) {}
void resetConfig(void) {}
mcuTypeId_e getMcuTypeId(void) { return (mcuTypeId_e)0; }
uint32_t stackHighMem(void) { return 0; }
uint32_t stackTotalSize(void) { return 0; }

uint8_t getMotorCount(void) { return 0; }
int16_t getMotorOutput(uint8_t) { return 0; }
int16_t getMotorOverride(uint8_t) { return 0; }
bool hasMotorOverride(uint8_t) { return false; }
void setMotorOverride(uint8_t, int16_t, timeDelta_t) {}
void resetMotorOverride(void) {}
uint8_t getServoCount(void) { return 0; }
uint16_t getServoOutput(uint8_t) { return 0; }
int16_t getServoOverride(uint8_t) { return 0; }
bool hasServoOverride(uint8_t) { return false; }
int16_t setServoOverride(uint8_t, int16_t) { return 0; }
float mixerGetOutput(uint8_t) { return 0; }
int16_t mixerGetOverride(uint8_t) { return 0; }
int16_t mixerSetOverride(uint8_t, int16_t) { return 0; }
void mixerUpdateMapping(void) {}

bool gpsEnablePassthrough(struct serialPort_s *) { return true; }
baudRate_e lookupBaudRateIndex(uint32_t) { return BAUD_AUTO; }
serialPortConfig_t *serialFindPortConfigurationMutable(serialPortIdentifier_e) { return NULL; }
bool serialIsPortAvailable(serialPortIdentifier_e) { return false; }
uint8_t serialRead(serialPort_t *) { return 0; }
uint32_t serialRxBytesWaiting(const serialPort_t *) { return 0; }
void serialWriteBufShim(void *, const uint8_t *, int) {}
void waitForSerialPortToFinishTransmitting(serialPort_t *) {}
ioTag_t timerioTagGetByUsage(timerUsageFlag_e, uint8_t) { return 0; }

// Wingflight-only callees of cli.c
uint8_t stateFlags;
uint8_t getCurrentTvProfileIndex(void) { return 0; }
void changeTvProfile(uint8_t) {}
bool logicConditionGetValue(int) { return false; }
void mixerCaptureRuleSign(uint8_t) {}
int servoTravelMax(uint8_t) { return 2000; }
int servoTravelMin(uint8_t) { return 1000; }

gpsData_t gpsData;
gpsSolutionData_t gpsSol;
uint32_t GPS_packetCount;
const struct serialPort_s *gpsGetPort(void) { return NULL; }
uint32_t gpsGetRxByteCount(void) { return 0; }
const char *gpsGetStateName(void) { return ""; }
bool gpsIsConfigured(void) { return false; }
bool gpsIsEnabled(void) { return false; }
bool gpsIsHealthy(void) { return false; }

const serialPortIdentifier_e serialPortIdentifiers[SERIAL_PORT_COUNT] = { SERIAL_PORT_NONE };
void closeSerialPort(serialPort_t *) {}
const serialPortConfig_t *findSerialPortConfig(serialPortFunction_e) { return NULL; }
serialPortUsage_t *findSerialPortUsageByIdentifier(serialPortIdentifier_e) { return NULL; }
serialPort_t *openSerialPort(serialPortIdentifier_e, serialPortFunction_e, serialReceiveCallbackPtr, void *, uint32_t, portMode_e, portOptions_e) { return NULL; }
const serialPortConfig_t *serialFindPortConfiguration(serialPortIdentifier_e) { return NULL; }
uint8_t serialGetPortDiagnostics(serialPortIdentifier_e, ioTag_t *, ioTag_t *, uint32_t *) { return 0; }
void serialSetBaudRate(serialPort_t *, uint32_t) {}
void delay(timeMs_t) {}
}
