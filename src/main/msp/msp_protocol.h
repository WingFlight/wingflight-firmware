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

/**
 * MSP Guidelines, emphasis is used to clarify.
 *
 * The API version MUST BE incremented when any MSP command is added, deleted, or changed.
 *
 * If you fork the FC source code and release your own version, you MUST change the Flight Controller Identifier.
 *
 * NEVER release a modified copy of this code that shares the same Flight controller IDENT and API version
 * if the API doesn't match EXACTLY.
 *
 * Consumers of the API (API clients) SHOULD first attempt to get a response from the MSP_API_VERSION command.
 * If no response is obtained then client MAY try the legacy MSP_IDENT command.
 *
 * API consumers should ALWAYS handle communication failures gracefully and attempt to continue
 * without the information if possible. Clients MAY log/display a suitable message.
 *
 * API clients should NOT attempt any communication if they can't handle the returned API MAJOR VERSION.
 *
 * API clients SHOULD attempt communication if the API MINOR VERSION has increased from the time
 * the API client was written and handle command failures gracefully.  Clients MAY disable
 * functionality that depends on the commands while still leaving other functionality intact.
 * that the newer API version may cause problems before using API commands that change FC state.
 *
 * It is for this reason that each MSP command should be specific as possible, such that changes
 * to commands break as little functionality as possible.
 *
 * API client authors MAY use a compatibility matrix/table when determining if they can support
 * a given command from a given flight controller at a given api version level.
 *
 * Developers MUST NOT create new MSP commands that do more than one thing.
 *
 * Failure to follow these guidelines will likely invoke the wrath of developers trying to write tools
 * that use the API and the users of those tools.
 */

#pragma once

#define MSP_PROTOCOL_VERSION                 0

#define API_VERSION_MAJOR                    22
#define API_VERSION_MINOR                    17
#define API_VERSION_LENGTH                   2

#define FLIGHT_CONTROLLER_IDENTIFIER_LENGTH  4
#define BOARD_IDENTIFIER_LENGTH              4
#define BOARD_HARDWARE_REVISION_LENGTH       2

/*
 * MSP Command IDs
 */

#define MSP_API_VERSION                      1
#define MSP_FC_VARIANT                       2
#define MSP_FC_VERSION                       3
#define MSP_BOARD_INFO                       4
#define MSP_BUILD_INFO                       5

#define MSP_NAME                             10
#define MSP_SET_NAME                         11
#define MSP_PILOT_CONFIG                     12
#define MSP_SET_PILOT_CONFIG                 13
#define MSP_FLIGHT_STATS                     14
#define MSP_SET_FLIGHT_STATS                 15

#define MSP_BATTERY_CONFIG                   32
#define MSP_SET_BATTERY_CONFIG               33
#define MSP_MODE_RANGES                      34
#define MSP_SET_MODE_RANGE                   35
#define MSP_FEATURE_CONFIG                   36
#define MSP_SET_FEATURE_CONFIG               37
#define MSP_BOARD_ALIGNMENT_CONFIG           38
#define MSP_SET_BOARD_ALIGNMENT_CONFIG       39
#define MSP_CURRENT_METER_CONFIG             40
#define MSP_SET_CURRENT_METER_CONFIG         41
#define MSP_MIXER_CONFIG                     42
#define MSP_SET_MIXER_CONFIG                 43
#define MSP_RX_CONFIG                        44
#define MSP_SET_RX_CONFIG                    45
#define MSP_LED_COLORS                       46
#define MSP_SET_LED_COLORS                   47
#define MSP_LED_STRIP_CONFIG                 48
#define MSP_SET_LED_STRIP_CONFIG             49
#define MSP_RSSI_CONFIG                      50
#define MSP_SET_RSSI_CONFIG                  51
#define MSP_ADJUSTMENT_RANGES                52
#define MSP_SET_ADJUSTMENT_RANGE             53
#define MSP_SERIAL_CONFIG                    54
#define MSP_SET_SERIAL_CONFIG                55
#define MSP_VOLTAGE_METER_CONFIG             56
#define MSP_SET_VOLTAGE_METER_CONFIG         57
// #define MSP_SONAR_ALTITUDE                   58
#define MSP_DEBUG_CONFIG                     59
#define MSP_SET_DEBUG_CONFIG                 60
#define MSP_ARMING_CONFIG                    61
#define MSP_SET_ARMING_CONFIG                62
#define MSP_RX_MAP                           64
#define MSP_SET_RX_MAP                       65
#define MSP_RC_CONFIG                        66
#define MSP_SET_RC_CONFIG                    67

#define MSP_REBOOT                           68

#define MSP_DATAFLASH_SUMMARY                70
#define MSP_DATAFLASH_READ                   71
#define MSP_DATAFLASH_ERASE                  72
#define MSP_TELEMETRY_CONFIG                 73
#define MSP_SET_TELEMETRY_CONFIG             74
#define MSP_FAILSAFE_CONFIG                  75
#define MSP_SET_FAILSAFE_CONFIG              76
#define MSP_RXFAIL_CONFIG                    77
#define MSP_SET_RXFAIL_CONFIG                78
#define MSP_SDCARD_SUMMARY                   79
#define MSP_BLACKBOX_CONFIG                  80
#define MSP_SET_BLACKBOX_CONFIG              81
#define MSP_TRANSPONDER_CONFIG               82
#define MSP_SET_TRANSPONDER_CONFIG           83
// 84-87 reserved (OSD removed, no longer implemented) -- do not reuse
// #define MSP_OSD_CONFIG                     84
// #define MSP_SET_OSD_CONFIG                 85
// #define MSP_OSD_CHAR_READ                  86
// #define MSP_OSD_CHAR_WRITE                 87
// #define MSP_VTX_CONFIG                       88
// #define MSP_SET_VTX_CONFIG                   89
#define MSP_ADVANCED_CONFIG                  90
#define MSP_SET_ADVANCED_CONFIG              91
#define MSP_FILTER_CONFIG                    92
#define MSP_SET_FILTER_CONFIG                93
#define MSP_PID_PROFILE                      94
#define MSP_SET_PID_PROFILE                  95
#define MSP_SENSOR_CONFIG                    96
#define MSP_SET_SENSOR_CONFIG                97
// #define MSP_CAMERA_CONTROL                   98
#define MSP_SET_ARMING_DISABLED              99

#define MSP_STATUS                           101
#define MSP_RAW_IMU                          102
#define MSP_SERVO                            103
#define MSP_MOTOR                            104
#define MSP_RC                               105
#define MSP_RAW_GPS                          106
#define MSP_COMP_GPS                         107
#define MSP_ATTITUDE                         108
#define MSP_ALTITUDE                         109
#define MSP_ANALOG                           110
#define MSP_RC_TUNING                        111
#define MSP_PID_TUNING                       112
#define MSP_RC_COMMAND                       113
#define MSP_RX_CHANNELS                      114
#define MSP_SETPOINT                         115

#define MSP_BOXNAMES                         116

#define MSP_BOXIDS                           119
#define MSP_SERVO_CONFIGURATIONS             120
#define MSP_NAV_STATUS                       121
#define MSP_NAV_CONFIG                       122
#define MSP_ESC_SENSOR_CONFIG                123
#define MSP_SET_SERVO_CONFIG                 124
#define MSP_GET_SERVO_CONFIG                 125

#define MSP_SENSOR_ALIGNMENT                 126
#define MSP_LED_STRIP_MODECOLOR              127
#define MSP_VOLTAGE_METERS                   128
#define MSP_CURRENT_METERS                   129
#define MSP_BATTERY_STATE                    130
#define MSP_MOTOR_CONFIG                     131
#define MSP_GPS_CONFIG                       132

#define MSP_GPS_RESCUE                       135
#define MSP_GPS_RESCUE_PIDS                  136
// #define MSP_VTXTABLE_BAND                    137
// #define MSP_VTXTABLE_POWERLEVEL              138
#define MSP_MOTOR_TELEMETRY                  139

// 142, 143 reserved (heli governor removed, do not reuse)
#define MSP_RPM_FILTER                       144
#define MSP_SET_RPM_FILTER                   145
// 146, 147 reserved (heli rescue removed, do not reuse)
// 148, 149 reserved (heli governor removed, do not reuse)
#define MSP_LED_STRIP_SETTINGS               150
#define MSP_SET_LED_STRIP_SETTINGS           151
// 152, 153 reserved (bus-servo source config removed, do not reuse)
#define MSP_RPM_FILTER_V2                    154
#define MSP_SET_RPM_FILTER_V2                155
#define MSP_GET_ADJUSTMENT_RANGE             156
// 157 reserved (bus-servo source config removed, do not reuse)


#define MSP_EXPERIMENTAL                     158
#define MSP_SET_EXPERIMENTAL                 159

#define MSP_UID                              160

// XACT FBUS servo programming (experimental, requires USE_FBUS_MASTER)
#define MSP_SET_XACT_SCAN                    161
#define MSP_XACT_PARAMS                      162
#define MSP_SET_XACT_PARAMS                  163

#define MSP_GPSSVINFO                        164
// XACT FBUS servo programming, continued (experimental, requires USE_FBUS_MASTER)
#define MSP_XACT_SERVO_LIST                  165
#define MSP_GPSSTATISTICS                    166
#define MSP_GET_ADJUSTMENT_FUNCTION_IDS      167
#define MSP_FREQ_SENSOR_STATUS               168  // Edge counts and pin levels of the RPM (frequency) sensor inputs

#define MSP_MIXER_INPUTS                     170
#define MSP_SET_MIXER_INPUT                  171
#define MSP_MIXER_RULES                      172
#define MSP_SET_MIXER_RULE                   173
#define MSP_GET_MIXER_INPUT                  174
#define MSP_BATTERY_PROFILE                  175
#define MSP_SET_BATTERY_PROFILE              176
#define MSP_MIXER_CURVES                     177
#define MSP_SET_MIXER_CURVE                  178

// 180-181 reserved (OSD removed, already unimplemented) -- do not reuse
// #define MSP_OSD_VIDEO_CONFIG               180
// #define MSP_SET_OSD_VIDEO_CONFIG           181
#define MSP_DISPLAYPORT                      182
#define MSP_COPY_PROFILE                     183
#define MSP_BEEPER_CONFIG                    184
#define MSP_SET_BEEPER_CONFIG                185
#define MSP_SET_TX_INFO                      186
#define MSP_TX_INFO                          187

#define MSP_GAIN_CURVES                      188
#define MSP_SET_GAIN_CURVE                   189

#define MSP_MIXER_OVERRIDE                   190
#define MSP_SET_MIXER_OVERRIDE               191
#define MSP_SERVO_OVERRIDE                   192
#define MSP_SET_SERVO_OVERRIDE               193
#define MSP_MOTOR_OVERRIDE                   194
#define MSP_SET_MOTOR_OVERRIDE               195
#define MSP_SET_SERVO_OVERRIDE_ALL           196
#define MSP_LOGIC_CONDITIONS                 197
#define MSP_SET_LOGIC_CONDITION              198
#define MSP_LOGIC_CONDITIONS_STATUS          199

#define MSP_SET_RAW_RC                       200
#define MSP_SET_RAW_GPS                      201
#define MSP_SET_PID_TUNING                   202
#define MSP_SET_RC_TUNING                    204
#define MSP_ACC_CALIBRATION                  205
#define MSP_MAG_CALIBRATION                  206
#define MSP_RESET_CONF                       208

#define MSP_SELECT_SETTING                   210
#define MSP_SET_HEADING                      211
#define MSP_SET_SERVO_CONFIGURATION          212
#define MSP_SET_SERVO_CENTER                 213

#define MSP_SET_MOTOR                        214
#define MSP_SET_NAV_CONFIG                   215
#define MSP_SET_ESC_SENSOR_CONFIG            216

#define MSP_ESC_PARAMETERS                   217
#define MSP_SET_ESC_PARAMETERS               218

#define MSP_SET_RESET_CURR_PID               219
#define MSP_SET_SENSOR_ALIGNMENT             220
#define MSP_SET_LED_STRIP_MODECOLOR          221
#define MSP_SET_MOTOR_CONFIG                 222
#define MSP_SET_GPS_CONFIG                   223
#define MSP_SET_GPS_RESCUE                   225
#define MSP_SET_GPS_RESCUE_PIDS              226
// #define MSP_SET_VTXTABLE_BAND                227
// #define MSP_SET_VTXTABLE_POWERLEVEL          228

#define MSP_MULTIPLE_MSP                     230
// Reserved (removed: per-servo balance curves) -- do not reuse.
// #define MSP_SERVO_CURVES                  231
// #define MSP_SET_SERVO_CURVE               232
// Reserved (removed: servo trims were replaced by the in-flight TRIM CAPTURE take-over) -- do not reuse.
// #define MSP_SERVO_TRIM                    233
#define MSP_MODE_RANGES_EXTRA                238
#define MSP_ACC_TRIM                         240
#define MSP_SET_ACC_TRIM                     239

#define MSP_SET_4WIF_ESC_FWD_PROG            244

#define MSP_SET_PASSTHROUGH                  245
#define MSP_SET_RTC                          246
#define MSP_RTC                              247
#define MSP_SET_BOARD_INFO                   248
#define MSP_SET_SIGNATURE                    249

#define MSP_EEPROM_WRITE                     250
#define MSP_RESERVE_1                        251
#define MSP_RESERVE_2                        252
#define MSP_DEBUGMSG                         253
#define MSP_DEBUG                            254

#define MSP2_WING_BOARD_AUTO_ALIGN           0x5F00
#define MSP2_WING_GOVERNOR_CONFIG            0x5F01
#define MSP2_WING_SET_GOVERNOR_CONFIG        0x5F02
#define MSP2_WING_BOARD_MOUNT_TRIM           0x5F03
#define MSP2_WING_SET_BOARD_MOUNT_TRIM       0x5F04
#define MSP2_WING_BOARD_MOUNT_TRIM_AUTO      0x5F05
#define MSP2_WING_EFFECTIVE_PID_GAINS        0x5F06
#define MSP2_WING_FBUS_SENSORS               0x5F07
#define MSP2_WING_CLEAR_FBUS_SENSORS         0x5F08
#define MSP2_WING_FBUS_MASTER_CONFIG         0x5F09
#define MSP2_WING_SET_FBUS_MASTER_CONFIG     0x5F0A
#define MSP2_WING_TV_PID_CONFIG              0x5F0B
#define MSP2_WING_SET_TV_PID_CONFIG          0x5F0C
#define MSP2_WING_RX_INPUT_BACKUP_STATUS     0x5F0D
#define MSP2_WING_RX_INPUT_BACKUP_CONFIG     0x5F0E
#define MSP2_WING_SET_RX_INPUT_BACKUP_CONFIG 0x5F0F
#define MSP2_WING_SELECT_TV_PROFILE          0x5F10
#define MSP2_WING_COPY_TV_PID_PROFILE        0x5F11
#define MSP2_WING_RX_SERIAL_TRIAL             0x5F12
#define MSP2_WING_RX_INPUT_BACKUP_TRIAL       0x5F13
// 0x5F14, not 0x5F12/0x5F13 - see MSP2_WING_RX_SERIAL_TRIAL/
// MSP2_WING_RX_INPUT_BACKUP_TRIAL above, which claimed those two from master
// independently on a sibling branch.
#define MSP2_WING_ESC_SENSOR_TRIAL            0x5F14
// 0x5F15: CRSF Sensors link diagnostics (0x5F10-0x5F14 are taken by the entries above).
#define MSP2_WING_CRSF_SENSORS_STATUS         0x5F15
// gpsNavConfig_t (PG_GPS_NAV) had no MSP command at all before this -- CLI-only
// (nav_rth_altitude, nav_loiter_radius, nav_max_bank_angle, nav_max_pitch_angle,
// nav_min_sats, nav_bearing_kp, nav_altitude_kp, nav_loiter_direction).
#define MSP2_WING_GPS_NAV_CONFIG              0x5F16
#define MSP2_WING_SET_GPS_NAV_CONFIG          0x5F17
// In-flight rate-loop statistics (flight/tune_advisor.c) and their reset.
#define MSP2_WING_TUNE_ADVISOR                0x5F18
#define MSP2_WING_TUNE_ADVISOR_CLEAR          0x5F19
// Setup state, optionally with modes forced, held by a setup tool (fc/rc_modes.c). RAM only:
// it lapses unless refreshed, blocks arming and can never be saved to EEPROM.
#define MSP2_WING_MODE_OVERRIDE               0x5F1A
#define MSP2_WING_SET_MODE_OVERRIDE           0x5F1B
// Holds a PWM servo at mid + offset, ignoring its travel limits, so a setup tool can find
// the mechanical end stops without widening the stored limits (flight/servos.c).
#define MSP2_WING_SET_SERVO_PROBE             0x5F1C
// Reserved (removed: servo trims were replaced by the in-flight TRIM CAPTURE take-over) -- do not reuse.
// #define MSP2_WING_SET_SERVO_TRIM           0x5F1D
// FBUS mux FPGA (STM32F7X2M builds only): channel modes, the FPGA's state and which UART
// it uses. 0x5F1E-0x5F21 are taken by the FBUS OTA commands on a sibling branch.
#define MSP2_WING_FBUS_MUX_CONFIG             0x5F22
#define MSP2_WING_SET_FBUS_MUX_CONFIG         0x5F23
// Applies FBUS mux channel modes at once without saving them (RAM only, lapses unless
// refreshed, blocks arming), e.g. FBUS on one output at a time to program XACT servos.
#define MSP2_WING_SET_FBUS_MUX_OVERRIDE       0x5F24
// Live thrust-vector loop gains (flight/tv_pid.c), laid out like MSP2_WING_EFFECTIVE_PID_GAINS'
// axes but without its throttle/speed attenuation, which the TV loop never applies.
// 0x5F26, not 0x5F25: that one is taken by parameter work on an open branch.
#define MSP2_WING_TV_EFFECTIVE_PID_GAINS      0x5F26
// Per PWM servo: the rate (Hz) it really runs at and the first servo on its hardware
// timer. Servos on one timer run at the lowest rate set among them (flight/servos.c).
#define MSP2_WING_SERVO_TIMING                0x5F27
// Latest decoded FBUS/S.Port sensor values (drivers/fbus_sensor.c), one block per sensor
// type, for the configurator's sensors page. 0x5F28-0x5F32 are taken on open branches.
#define MSP2_WING_FBUS_SENSORS_STATUS         0x5F33
// Serial port and GPS diagnostics (like CLI serialdebug): per port pins, functions, open
// state and baud, then GPS status and the last bytes received on the GPS port.
#define MSP2_WING_SERIAL_STATUS               0x5F34
// SRXL2 ESC bus settings (pg/srxl2_esc.h): throttle rate, telemetry poll interval and
// the channel carrying motor 2 (0 = single motor). CLI srxl2esc_* settings.
#define MSP2_WING_SRXL2_ESC_CONFIG            0x5F35
#define MSP2_WING_SET_SRXL2_ESC_CONFIG        0x5F36
// F.Bus master wiring trial: finds the pin swap and polarity on which a device
// answers. Request: U8 action (0 poll, 1 start, 2 stop), optional. Reply: U8
// state, U8 combo index, U8 combo count, U8 pinSwap, U8 inverted, U16 valid
// frames on this wiring, U8 port open.
#define MSP2_WING_FBUS_MASTER_TRIAL           0x5F37
// Servo names (pg/servo_name.h), labels only. 0x5F38-0x5F39 are taken on an open branch.
// MSP2_WING_SERVO_NAMES reply: U8 servo count, U8 name length N, then per servo N bytes,
// zero-padded. MSP2_WING_SET_SERVO_NAME request: U8 servo (0-based), then the name, up to
// N printable ASCII bytes (none clears it).
#define MSP2_WING_SERVO_NAMES                 0x5F3A
#define MSP2_WING_SET_SERVO_NAME              0x5F3B
// FBUS sniffer (drivers/fbus_sniffer.h): the frames passing between the radio and the
// devices on the FBUS master line, for debugging. Only in builds with USE_FBUS_SNIFFER. Request: U8 flags, optional (bit 0
// capture on, bit 1 also telemetry data frames and polls); none only reads. A request with
// bit 0 clear stops the capture and empties it, and the capture stops by itself when no
// request has had bit 0 set for 5 s. Reply: U8 payload version (1), U8 flags of the
// running capture (0 when off), U32 time (ms), U16 frames dropped since the last reply,
// U8 frames left to read, U8 frame count, then per frame, oldest first: U32 time (ms),
// U8 direction (0 from radio, 1 to device, 2 from device, 3 to radio; bit 7 set on a
// request from the radio that was not passed on), U8 physical ID, U8 frame ID, U16 App ID,
// U32 data. Frames in a reply are removed from the capture.
#define MSP2_WING_FBUS_SNIFFER                0x5F3C
// CRSF sniffer (drivers/crsf_sniffer.h): the frames the CRSF sensors port receives, for
// debugging. Only in builds with USE_CRSF_SNIFFER. Request: U8 flags, optional (bit 0
// capture on, bit 1 also frames with a bad CRC), U8 frame type, optional (0: every type);
// none only reads. A request with bit 0 clear stops the capture and empties it, and the
// capture stops by itself when no request has had bit 0 set for 5 s. Reply: U8 payload
// version (1), U8 flags of the running capture (0 when off), U32 time (ms), U16 frames
// dropped since the last reply, U8 frames left to read, U8 frame count, then per frame,
// oldest first: U32 time (ms), U8 flags (bit 0 CRC ok, bit 1 decoded, bit 2 skipped: lost
// because the decoder had not taken the previous frame), U8 length, then the frame from
// its address byte to its CRC. Frames in a reply are removed from the capture.
#define MSP2_WING_CRSF_SNIFFER                0x5F3D
// DAMPED base mode and throws (flight/pid.c, throwConfig_t, pidAxisConfig_t).
// Reply: U8 payload version (5), U8 x3 throw (%) of the current rate profile,
// U8 x3 gyro_authority (%) and U8 x3 iterm_stick_limit (%) of the current PID profile, then
// U8 0 (read only, was the RATE status), then of the current PID profile, from version 5 the DAMPED
// lock (dampedLockConfig_t): U8 strength, leak time, deadband, relax time, then, if the reply has it,
// U8 0 (was rate_mode, the axes the removed RATE switch applied to). The throws share the axis expo
// (MSP_RC_TUNING). Then, if the reply has it, U16 x3 damped_stick_rate (deg/s, 0 = off) of the PID
// profile. Set: the same settings without the version byte and status, 20 bytes, or 14 without
// damped_stick_rate, or 13 without the rate_mode byte, or 9 without the lock too; what is left out
// keeps its value and the rate_mode byte is ignored.
#define MSP2_WING_BASE_MODE_CONFIG            0x5F3E
#define MSP2_WING_SET_BASE_MODE_CONFIG        0x5F3F
// Trim Capture (flight/trim_capture.c). Read: U8 payload version (2), U8 state, U8 flags (bit 0
// ground save being reported, bit 1 in-flight capture in use), S16 x3 saved trim, S16 x3 trim in
// use (us from rc_center), U8 reason the last request was refused or ended without a trim
// (trimCaptureReason_e, from version 2). Set: U8 action, 1 ground save (disarmed, sticks still 1 s), 2 clear
// the saved trim. Both actions are refused (error) while armed.
#define MSP2_WING_TRIM_CAPTURE                0x5F40
#define MSP2_WING_SET_TRIM_CAPTURE            0x5F41

// Bidirectional (4D) throttle and reverse flight (pg/reverse_flight.h), and its live state
#define MSP2_WING_REVERSE_FLIGHT_CONFIG       0x5F42
#define MSP2_WING_SET_REVERSE_FLIGHT_CONFIG   0x5F43
#define MSP2_WING_REVERSE_FLIGHT_STATUS       0x5F44
#define MSP_V2_FRAME                         255
