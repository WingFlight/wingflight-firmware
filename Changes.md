# Changes in Rotorflight Firmware

This file is collecting the changes in the firmware that are affecting
the APIs or flight performance.

## SRXL2 ESC handshake

The handshake with an SRXL2 (Spektrum Smart) ESC no longer fails depending on
when the ESC starts, which left the motor without throttle until the next
restart. The FC polls only the ESC, and keeps polling after boot until it
replies. CLI `srxl2esc` shows whether the handshake is complete.

**An ESC powered up after the FC is now detected, and gets the current throttle
as soon as the handshake is done, also while armed.**

No MSP or settings change. See `srxl2escProcessHandshake()` in
`src/main/drivers/srxl2_esc.c`. Ported from Rotorflight (rotorflight-firmware
#668, #669).

## Servo balance curves removed

**A servo that had a balance curve moves without it after updating.** The
per-servo curve that added a small offset (up to about 10%) to one servo's
output is gone. Models that never set one fly exactly as before. If two servos
share a surface and relied on a curve, check them for binding on the bench
before flying, and match them with the linkage and with center, min/max and
scale.

Mixer curves and gain curves are not affected.

- MSP: `MSP_SERVO_CURVES` (231) and `MSP_SET_SERVO_CURVE` (232) are removed and
  answered as unknown commands. The IDs stay reserved.
- `PG_SERVO_CURVES` (1017) is removed and stays reserved; stored curves are
  ignored. No other setting resets. There was no CLI setting for the curves, so
  old `diff`/`dump` files are not affected.

See `servoUpdate()` in `src/main/flight/servos.c`.

## Trim Capture restored

**A captured radio trim no longer reads as stick demand in the stabilised
modes.** Trim Capture is back after its removal with RATE. In ANGLE, ATT HOLD,
LOITER, RTH and the other stabilised modes the control law subtracts the
captured channel offset (`getRcControlDeflection()`), so a radio trim is not
read as a stick command; the surfaces still get the radio's raw channel
values, and the trim offset is added back outside the PID gains
(`getTrimSurfaceOffset()`). MANUAL applies the trim through the throw with the
stick, and PASSTHROUGH is unchanged. During failsafe pilot demand is forced to
zero while the trim surface offset stays applied.

RATE itself stays removed (box 66, mode bit 15 reserved). Trim Capture reuses
its previous IDs: box permanent ID 60 (`TRIM CAPTURE`), mode bit 11,
`PG_TRIM_CAPTURE_CONFIG` (1031, version 1 so a trim saved by the old firmware
resets), `MSP2_WING_TRIM_CAPTURE`/`MSP2_WING_SET_TRIM_CAPTURE` (0x5F40/0x5F41,
payload version 2), System Status bits 22-23 and 29, CLI
`trim_capture_roll`, `trim_capture_pitch`, `trim_capture_yaw`, and the CRSF
`TRIM CAPTURE` text message.

- **Over-limit capture is refused visibly.** A capture beyond 0.30 of full
  stick travel now reports `REFUSED` (3) with reason `TOO_FAR` (2) for 3 s
  (it used to end at `IDLE`), keeps the previous or saved trim, and writes
  nothing to EEPROM. System Status bit 30 (`TELEM_STATUS_TRIM_OVER_LIMIT`) is
  set while that refusal is reported.
- **Rotation gate.** A capture in progress ends with reason `MOVING` (13) if
  any gyro axis is rotating faster than 20 deg/s. New reason values are
  appended after `REVERSE` (12).
- **DAMPED lock continuity.** Removing the trim from the stick deflection
  restores the DAMPED lock's stick authority on that axis; the lock fades
  authority over 0.3 s across a trim change (`trimCaptureGetRevision()` in
  `flight/damped_lock.c`) instead of stepping the correction.

See `flight/trim_capture.c`, `fc/rc.c`, `flight/setpoint.c`, `flight/pid.c`,
`flight/damped_lock.c`, `pg/trim_capture.c`, `msp/msp.c` and
`telemetry/status.c`.

## DAMPED lock is on by default, at 50%

**After updating, every model flies with the DAMPED lock at 50%, whatever was
saved before.** `damped_lock` now defaults to 50 instead of 0 (off), the same as
a lock knob at centre: up to about 1% of surface travel. Set it to 0 for plain
DAMPED. A mapped lock knob still replaces the saved strength.

`PG_DAMPED_LOCK_CONFIG` goes to version 1, so `damped_lock`,
`damped_lock_leak_time`, `damped_lock_deadband` and `damped_lock_relax_time` go
back to their defaults in all PID profiles. A strength saved on older firmware
meant a different amount of lock. Restoring an old CLI `diff` brings the old
numbers back: check them. See `src/main/pg/pid.c`.

## Tune Advisor measures DAMPED

The Tune Advisor statistics (`flight/tune_advisor.c`) are rebuilt for DAMPED.
Per axis the flight controller now measures:

- **Wobble**: a regular 2-12 Hz swing while the stick is held still, by
  throttle. The gain is too high.
- **Stops**: the bounce-back after a stick release, and how often the gyro
  reached its `gyro_authority` cap doing it.
- **Turn**: how fast the model turns for the stick, and how much of the stick's
  travel the gyro takes away in a turn. This gives the value for
  `damped_stick_rate`.

Only armed, airborne DAMPED flight counts, not ANGLE, ATT HOLD, TRAINER, the GPS
modes, failsafe, MANUAL, PASSTHROUGH, reversed (4D) flight or `pid_mode` 0. The
flight controller changes no setting itself.

**MSP.** `0x5F18` replies with payload version 3 (41 bytes); versions 1 and 2
described RATE. Radio scripts from before this do not read it. `0x5F19` (clear)
is unchanged.

## RATE mode and Trim Capture removed

**Before updating: a model flown in RATE flies DAMPED afterwards.** The RATE
switch does nothing any more. The stick moves the surfaces through the throw
and the gyro only damps; nothing holds the attitude unless the DAMPED lock is
on (`damped_lock`) or ATT HOLD is used. Set the throws before
the first flight: they, not the Rate setting, decide the control travel.

**A trim saved with Trim Capture is no longer applied.** ANGLE, ATT HOLD and
the thrust vector loop read an offset radio trim as stick input again. Trim the
model mechanically and centre the radio trims. Don't widen the stick deadbands
instead: they would also remove the trim in DAMPED and MANUAL.

- DAMPED is the only base mode. The rate loop (P/I/D/F/B on a rate command)
  still runs on roll and pitch under ANGLE, failsafe, GPS rescue, LOITER and
  RTH, and P and I in ATT HOLD and TRAINER as before. The Rate setting still
  caps the ANGLE rate and scales the stick for the thrust vector loop. F, B and
  `setpoint_boost_gain` on yaw have no effect now.
- **Prop hang** relax in DAMPED lets go of the lock on roll. There is no I to
  bleed; its I handling acts only while it fades out into a mode with I.
- **Tune Advisor** measured RATE only. It now measures DAMPED, see below.
- **Modes.** Boxes 60 (TRIM CAPTURE) and 66 (RATE) are no longer offered.
  Leftover assignments, and conditions linked to them, are cleared on load. The
  IDs, mode bits 11 and 15 and parameter group 1031 stay reserved.
- **MSP.** `0x5F40` and `0x5F41` (Trim Capture) are removed and answer with an
  error. `MSP2_WING_BASE_MODE_CONFIG` keeps payload version 5 and its length:
  the status and `rate_mode` bytes are 0, and the set message ignores
  `rate_mode`.
- **CLI.** `roll_rate_mode`, `pitch_rate_mode`, `yaw_rate_mode` and
  `trim_capture_roll`, `_pitch`, `_yaw` are removed. Delete these lines, and the
  `aux` lines of boxes 60 and 66, from an older backup before restoring it. An
  `aux` line that names a mode the firmware doesn't have, or is linked to one,
  now clears its slot and reports an error. It used to leave the slot on ARM,
  with that line's switch and range. `MSP_SET_MODE_RANGE` refuses a condition
  linked to such a mode.
- **Telemetry and logs.** System Status bits 22-23 and 29 are always 0. The
  CRSF texts `RATE` and `TRIM CAPTURE` and the Blackbox header `rate_mode` are
  gone.
- No other stored setting is reset.

See `flight/pid.c`, `flight/setpoint.c`, `config/config.c`.

## DAMPED lock strength

100% now gives the previous 20% correction, capped at 2.1% of surface
travel. Continuous adjustment 126 sets strength directly from 0 to 100%
across profiles. Removing it restores the active profile's saved strength.
Stored values are unchanged. See `src/main/flight/damped_lock.c`.

## Bidirectional (4D) Throttle and Reverse Flight

`throttle_mode = BIDIRECTIONAL` puts zero thrust at mid stick, forward above and
reverse below, for airframes with a reversible motor, usually on a tilting
(thrust vector) mount (`fc/rc.c`, `flight/reverse_flight.c`). `NORMAL`, the
default, leaves every existing setup unchanged.

| Setting | Default | |
|---|---|---|
| `throttle_mode` | `NORMAL` | `BIDIRECTIONAL` for 4D |
| `throttle_deadband` | 40 us | motor stopped this far each side of mid stick |
| `throttle_reverse_hysteresis` | 50 % | of the deadband, past which the direction flips |
| `throttle_reverse_limit` | 100 % | largest reverse thrust |
| `reverse_motor_time` | 80 ms | lag of the ESC, motor and prop reversing |
| `reverse_time_constant` | 400 ms | lag of the aircraft's speed |
| `reverse_fade` | 15 % | thrust or speed over which a gyro correction fades in |
| `reverse_motor_dwell` | 0 ms | rest at zero before the motor may reverse |
| `reverse_roll_gyro`, `_pitch_`, `_yaw_` | `MOTION` | when that axis reverses, see below |
| `reverse_roll_stick`, `_pitch_`, `_yaw_` | `OFF` | `ON`: the stick reverses with the gyro |
| `reverse_vario_crossover` | 3.0 m/s | nose-first speed where the surfaces flip in a vertical line, 0 = off |
| `reverse_vario_fade` | 1.5 m/s | fade either side of it |
| `esc_neutral` | 0 | pulse for zero thrust (us), 0 = middle of `min_throttle`..`max_throttle` |

- **The stick does not reverse; the gyro does.** The sticks move every surface
  and the gimbal the same way in both directions and keep their throw through a
  reversal. Only the gyro's correction reverses, and fades out while it could
  have the wrong sign. `reverse_*_stick ON` reverses the stick on that axis too.
- **When it reverses.** The thrust vector loop follows the estimated real thrust.
  A surface with `MOTION` follows the estimated direction of flight: its gyro is
  off from the thrust reversal until the aircraft flies the other way. `THRUST`
  is for an actuator that follows the thrust (in the prop wash, or a rudder
  linked to the gimbal; drive that servo from the surface's stabilized input
  only), `NONE` for one that never reverses (differential thrust). In a vertical
  line without prop wash the vario decides instead of the estimate. A surface's
  gyro never reverses while the throttle has not been below neutral.
- **Base modes.** In DAMPED the stick flies the throw in both directions.
  MANUAL is the same
  stick travel without the gyro, and with 4D it also drives the gimbal from the
  stick (with THRUST VECTOR on; the TV loop's feedforward at the full-stick rate,
  at least 30 % travel). PASSTHROUGH is unchanged.
- **DAMPED lock.** Its correction reverses and fades with the gyro's.
- **Prop hang** relax also detects the tail-up hang on reverse thrust.
- **Motors.** A bidirectional motor's mixer output stays on the side of the
  throttle and is zero while the throttle is, whatever differential thrust adds.
- **Arming and safety.** Arming needs the throttle inside the deadband, every
  motor on `motor_control_mode = BIDIR`, and an ARM switch: the sticks never arm
  or disarm in this mode. Without an ARM mode range arming is refused with
  `NO_ARM_SWITCH` (arming disable flag bit 14, the never-set `CMS_MENU` until
  now). Failsafe is zero thrust; GPS rescue falls back to landing; RTH and LOITER
  do not engage. No auto-disarm in the deadband once airborne.
- `rcCommand[THROTTLE]` and the throttle mixer inputs are signed in this mode;
  `getThrottle()` stays the magnitude 0..1.

**Bidirectional PWM/OneShot output, any throttle mode:** zero is now `esc_neutral`
or the middle of `min_throttle`..`max_throttle`, not `min_command`, which a 3D ESC
reads as full reverse. DShot is not affected. In SITL a bidirectional motor's
`motor_speed` is the signed command -1..1, as `target.h` documents.

New parameter group `PG_REVERSE_FLIGHT_CONFIG` (1026). Its version starts at 3:
1 and 2 were used by test builds.

MSP, payload version 1 each:

- `MSP2_WING_REVERSE_FLIGHT_CONFIG` (0x5F42): the settings (21 bytes: U8 version,
  U8 mode, U8 deadband, U8 hysteresis, U8 reverse limit, U16 motor time, U16 time
  constant, U8 fade, U8 dwell, U16 vario crossover, U8 vario fade, U8 x3 gyro
  mode, U8 stick mask, U16 `esc_neutral`, U8 mask of bidirectional motors), then
  read only U16 throttle neutral and U8 motor count.
- `MSP2_WING_SET_REVERSE_FLIGHT_CONFIG` (0x5F43): those 21 bytes. Refused while
  armed. The motor mask applies after a reboot, `esc_neutral` at once.
- `MSP2_WING_REVERSE_FLIGHT_STATUS` (0x5F44): U8 version, U8 enabled, U8 state,
  S8 direction, U8 stick in deadband, U16 throttle channel, then S16 x1000 stick
  thrust, motor command, thrust estimate, speed estimate, gimbal factor and
  surface factor.

Blackbox: header line `reverse_flight` (mode, deadband, hysteresis, reverse limit,
motor time, time constant, a fixed 100, fade, dwell, mask of the `THRUST` axes,
vario crossover, vario fade, gyro modes, stick mask, `esc_neutral`) and debug mode
`REVERSE_FLIGHT`.

## DAMPED leaves the rotation the stick asks for alone

In logs the gyro took back 26-42 % of the roll throw at small sticks and 16-27 % at
full stick, and the lock pushed against small commanded rolls too. New per-axis PID
profile setting `damped_stick_rate` (roll, pitch, yaw; deg/s, 0-2000, default 0 =
off): how fast the aircraft turns at full stick in DAMPED (`updateCommandedRate()` in
`src/main/flight/pid.c`).

- Sustained rotation (0.2 s) in the stick's direction, up to that rate times the
  throw shape, is commanded. P damps only the rest, and the DAMPED lock's held
  attitude follows it (`src/main/flight/damped_lock.c`).
- Rotation against the stick, with a centred stick or faster than asked for is damped
  as before, and most of a wobble while holding stick is. Letting go brings all the
  damping back at once.
- It is no rate loop: a steady rotation slower than asked for gets nothing added.
  The leveling modes are unchanged, and so is D.
- It is not a rate setting. Too high gives away damping of gusts in the stick's
  direction: set it at or below the rate the model reaches in a log.
- `MSP2_WING_BASE_MODE_CONFIG` ends with U16 x3 `damped_stick_rate`, and the set
  takes 20 bytes with it. The payload version stays 5 and the shorter sets still work.
- Stored in a new parameter group (`PG_STICK_RATE_CONFIG`), so nothing is reset.

## DAMPED lock is weaker and its knob scales the saved strength

Flight logs showed the lock was far too strong over most of its range. At
`damped_lock` = 100 it now gives 0.014 of surface travel per degree of error,
easing into 0.105 (was 0.04 and 0.30), so 100 is what 35 was
(`src/main/flight/damped_lock.c`).

The continuous knob of adjustment 126 now runs from off at the low end to the
saved `damped_lock` at the high end. It had the saved strength at centre and
always 100% at the top. It never exceeds the saved strength, so with
`damped_lock` = 0, the default, the knob does nothing: set a strength first.
Without a knob the saved strength applies in full, as before. The same holds
until the knob's channel has sent its first valid value; it was taken as
centred until then, which gave half the saved strength.

- No setting, MSP layout or PG change. Saved strengths are kept and act at
  about a third of their former effect: review them.
- The logged and live strength is still in percent of the new, lower maximum.

## DAMPED lock follows stick rotation immediately

`src/main/flight/damped_lock.c` integrates filtered body rates and releases
heading about the estimated vertical. Stick-driven rotation moves the
reference in the same cycle. Existing error still leaks away. A persistent
roll rate can sustain a correction. In `src/main/flight/pid.c` the lock
fades over 0.3 s across modes and releases roll with prop-hang relax.

- Adjustment 126 in `src/main/fc/rc_adjustments.c` now leaves profiles
  unchanged. Its continuous mapping uses the full knob span (see above).
  Reserve one AUX channel separate from switches.
- `MSP2_WING_EFFECTIVE_PID_GAINS` payload v4 appends a U8 live percentage
  before ground scaling. Base-mode v5 and the saved settings are unchanged.
- `blackbox_log_lock` enables optional field group 22 in
  `src/main/blackbox/blackbox.c`. The strength includes ground scaling.

## DAMPED lock no longer resists turns

The DAMPED lock now holds bank and nose angle only, not heading. It held the
full attitude before, so in a banked turn with the rudder centred it pushed
rudder and elevator against the turn, up to its cap, for as long as the turn
lasted (the turn adds error as fast as the leak removes it). Each loop the held
attitude now takes on the aircraft's heading change, its twist about the earth
vertical. A gust that only swings the heading is left to the gyro damping. On a
near-vertical line the body roll axis is the earth vertical, so the release
fades out between 60° and 80° of nose angle and roll stays held there. No
setting, MSP or PG change (`flight/damped_lock.c`).

## DAMPED lock

A light attitude lock on top of the DAMPED base mode, set per PID profile by
one value: `damped_lock` (0-100, default 0). 0 is off, plain DAMPED; higher
holds the attitude harder. The stick, throws and radio trim drive the surfaces
exactly as in DAMPED. On top, a capped surface correction pulls the aircraft
back to the attitude it was left at (at 100: 0.04 of travel per degree, easing
into 0.30). The held attitude lets go over `damped_lock_leak_time` (0.1 s,
default 30 = 3 s), so a gust is resisted but a steady offset is not: an
out-of-trim surface still drifts and the radio trim still fixes it, and in
steady flight the correction is zero. No integral. The stick fades the lock
out past `damped_lock_deadband` (%, default 5) and the held attitude follows
it over `damped_lock_relax_time` (10 ms, default 20). It steps aside on axes
where leveling or ATT HOLD close the loop, is a quarter strength before
takeoff, and is quaternion-based, so it works at any attitude.

- New `PG_DAMPED_LOCK_CONFIG` (1032), one per PID profile, so no existing
  setting resets.
- Adjustment function 126 `DAMPED_LOCK` sets the strength in flight (0-100).
  Turning it up from 0 holds the attitude at that moment.
- `MSP2_WING_BASE_MODE_CONFIG` is payload version 5: U8 strength, leak time,
  deadband and relax time are appended after the status byte.
  `MSP2_WING_SET_BASE_MODE_CONFIG` takes 9 bytes as before or 13 with the lock.
- Debug mode `DAMPED_LOCK`: 0 surface x1000, 1 error deg x10, 2 authority
  x1000, 3 let-go rate x100, 4 flags (1 clamped, 2 saturated, 4 ground),
  5 strength (`flight/damped_lock.c`).

## Loiter radius 50 m, widened to what the bank limit holds

`nav_loiter_radius` now defaults to 50 m instead of 100 m (range still
20-500 m, `nav_max_bank_angle` still 25°). The orbit at home after RTH uses
the same radius. A circle tighter than the bank limit can hold at the current
speed is no longer attempted: LOITER and RTH fly the larger of
`nav_loiter_radius` and V² / (g · tan(`nav_max_bank_angle`)), so at 25° a 50 m
circle holds up to about 15 m/s and a model at 20 m/s flies a steady circle of
about 87 m. V is the peak ground speed, decaying at 0.05 m/s per second, so in
wind the circle is sized for the downwind side. Raise the radius or the bank
limit for a fast model. `PG_GPS_NAV` is bumped to version 2, so all `nav_*`
settings reset to their defaults. No MSP or CLI change
(`flight/gps_nav.c`, `pg/gps_nav.c`).

## Trim Capture reports why a request failed

`MSP2_WING_TRIM_CAPTURE` (0x5F40) is payload version 2: one byte is appended,
U8 reason (`trimCaptureReason_e`, `flight/trim_capture.h`) why the last
request was refused or ended without a trim: 0 none (a trim was taken, or no
request yet), 1 sticks not still for 1 s within 5 s, 2 a stick more than 30 %
from centre, 3 switch released, 4 armed (ground save), 5 disarmed (in-flight
capture), 6 not yet airborne, 7 no receiver signal, 8 failsafe, 9 not MANUAL or
DAMPED, 10 CLI open, 11 Configurator connected (ground save from the switch).
Clients reading version 1 stop before it. Behaviour is unchanged. No PG,
telemetry or MSP API version change.

## Trim Capture ground save over MSP

Two new commands let a client (the Ethos Lua suite's Save trim button) do the
Trim Capture ground save without the switch, or clear the saved trim:

- `MSP2_WING_TRIM_CAPTURE` (0x5F40, read): U8 payload version (1), U8 state
  (`trimCaptureState_e`), U8 flags (bit 0 the CAPTURED shown is a ground save,
  bit 1 an in-flight capture is in use instead of the saved trim), S16 x3 saved
  trim, S16 x3 trim in use now (us from `rc_center`, roll/pitch/yaw).
- `MSP2_WING_SET_TRIM_CAPTURE` (0x5F41): U8 action. 1 starts a ground save:
  the same capture as the switch disarmed (sticks still for 1 s, within 5 s,
  0.30 limit, then written to EEPROM); the result shows in the state above and
  in the System Status telemetry ("Trim saved" bit 29). 2 clears the saved trim
  and any in-flight capture, and writes EEPROM. Both reply with an error while
  armed; a save also without receiver signal, in failsafe, with the CLI open
  or while a capture runs (a refused save reports REFUSED as the switch does).
  A Configurator/MSP session does not block it, unlike the switch.

No PG or telemetry changes; the MSP API version is unchanged.

## Trim Capture ground save

The TRIM CAPTURE switch request (off 0.2 s, then on 1 s) made **disarmed** now
runs the same capture on the ground and saves it to EEPROM, as AegisV2's
neutral recapture (spec §4.9). It needs receiver signal, no failsafe and no
Configurator or CLI session (`ARMING_DISABLED_MSP` / `ARMING_DISABLED_CLI`);
the same 1 s still window, 5 s limit and 0.30 deflection limit apply. The
saved trim applies from start-up whenever no in-flight capture has replaced
it, so the trim no longer has to be captured again after every restart.

- New PG `PG_TRIM_CAPTURE_CONFIG` (1031, `pg/trim_capture.h`), version 0:
  int16 roll/pitch/yaw offsets from `rc_center` in us, default 0 (no trim).
  CLI settings `trim_capture_roll`, `trim_capture_pitch`, `trim_capture_yaw`
  (-250 to 250).
- System Status telemetry bit 29 (`TELEM_STATUS_TRIM_SAVED`) is set with the
  CAPTURED (2) state while that capture was a ground save. A client that does
  not know bit 29 hears an ordinary "captured".
- A disarmed request was reported as refused (3, previous entry) and is now a
  ground save; armed but not yet airborne is still refused.
- A request is only taken with the receiver link up, so a switch left on at
  power-up does not save a trim when the link comes up.

No MSP changes.

## Trim Capture reports a refused request

The Trim Capture state in the System Status telemetry (bits 22-23,
`TELEM_STATUS_TRIM_CAPTURE_SHIFT`) has a fourth value, **3 = refused**
(`TRIM_CAPTURE_REFUSED`, `flight/trim_capture.h`). It is reported for 3 s
when the TRIM CAPTURE switch asks for a capture while one is not allowed:
not MANUAL or DAMPED (RATE, a leveling, hold or GPS mode, PASSTHROUGH),
disarmed, not yet airborne, no receiver signal or failsafe. Until now such a
request was dropped with no trace, so the radio said nothing. The request is
still dropped and the captured trim is unchanged. The field already had two
bits, so no other bit moves; a client that knows only 0-2 sees an unknown
value for 3 s. No MSP or PG changes.

## Master Gain up to 300 %

`MASTER_GAIN_MAX` (`flight/pid.h`) is 300 (was 200), for the main and
thrust-vector loops: the `master_gain` and `tv_master_gain` settings,
`MSP_SET_PID_PROFILE` / `MSP_SET_TV_PID_PROFILE`, and the Master Gain and TV
Master Gain adjustment functions (84-86, 92-94) all clamp to 0-300. Stored
values and adjustment ranges are unchanged, so an existing gain knob keeps
the range it was saved with; the Configurator's Setup Wizard now maps a new
gain knob across 0-180 % (centre 90 %, was 0-150 %). No PG version or MSP
layout changes; the Configurator, Ethos and EdgeTX clients raise their
limits in step.

## Simplified Rates: Rate %, One Expo, No Shape (MSP API 22.17)

The rates page is now one stick-shaping curve (`fc/rc_rates.c`, `flight/setpoint.c`):

- `roll/pitch/yaw_rc_rate` is **Rate %**: 1-200 %, 100 % = 500 deg/s at
  full stick (200 % = 1000 deg/s). It is the same stored value as before
  (500 deg/s per unit in the old display), now shown as a percentage; the
  maximum velocity is Rate % x 5 deg/s.
- `roll/pitch/yaw_expo` is the one cubic expo, 0-100 %, shared by the RATE
  curve and the DAMPED/MANUAL throw path: `x(1-e) + x^3 e`.
- **Shape is removed**: the `roll/pitch/yaw_srate` CLI settings, the `rates`
  Blackbox header line, the Shape column and the Shape adjustment functions
  are gone. Adjustment IDs 5-7 are reserved and leftover assignments are
  cleared on load (`fc/rc_adjustments.h`, `config/config.c`).
- `throw_expo` is removed; the throws use the shared axis expo. The
  `throw_expo` CLI setting and Blackbox `throw_expo` header line are gone.
- **Storage:** `PG_CONTROL_RATE_PROFILES` version 9 (Shape removed) resets
  rate profiles; `PG_THROW_CONFIG` version 1 (throw_expo removed) resets
  throws.
- **MSP:** `MSP_RC_TUNING` drops the three Shape bytes (one per axis): per
  axis U8 rc_rate (Rate %), U8 expo, U8 response time, U16 accel limit, then
  the boost and yaw dynamic fields. `MSP2_WING_BASE_MODE_CONFIG` payload
  version 4 drops `throw_expo` and `rate_default`: reply 11 bytes (version,
  throw x3, gyro_authority x3, iterm_stick_limit x3, status), set 9 bytes.
  The API version is not bumped manually; the Configurator, Ethos and EdgeTX
  clients and the docs are updated in step.

## DAMPED Base Mode, RATE on Demand, Throws (MSP API 22.17)

*Partly superseded: RATE mode is removed, see the top of this file.*

**The default flight mode changes.** With no MANUAL, PASSTHROUGH or leveling
mode active the aircraft used to fly rate mode: the stick was a rate command,
so a radio trim was a slow roll, a deployed flap's pitching moment was taken up
by I (and given back as a bump on retracting), and F, P and the master gain
changed how far the surfaces moved. Now the base mode is **DAMPED**, and
**RATE** is a switch (`flight/base_mode.c`, `pidApplyMode1()` in
`flight/pid.c`, `flight/setpoint.c`).

- **DAMPED** (default): the stick moves the surface through the **throw**:
  `throw` % of the PASSTHROUGH throw at full stick, shaped by the shared axis
  `expo` (cubic). The gyro only damps rotation: P on the gyro only and D, capped by
  `gyro_authority` (default 40 % travel). No I: trims, flaps and flap
  compensation are offsets nothing integrates away. P, D, F, the master gain,
  gain curves and the rates never change the stick's travel; TPA and GPS speed
  attenuation still scale the whole surface command as before (1 with the
  defaults). The throw path is fed to the F-term as a rate-like setpoint
  (`getThrowSetpoint()`) with `Kf = throw / full-stick rate`. B and
  `setpoint_boost_gain` are RATE's stick feel and don't act in DAMPED: the
  throw path takes the stick before the boost, and B differentiates the
  setpoint as RATE sees it and fades in with RATE.
- **MANUAL** is DAMPED without the gyro: `throw` and the shared `expo`, not
  attenuated. It no longer depends on F or the rates; `MANUAL_MIN_THROW` is
  gone. Turning the gain knob to 0 in DAMPED gives MANUAL's travel, scaled
  by TPA and GPS speed attenuation (1 with the defaults), which MANUAL as the
  bail-out mode skips.
- **RATE** (new mode `RATE`, permanent box id 66): the stick is a rate command
  as before, P/I/D/F/B. **F is now the feedforward match in percent**
  (`PID_F_GAIN_MAX` 200): `Kf = F % x throw / full-stick rate`, so at 100 the
  feedforward alone gives the throw at the full-stick rate, and P and I only
  correct towards the commanded rate. Stored F values are kept and read as
  percent (the default 65 gives 65 %); values above 200 are clamped on load.
- **Per axis.** `roll_rate_mode`, `pitch_rate_mode`, `yaw_rate_mode` (PID
  profile, default `ON`): `OFF` keeps that axis DAMPED while the RATE switch is
  on, e.g. a damped roll with rate on pitch and yaw. Leveling, holds and the
  fades work per axis as they did. The tune advisor skips such an axis, and
  Trim Capture is still refused while the RATE switch is on.
- `rate_default` is removed: RATE is selected only by the RATE switch, and
  DAMPED is always the base mode when it is off. The Configurator and Lua
  clients now enter the RATE full-stick rate in °/s and convert to the stored
  Rate % (`°/s / 5`), since the stored value is a `uint8` percent.
- **Flaps.** There is no flap interlock or flap-channel setting: lowering
  flaps does not switch modes or beep. In DAMPED deployed flaps are plain mixer
  offsets. In RATE a flap's pitching moment is a persistent rate error; I
  absorbs part of an uncompensated moment, but it is bounded (`error_limit`)
  and decays (default 0.60 s time constant), so it settles rather than winds up
  and bleeds out as a small bump on retraction. Mixer flap compensation cancels
  the pitch change in both modes; tune it so the airframe does not pitch with
  flaps down, or fly flaps in DAMPED.
- **Leveling and holds.** ANGLE and the modes leveling with it (failsafe, GPS
  rescue, LOITER, RTH) close the loop on roll and pitch on either base mode, as
  before. ATT HOLD and TRAINER layer on the base mode: on DAMPED an axis tracks
  through the throw and gets P on the error and I only while holding (ATT HOLD)
  or limiting (TRAINER).
- **Fades.** The stick path and F (DAMPED <-> RATE), P's share of the setpoint
  and I fade over 150 ms, so no mode change steps a surface. Once I has faded
  out it is cleared, so RATE or a hold engaged later starts from zero. Debug
  `ITERM_RELAX` value 7 is P's share in use (x1000), debug `SETPOINT` value 6
  the throw setpoint.
- **TRADITIONAL is retired.** It zeroed the I output on top of the rate loop;
  DAMPED is that feel with the stick on the throws instead of on the gains.
  Permanent box id 65 and flight mode bit 14 stay reserved, and a leftover
  TRADITIONAL switch assignment is cleared when the config loads
  (`config/config.c`).
  A condition linked to a retired mode (TRADITIONAL, GPS RESCUE) is cleared
  too, and `aux` in the CLI no longer dereferences a missing box.
- The tune advisor and the trim monitor only measure in RATE. The tune
  advisor's tune identity includes the throws and `iterm_stick_limit`, so
  changing them starts new statistics. The CRSF flight mode text is `DAMPED`
  or `RATE` instead of `NORMAL`.
- An F adjustment range saved for the old 0-1000 range can't push F past 200:
  adjustments now apply the adjustment range first and the setting's bounds
  last (for every adjustment function).

Ported from `feature/4d` (without reverse flight): the damper (P on the gyro
only with `gyro_authority`), `iterm_stick_limit`, F down to 0, the prop-hang
vario smoothing and yaw I relax, and the ATT HOLD lost-target handling. The
damper's `p_setpoint_weight` is not a setting here: it follows the base mode,
which `rate_mode` below chooses per axis.

| Setting | Scope | Range | Default |
|---|---|---|---|
| `throw` | rate profile, roll,pitch,yaw | 10-100 % | 41,33,30 |
| `gyro_authority` | PID profile, roll,pitch,yaw | 5-100 % travel | 40,40,40 |
| `iterm_stick_limit` | PID profile, roll,pitch,yaw | 0-100 % stick, 0 off | 0,0,0 |
| `roll/pitch/yaw_rate_mode` | PID profile | OFF, ON | ON |
| `roll/pitch/yaw_f_gain` | PID profile | 0-200 % (was 0-1000 gain) | 65 |

The default throws are the full-stick MANUAL travel of the default rates and F
(0.000025 x 65 x 250/200/150 deg/s, yaw raised to the old 30 % floor), so a
setup at defaults keeps the travel it had in MANUAL. A setup with its own
rates or F gets the default throws: set them once, e.g. with full stick in
MANUAL.

**Storage.** New parameter group `PG_THROW_CONFIG` (1029, per rate profile);
`PG_PID_AXIS_CONFIG` is 1028 (1027 on `feature/4d`, taken by
`PG_SERVO_NAMES` here), version 2 with `rate_mode`: `gyro_authority` and
`iterm_stick_limit` go back to their defaults once. `PG_BASE_MODE_CONFIG` (1030) was removed with
`rate_default` and its ID is reserved. The rate simplification above bumps
`PG_CONTROL_RATE_PROFILES` to 9 and `PG_THROW_CONFIG` to 1, resetting those
settings. Blackbox header lines `throw`, `iterm_stick_limit`,
`gyro_authority`, `rate_mode`; the DAMPED-era `base_mode` line (the old `rate_default`) is
gone.

**MSP, API 22.17.** The API version is bumped for the new base mode messages,
the retired TRADITIONAL and new RATE box, and the F range.
`MSP2_WING_BASE_MODE_CONFIG` (0x5F3E) returns payload version 5, U8 x3
`throw` of the current rate profile, U8 x3 `gyro_authority` and U8 x3
`iterm_stick_limit` of the current PID profile, then U8 status flags (bit 0
RATE flown, 1 RATE selected), then the four DAMPED lock bytes (version 5, see
above), then U8 `rate_mode` of the current PID profile (bit 0 roll, 1 pitch,
2 yaw), appended without a new payload version.
`MSP2_WING_SET_BASE_MODE_CONFIG` (0x5F3F) takes the settings without the
version byte and status (14 bytes, 13 without `rate_mode`, or 9 without the lock
too; what is left out is kept), and is refused while armed: these settings
decide the base mode and MANUAL's travel. It writes the current rate and PID
profile, so a client keeps the profile it read selected until it has written.
`MSP_SET_PID_TUNING` clamps F to 0-200.
`MSP_SET_RESET_CURR_PID` also resets `gyro_authority`, `iterm_stick_limit` and
`rate_mode`.
The thrust vector loop is unchanged.

## In-Flight Trim Take-Over and Servo Trim Removal

*Partly superseded: RATE mode is removed, see the top of this file.*

With DAMPED and MANUAL as the primary modes, the separate servo trim system
was redundant: in DAMPED and MANUAL the radio's own trims already move the
surfaces. The per-servo trim storage and everything built on it were removed,
and **TRIM CAPTURE** (box permanent ID 60 unchanged, formerly AUTO TRIM) now
takes over the radio trim offsets in flight, in the style of AegisV2
(`flight/trim_capture.c`, `fc/rc.c`, `flight/setpoint.c`, `flight/pid.c`).

- **TRIM CAPTURE** (MANUAL or DAMPED, armed, airborne, receiver signal, no
  failsafe): with the switch off for 0.2 s then on for 1.0 s, and the roll,
  pitch and yaw channels still within 10 us for 1.0 s (restarting on movement,
  5 s timeout), the mean channel offset from `rc_center` is stored per axis.
  A capture beyond 0.30 of full stick travel on any axis is refused. Offsets
  are RAM only -- cleared by a restart and not written to EEPROM -- and a new
  capture replaces them. Status telemetry bits 22-23 report 0 idle, 1
  capturing, 2 captured (shown for 3 s after a capture).
- **Control law sees a centred stick.** `getRcControlDeflection()` subtracts
  the captured offset for setpoint, airborne, snap relax, I-term stick limit,
  gain curve position and the tune advisor, so in RATE a radio trim is not a
  rotation command. The offset is added back as a surface offset
  (`getTrimSurfaceOffset()`, `stick_throw * expo(trim)`) to the PID
  output in `pidApplyMode0()`/`pidApplyMode1()` (TPA/SPA scaled in mode 1),
  and as a second throw term in `getManualDeflection()`; PASSTHROUGH keeps
  the raw RC channels. In DAMPED and MANUAL the radio trim still moves the
  surfaces as before.
- **Removed:** the saved and runtime per-servo trim (`servoTrims` PG
  `PG_SERVO_TRIMS`, 1024, left reserved), the trim monitor
  (`flight/trim_monitor.c`), the Servo Trim Roll/Pitch/Yaw adjustments
  (IDs 89-91 left reserved; leftover assignments cleared on load), the
  `servo trim` CLI command, and `MSP_SERVO_TRIM` (233) /
  `MSP2_WING_SET_SERVO_TRIM` (0x5F1D) (both left reserved). The telemetry
  System Config out-of-trim bits 23-28 are spare. Accelerometer trim and
  mounting trim are unchanged.
- **Compatibility:** MSP API and firmware versions are not bumped. The
  Configurator, Ethos Lua suite and docs are updated in step; the removed
  MSP commands answer unsupported and their IDs are not reused. `rate_default`
  was removed from CLI, MSP and Blackbox after API 22.17; its parameter group
  ID 1030 is reserved. Saved servo
  trims from older firmware are no longer read, and `servo trim` lines in
  older CLI backups are rejected as unknown commands. The box name changes
  from `AUTO TRIM` to `TRIM CAPTURE` at the same permanent ID 60; the flight
  mode bit (11), the CRSF mode text (`TRIM CAPTURE`) and the System Status
  trim capture state field (bits 22-23) keep their positions.

## RPM Sensor Status

New read-only `MSP_FREQ_SENSOR_STATUS` (168) reports, for each RPM
(frequency) sensor input: a flags byte (bit 0 active, bit 1 pin level) and a
16-bit edge counter. The edges count at any speed, also below where the RPM
reading starts, so the wiring can be checked by turning the prop by hand.

## Futaba S.BUS2 ESC Telemetry

New `esc_sensor_protocol = SBUS2` (17) reads the telemetry of Futaba ESCs
(MC-9200H/A and similar) through the Futaba SBM-2 module: current, voltage,
capacity, RPM, temperature and throttle. The flight controller takes the
receiver's place as S.BUS2 master and polls the module on the ESC sensor port,
half duplex (forced on) and inverted, so an F4 board needs a UART with an
inverter. The ESC's slots are found automatically; no other S.BUS2 sensor may
sit below them on that wire. The RPM is the motor's own: set `motor_poles` to 2.
Ported from rotorflight-firmware#631; not yet tested on Wingflight hardware.
No parameter group or MSP layout change (`sensors/sbus2_esc.c`).

## Goosky ESC Telemetry

New `esc_sensor_protocol = GOOSKY`. Goosky ESCs run AM32 firmware, so it reads
the same telemetry as `BLHELI32`; the separate name lets the Configurator
offer Goosky's own ESC settings.

## CRSF Sniffer

New `MSP2_WING_CRSF_SNIFFER` (0x5F3D) captures the frames the CRSF sensors
port receives, whole: their bytes, whether the CRC matched, and whether the
sensor decoder used them. The driver holds one frame between its receive
interrupt and its task, so a frame arriving before the task took the previous
one is lost; the capture shows these as skipped. A frame type filter and the
frames with a bad CRC are optional.

A developer option like the FBUS sniffer: only in builds made with
`make OPTIONS="USE_CRSF_SNIFFER"`. The payloads are described in
[src/main/msp/msp_protocol.h](src/main/msp/msp_protocol.h), the capture in
[src/main/drivers/crsf_sniffer.h](src/main/drivers/crsf_sniffer.h).

## FBUS Sniffer

New `MSP2_WING_FBUS_SNIFFER` (0x5F3C) captures the frames passing through the
flight controller between the radio and the devices on the FBUS master line,
for debugging device configuration (Ethos Device config, XAct servo scripts).
Each frame has a time, where it was seen (from the radio, to the device, from
the device, back to the radio), physical ID, frame ID, App ID and data. A
request from the radio that was not passed on to a device is marked.

A developer option: it is only in builds made with
`make OPTIONS="USE_FBUS_SNIFFER"`, so release builds carry neither its code
nor its buffer, and answer the command as unsupported. The capture is off
until a client asks for it, and stops when the client has not asked for 5
seconds. By default it holds configuration traffic only (reads,
writes, responses and the polls that collect them); a flag adds telemetry. The
payloads are described in
[src/main/msp/msp_protocol.h](src/main/msp/msp_protocol.h), the capture in
[src/main/drivers/fbus_sniffer.h](src/main/drivers/fbus_sniffer.h).

## Motor Off Default Lowered to 980 µs

The default of `min_command` (Motor Off, the PWM pulse sent while the motor is
stopped) is now 980 µs, down from 1000 µs. Some ESCs do not treat 1000 µs as
throttle off and refuse to arm or initialise.

The motor parameter group version is bumped, so the motor settings stored by an
older build (protocol, endpoints, pole counts, gear ratios, motor pins) reset to
defaults on upgrade. No MSP change. See
[src/main/pg/motor.c](src/main/pg/motor.c).

## ANGLE Bench Check Under the Mode Override

The setup wizards (Configurator and the Ethos Lua suite) force ANGLE with
`MSP2_WING_SET_MODE_OVERRIDE` and ask the pilot to tilt the model and watch the
surfaces push back. That used the flight response, which is quartered on the
ground and follows the tune, so the surfaces often barely moved: about 7 % of
travel at 30° of tilt with the defaults.

While the override is forcing ANGLE (`isModeOverrideForcing(BOXANGLE)`, bench
only: the override is refused and cleared when armed):

- Roll and pitch tilt maps straight to surface travel. 20° of tilt gives the
  rate profile's full-stick rate, raised if needed so that F alone gives full
  travel, and proportionally less below 20°. `angle_level_strength`,
  `angle_level_damping` and the on-ground quarter do not apply.
- Throttle and GPS speed attenuation (`fw_tpa_gain`, `fw_tpa_curve`, SPA) is
  not applied, so a curve that is low at idle does not shrink the response.

- Yaw has no attitude to level to, so the swing of the nose is added up from the
  yaw rate and treated like tilt: 20° of swing gives full rudder travel against
  it. The swing fades over about 3 s, so the rudder returns to center after the
  model stops. Before, the rudder only moved while the model was turning, and
  by very little.

ANGLE from a switch, armed or not, is unchanged, and so are the other modes the
override can force. No MSP or settings change; the API version is
unchanged.

## F.Bus Master Wiring Detection

New `MSP2_WING_FBUS_MASTER_TRIAL` (0x5F37) finds which pin and polarity the
F.Bus output is on, the way `MSP2_WING_ESC_SENSOR_TRIAL` does for ESC telemetry.
The flight controller reopens the F.Bus port with each combination of
`fbus_master_pinswap` and `fbus_master_inverted`, starting from the one already
set, until a device on the line answers.

- Request: U8 action, optional: 0 poll, 1 start, 2 stop and put the wiring back.
- Reply, 8 bytes: U8 state (0 idle, 1 running, 2 success, 3 failed, 4
  rejected), U8 combination index, U8 combination count, U8 `pinSwap`, U8
  `inverted` (the wiring in use now), U16 valid frames received on it, U8 port
  open.
- Success leaves the found wiring live and in the configuration in RAM; the
  client saves it. Stop after a success puts the old wiring back.
- Each combination is tried for 1.5 s. A run that is not polled for 3 s, or a
  model that is armed, restores the old wiring.
- Rejected when no F.Bus port is open (the port function needs a restart
  first), when armed, and on boards with an F.Bus send pin (the FBUS mux): the
  mux is told the line polarity at boot.

`MSP2_WING_SET_FBUS_MASTER_CONFIG` now applies a pin swap or inversion change
at once under the same conditions, by reopening the port. Otherwise the change
still applies at the next boot.

Also fixed: a stop sent after a rejected start of the ESC telemetry trial or
the receiver trial restored wiring settings that were never saved (zeros on a
fresh boot) over the ones in use, in RAM.

The API version is unchanged. Firmware without the command answers it with no
payload.

## F.Bus Master Pin Swap and Inversion over MSP

`MSP2_WING_FBUS_MASTER_CONFIG` now carries `fbus_master_pinswap` and
`fbus_master_inverted`, which could only be set in the CLI. F.Bus output runs
on the UART's TX pin; the pin swap moves it to the RX pin, which is the SBUS
connector on boards such as the RF007 and Nexus X/XR.

- Reply, payload version 2, 11 bytes: U8 version, 8 x U8 forwarding slots,
  U8 `pinSwap`, U8 `inverted`. Version 1 ended after the forwarding slots.
- `MSP2_WING_SET_FBUS_MASTER_CONFIG`, 10 bytes: 8 x U8 forwarding slots, U8
  `pinSwap`, U8 `inverted`, with no version byte. Each wiring value is stored
  as 0 or 1.
- The 8-byte set request (forwarding slots only) still works and leaves the
  wiring unchanged.
- The forwarding slots apply at once. The wiring applies after a reboot,
  because the port is opened at boot. The FBUS mux FPGA keeps the polarity the
  port was opened with until then.

The API version is unchanged. Clients tell the two layouts apart by the reply
length.

## 24 Servos, PWM or Bus

A servo is no longer a "PWM servo" (S1-S8) or a "bus servo" (S9-S32). There are
24 servos, S1-S24. Servo N is sent on PWM output N where the board has one, and
on channel N of a bus output (SBUS, F.Bus) when one is set up. Both get the same
finished output from one output stage (`servoUpdate()` in `flight/servos.c`):
override, geometry correction, balance curve, speed limit, reverse, scale, trim
and travel limits. The bus drivers only convert it to the wire format.

- `bus_servo_clone_pwm` is removed. A bus channel always carries the servo with
  the same number, so there is nothing to clone. To send something different on
  the bus, use a servo number the board has no PWM output for.
- The servos in use are S1 up to the larger of the board's PWM outputs and the
  bus channel count.
- Every servo has the same signal range, 880-2159us, on a PWM output and on a
  bus alike. It is the whole 11-bit channel field of SBUS / F.Bus at the usual
  scale (1500us is 992; 1000/2000us are 192/1792), which was clipped to
  1000-2000us before. A PWM output could go from 50 to 2250us before.
- The default travel (`servo` min/max) is -600/600 on every servo. It was
  -700/700 on S1-S8 and -500/500 on the bus servos.
- The servo center (`servo` mid) is limited to 1000-2000us on every servo.
  Narrow-pulse (760us) servos are no longer supported.
- The PWM update rate is one setting for every servo output,
  `servo_pwm_rate` (25-333Hz, default 50), instead of a rate per servo that
  servos on one hardware timer had to share. 50Hz suits any servo; a higher
  rate is for digital servos only. It takes effect at boot. The `servo` CLI
  line no longer has a rate: `servo <index> <mid> <min> <max> <rneg> <rpos>
  <speed> <flags>`. A line with nine values, from an older `diff`/`dump`, is
  still taken, without its rate.
- The two digital channels of a 16-channel SBUS/F.Bus frame (CH17-18) come from
  S17 and S18 (they were S25 and S26).
- The speed limit of every servo now steps at the PID loop rate. Before, bus
  servos stepped once per bus frame, separately for SBUS and F.Bus.
- Servo probe (`MSP2_WING_SET_SERVO_PROBE`) works on every servo, not only the
  ones with a PWM output.
- Mixer outputs: S1-S24 are outputs 1-24 and the motors stay at 27-30. Outputs
  25 and 26 (were S25, S26) are reserved, and 31-36 (were S27-S32) are gone.
- Stored settings reset on upgrade: `servoParams`, `servoConfig`, `servoCurves`,
  `servoTrims` and `mixerRules` have a new PG version. A rule or servo line that
  named S9 or above meant a bus channel 8 lower than it does now, so an old
  `diff`/`dump` must not be pasted back as it is.
- CLI: `servo`, `servo status`, `servo override` and `servo trim` list the
  servos in use without the PWM/bus split. `diff`/`dump` also print any other
  servo that isn't at its default.
- Blackbox logs the first eight servos in use, as before, whether they are on
  a PWM output or a bus.

MSP, API 22.16. The API version is bumped with this change because older
Configurator and Lua versions misread the servo lists:

- Servo index N is servo S(N+1) in every message. The remapping that skipped
  the missing PWM outputs is gone from `MSP_SERVO_CONFIGURATIONS`,
  `MSP_SET_SERVO_CONFIGURATION`, `MSP_SERVO_TRIM`, `MSP2_WING_SET_SERVO_TRIM`,
  `MSP_SERVO_CURVES` and `MSP_SET_SERVO_CURVE`.
- `MSP_STATUS` servo count, `MSP_SERVO`, `MSP_SERVO_CONFIGURATIONS`,
  `MSP_SERVO_TRIM`, `MSP_SERVO_CURVES` and `MSP_SERVO_OVERRIDE` hold the servos
  in use (`MSP_SERVO` and `MSP_SERVO_OVERRIDE` used to send every slot).
- The set messages take any servo 0-23, in use or not.
- After `MSP_SET_MIXER_CONFIG` changes a bus channel count, the servo lists
  read next already have the new length.
- `MSP2_WING_SERVO_TIMING` count is the number of PWM outputs: servos below it
  have one, the rest are bus only.
- `MSP_MIXER_CONFIG` / `MSP_SET_MIXER_CONFIG`: the second byte (was
  `bus_servo_clone_pwm`) is sent as 0 and ignored. `U16 servo_pwm_rate` is
  appended (optional on set, after the two bus channel counts).
- `MSP_SERVO_CONFIGURATIONS`, `MSP_SET_SERVO_CONFIGURATION`,
  `MSP_GET_SERVO_CONFIG` and `MSP_SET_SERVO_CONFIG` have seven `U16` per servo
  instead of eight: the rate, which came after rpos, is gone.

## ATT HOLD Gives Up a Lost Target

The quaternion hold (`flight/hold_engine.c`, shared by ATT HOLD and the thrust
vector hold) used to keep its target however far the aircraft turned away. In a
continuous rotation it can't stop, such as torque roll in a hang where the
ailerons get no airflow, the error grew to 180 degrees. There the
shortest way back flips to the other side, and the correction jumped from full
one way to full the other way in one loop: a full-throw surface snap once per
turn. Now, once the target is more than 90 degrees away, the frozen axes go back
to tracking (rate mode). The correction they were commanding fades out over
0.3 s, as a blend from that command into the incoming setpoint, so the thrust
vector hold, fed the main loop's setpoint that already carries ATT HOLD's
fade, doesn't add a second one. An axis that freezes again within the fade
keeps the rest of it. They stay in tracking until the aircraft has actually stopped turning,
without the usual 0.4 s settle cap, and then hold the attitude it stopped at.
The stall re-capture count also counts these. Debug ATTHOLD value 6 has bit 3
set while an axis's target is lost.

## SRXL2 Dual Motor

An SRXL2 ESC can drive a second motor (Spektrum "Smart" dual ESCs such as the
SPMXAE1020). `srxl2esc_motor2_channel` (0 = off, 2..32) names the SRXL2
channel that carries motor 2; channel 1 stays motor 1. With it set the motor
count is 2, mixer output M2 is sent as that channel's value in the same channel
data frame, and the per-frame throttle timing accounts for the longer frame
(`drivers/srxl2_esc.c`, `flight/motors.c`). `srxl2escConfig` became PG
version 1, so stored SRXL2 ESC settings reset to defaults on upgrade. Ported
from Rotorflight PR #537.

Channels are numbered from 1, as in Rotorflight PR #537. Before, the setting
was a 0-based index (0 = off, 1..31, motor 1 on channel 0), so a stored value
now names the channel one lower. `srxl2escConfig` is PG version 2 for that
reason, which resets the SRXL2 ESC settings once more on upgrade. The MSP
payload layout is unchanged; `motor2_channel` is 0 or 2..32, and anything else
reads as off.

MSP: new `MSP2_WING_SRXL2_ESC_CONFIG` (0x5F35) returns payload version 1, then
`throttle_rate_hz` (U16), `telem_interval_frames` (U8) and `motor2_channel`
(U8). `MSP2_WING_SET_SRXL2_ESC_CONFIG` (0x5F36) takes the same three fields
without the version byte. The throttle rate is applied through `motor_pwm_rate`,
which the driver follows and adopts at runtime (capped at 250 Hz while the ESC is
active), so GET returns the rate in effect. The telemetry interval and motor 2
channel are read at driver init, so a change to them needs a save and reboot.

## Second Backup Receiver

Up to two backup receivers can now be configured. A new serial port function
`FUNCTION_RX_INPUT_BACKUP2` (bit 24, value 16777216 in the `serial` command,
shown as `RX_BACKUP2` by `serialdebug`, `io/serial.h`) carries the second one;
the existing `FUNCTION_RX_INPUT_BACKUP` (8388608, `RX_BACKUP`) is the first. Failover is a fixed priority chain: main RX, then backup 1, then
backup 2 (`drivers/rx_input_backup.c`, `rx/rx.c`). Telemetry stays on the
primary receiver only; the backup links remain receive-only.

Each backup has its own protocol and wiring settings. The first keeps
`rx_input_backup_*`; the second gets `rx_input_backup2_provider`,
`rx_input_backup2_inverted`, `rx_input_backup2_halfduplex` and
`rx_input_backup2_pinswap`. The `rxInputBackupConfig` parameter group became
an array of two port records (PG version 2), so stored backup settings reset to
defaults on upgrade. Every backup provider now keeps one parser state per port,
so both ports may run the same protocol.

MSP: `MSP2_WING_RX_INPUT_BACKUP_STATUS` payload version 4 appends a port count
and a per-port block (enabled, provider, link up, channels) after the first
backup's fields, and `activeSource` is now 0 = no backup in control (the main
RX is flying, or every link is down; `mainLinkUp` tells which), n = backup n.
`MSP2_WING_RX_INPUT_BACKUP_CONFIG` version 2 and its SET variant append a port
count and the second port's four bytes; a version 1 SET still writes port 1
only. `MSP2_WING_RX_INPUT_BACKUP_TRIAL` takes an optional backup index after
the action byte and reports it as a trailing status byte. Telemetry status
bit 4 (`TELEM_STATUS_RX_BACKUP_LINK_UP`) now means every configured backup is
linked; the `BACKUPRX` arming check likewise waits for all of them before the
first arm. A backup with a protocol selected whose UART fails to open counts as
configured but never linked, so it blocks the first arm rather than being
skipped.

## Governor on a Backup Receiver

The governor now keeps running while a backup receiver flies the model
(`flight/governor.c`). Before, losing the main RX bypassed it: the idle hold and
RPM control stopped, and a governor switch in the off position no longer held the
motor off. It is still bypassed, with the throttle stick in direct control, when
every link is down or in failsafe, and when the backup doesn't carry the governor
switch's channel (`isModeSwitchMissing()`, `fc/rc_modes.c`). A missing switch also
no longer ends the in-flight state at low throttle (`fc/core.c`). No MSP, CLI or
PG change.

## No I-Term Build-Up Before Takeoff

The rate loop's I-term no longer accumulates until the aircraft is airborne
(`isAirborne()`, which latches on sustained roll/pitch response and holds until
disarm), and it decays at the normal rate until then (`flight/pid.c`). Before,
a tail-dragger armed on the ground in ANGLE asked for nose-down it could never
reach; with decay suspended under leveling, I built up to `error_limit` and the
aircraft took off with the elevator already wound in. A launch with sticks
centred starts I at the first sustained correction. No MSP, CLI or PG change.

## Roll D Scaled Like Pitch and Yaw

`roll_d_gain` (and `tv_roll_d_gain`) used a D scale 10 times smaller than
pitch and yaw, left over from the helicopter firmware (`flight/pid.h`). All
three axes now use the same scale, so the same D value gives the same damping
on every axis. D defaults to 0, so default tunes are unchanged. A tune with a
non-zero roll D now gets 10 times the roll damping: divide `roll_d_gain` and
`tv_roll_d_gain` by 10 to keep the old behaviour. No MSP, CLI or PG change.

## FBUS GPS Fix, Speed and Position

Three fixes for FBUS/S.Port GPS sensors such as the FrSky GPS ADV
(`src/main/drivers/fbus_sensor.c`):

- **Fix state.** FrSky GPS sensors keep sending latitude/longitude as 0 while
  they have no fix. `GPS_FIX` used to be set by any position frame, so the 0/0
  placeholder counted as a fix. Now the fix needs a non-zero latitude and
  longitude and, when the sensor sends its satellite count (`0x0860`), at
  least 4 satellites. Without a fix the last real position is kept and
  `gpsSol.numSat` still shows the sensor's satellite count.
- **Ground speed** was 10 times too low: `gpsSol.groundSpeed` is in cm/s, the
  conversion gave 0.1 m/s.
- **Latitude/longitude** are converted with integer maths. The float
  conversion was off by up to about 3 m.

A sensor that also sends the temperature IDs `0x0400`/`0x0410` (T1/T2) could be
classified as an RPM sensor when one of those arrived first, and its GPS data
was then dropped. A GPS App ID now always classifies the sensor as GPS.

## Motor PWM Default: 50 Hz

`motor_pwm_rate` now defaults to 50 Hz instead of 250 Hz (`pg/motor.c`).
The motor parameter-group version is incremented, so stored motor settings
from older builds reset to the current defaults on upgrade. Review motor
protocol, throttle endpoints and other motor settings before use. MSP and
CLI formats are unchanged; the Configurator's Virtual FC and help text
use the same default.

## Serial Port Diagnostics: `serialdebug` CLI Command and `MSP2_WING_SERIAL_STATUS`

New CLI command for serial wiring and setup problems (`cli/cli.c`), generic
across what the port carries:

- `serialdebug` lists every port with its pins, functions, whether it opened
  and at what baud, and flags pins owned by something else. Footer hints
  name a port whose function did not open and a `gps_provider` that has no
  matching port.
- `serialdebug <id>` shows one port in detail: configured baud rates, live
  mode, inversion and half duplex, bytes waiting, then a block from each
  function on it that reports state. GPS is the first: provider, state,
  byte/packet/error/timeout counters and hints. Receiver, ESC telemetry and
  others can add a block the same way.
- `serialdebug monitor <id> [<baud>] [<seconds>] [inverted]` prints the raw
  bytes a port receives (non-text as `<hex>`), default 5 s.
- `serialdebug scan <id> [inverted]` listens at GPS and receiver baud rates
  (9600 to 460800) and reports NMEA, UBX, CRSF and FBUS frames seen at each.

Listening blocks the scheduler like `serialpassthrough`. A port that is
already open is borrowed and its baud and RX callback restored afterwards.
`io/serial.c` gains `serialGetPortDiagnostics()` for the shared per-port
checks, and `io/gps.c` keeps the last 64 bytes read from the GPS port.

New read-only `MSP2_WING_SERIAL_STATUS` (0x5F34) returns the same: a
version byte, then every port (identifier, function mask, RX/TX pin tags,
diagnostic flags, baud, options), then a detail block for the port id given
in the request (0xFF/none when absent or unknown): its four configured baud
rates and one sub-block per reporting function, each as function id, length
and payload, so a client skips blocks it does not know. The GPS sub-block
carries flags, provider, baud, state, last-message age, the counters,
satellite count and the recent bytes. The Configurator's GPS tab shows this
as a Diagnostics panel. Belongs to the next API version.

## GPS Feature Removed (API 22.15)

`FEATURE_GPS` (feature bit 7) is gone. GPS now runs when `gps_provider`
matches a port: `NMEA` or `UBLOX` with a `GPS` port, `FBUS` with an FBUS or
S.Port master port, `CRSF` with a CRSF sensors port, or `MSP` with no port.
This is read once at boot (`gpsIsEnabled()` in `io/gps.c`), like features.
Bit 7 is cleared at boot and on save, so `MSP_FEATURE_CONFIG` no longer
reports it and `MSP_SET_FEATURE_CONFIG` ignores it. `feature GPS` is no
longer a CLI feature name. No MSP layout change.

## FBUS/S.Port Sensor Readings over MSP

New read-only `MSP2_WING_FBUS_SENSORS_STATUS` (0x5F33) returns the latest
decoded value from each FBUS/S.Port sensor type the master understands
(`drivers/fbus_sensor.c`): GPS, current (FAS), cells (FLVSS), ESC/RPM sensor
and XACT servo. Each block starts with a flags byte; 0 means nothing fresh in
the last second, and the block's fields are then zero. Built with
`USE_FBUS_MASTER` or `USE_SPORT_MASTER`, like `MSP2_WING_FBUS_SENSORS`. The
Configurator's FBUS/S.Port Sensors tab shows these as live readings.

## F.Bus Master Speed Selectable

The F.Bus master output runs at 460800 baud by default. The new CLI setting
`fbus_master_baud_fast = OFF` runs it at 115200 instead, for receivers set to
F.Port2 speed. At 115200 the frame rate is capped at 150 Hz, since a frame and
the sensor reply take 4-5 ms. CLI only, no MSP change.
`PG_DRIVER_FBUS_MASTER_CONFIG` version bumped, so F.Bus master settings reset
to defaults on update.

## FBUS and F.Port2 Speed Detected

FBUS (460800 baud) and F.Port2 (115200 baud) are the same protocol, so
`serialrx_provider` `FBUS` and `FPORT2` now both detect the receiver's speed.
The port starts at the selected speed and switches to the other one every
150 ms until three good frames arrive, then keeps it. No telemetry is sent
until then. If no frame arrives for 1 s while disarmed, it searches again, so
changing the receiver's setting needs no reboot. The backup RX
(`rx_input_backup_provider` `FBUS`/`FPORT2`) does the same. Both names stay
valid in the CLI and MSP; the Configurator shows them as one option.

## Thrust Vector Always Available

The `THRUST_VECTOR` feature is gone. The Thrust Vector loop, its mixer inputs
and the `THRUST VECTOR` and `THRUST VECTOR ATTITUDE HOLD` modes are always
there; the `THRUST VECTOR` mode switch still turns the nozzle mix on and off.
Feature bit 24 is now unused and is cleared from stored configs; `feature
THRUST_VECTOR` is no longer accepted in the CLI. Blackbox logs the TV PID
terms when a mixer rule uses a TV input, instead of when the feature was on.

`tv_hold_gain` default 25 -> 45. In a hang the nozzle cannot stop torque roll,
so the pointing error turns round the airframe and the I-term cannot build
against it; at 25 the hold used only about 30% of the nozzle at 70 degrees off
target while the nose sagged. `PG_THRUST_VECTOR_PROFILE` version bumped, so TV
profiles reset to the new defaults on update.

## Thrust Vector Tuned for the Hang

The thrust vector loop now has its own defaults, taken from prop-hang logs of a
single pusher with a pitch/yaw nozzle, instead of copies of the main loop's.

| Setting | Old | New |
| --- | --- | --- |
| `tv_*_p_gain` | 105 (yaw 190) | 150 |
| `tv_*_i_gain` | 45 | 15 |
| `tv_*_f_gain` | 65 | 30 |
| `tv_error_limit` | 45,45,60 | 25,25,25 |
| `tv_iterm_decay_time` | 60,60,60 | 30,30,30 |
| `tv_iterm_decay_limit` | 35 | 0 (no cap) |
| `tv_hold_gain` | 40 | 25 |

The old I parked the nozzle at up to half its travel and took over a second to
return to centre after a stick move. `PG_THRUST_VECTOR_PROFILE` version bumped,
so TV profiles reset to the new defaults on update.

A TV axis that no mixer rule drives (`Stabilized TV Roll` on a pitch/yaw nozzle)
now outputs zero and builds no I. Thrust Vector Attitude Hold leaves that axis
free: with one free axis it holds only the direction of the thrust axis and
ignores rotation about it, so torque roll in a hang no longer turns the
pitch/yaw correction with the airframe. The main loop's ATTHOLD is unchanged.

## FBUS Mux FPGA (STM32F7X2M)

Boards with an iCE40 FPGA between the MCU and the servo/ESC outputs (FrSky
Vantac RF007 V3) get their own unified target, `STM32F7X2M`, for board designs
ending in `M` (e.g. `F7B5M`). Only this build carries the mux driver and its
bitstream; `STM32F7X2` is unchanged. The board identifier is `S7XM`.

- At boot the FC loads the bitstream over SPI, then sends the channel modes
  over a UART and checks the FPGA's echo. Arming is blocked
  (`MOTOR_PROTOCOL`) while the mux is configured but not ready.
- Resources: `FPGA_CS`, `FPGA_CRESET`, `FPGA_CDONE`, and `FBUS_MASTER_SEND`
  (GPIO high while the FBUS master transmits; available on every HAL build).
- Settings: `fpga_spi_bus`, `fpga_serial` (hardware), and
  `fbus_mux_ch1_mode` .. `fbus_mux_ch5_mode` = `PWM` / `FBUS` / `DSHOT`
  (`DSHOT` = bidirectional DShot passthrough, only on channels the bitstream
  bridges).
- CLI: `fpga` shows the state, mode word and bitstream; `fpga reload` and
  `fpga word <hex>` are diagnostics. `status` prints the mux state.
- MSP: `MSP2_WING_FBUS_MUX_CONFIG` (0x5F22) reads the channel count, the DShot
  channel mask, `fpga_serial`, the mux state, the mode word and, per channel,
  the configured mode and the mode in use. `MSP2_WING_SET_FBUS_MUX_CONFIG`
  (0x5F23) sets the channel modes, which apply after save and reboot.
  `MSP2_WING_SET_FBUS_MUX_OVERRIDE` (0x5F24) applies channel modes at once
  without saving them, e.g. FBUS on one output at a time to give XACT servos
  their Physical IDs. Like `MSP2_WING_SET_MODE_OVERRIDE` it is refused while
  armed, blocks arming while held (`OVERRIDE`), and lapses back to the saved
  modes unless refreshed (500-30000 ms). All three exist on `STM32F7X2M`
  only; other builds report them as unsupported.
- The bitstream leaves an FBUS output whose line is stuck (e.g. floating with
  nothing connected) out of the combined servo response, so it can no longer
  corrupt every device's answer, and takes it back once the line is idle.
- The bitstream is built for the RF007 V3's 26 MHz FPGA oscillator. A board
  with another oscillator frequency needs a bitstream built for it (the config
  UART tolerates about ±2 %).
- New PG `fbusMuxFpgaConfig` (1025). `fbusMasterConfig` version bumped for
  the send pin, so FBUS master settings reset to defaults on update.

## Servo Trims Never Move the Servo Center

Stepped `SERVO_TRIM_*` adjustments and AUTO TRIM used to rewrite the servo
center (`servo` mid). Min/max are offsets from the center, so every trim also
moved the end stops. They now write a saved per-servo trim instead
(`servoTrims` PG), added at the output on top of the center. The center and
the end stops set on the bench stay put.

- Output: `mid + limitTravel(scale * pos + trim)`, where `trim` is the saved
  trim plus the runtime trim from continuous (pot) `SERVO_TRIM_*`, limited
  together to 20% of the larger scale. The output stays inside min/max. Bus
  (SBUS/F.Bus) servos get the trim too, except a channel cloned from its PWM
  servo (`bus_servo_clone_pwm`): it sends the PWM servo's output, trim
  included, and trims skip it.
- Stepped `SERVO_TRIM_*`: the value is absolute (0 = no trim), read from the
  first servo the axis moves, and no longer re-baselined on every save. Each
  press gives exactly one step (40 ms debounce); holding repeats after 500 ms,
  every 50 ms. Only the first step of a press beeps. The axis stops as a whole
  when any of its servos reaches its trim limit.
- AUTO TRIM: the averaged output minus center (minus any pot trim) becomes the
  saved trim. Switching off before disarming restores the previous trims.
- `MSP_SERVO_TRIM` (233) appends one `S16` saved trim per servo after the
  runtime block, same order. Clients that read only the runtime block still
  work.
- `MSP2_WING_SET_SERVO_TRIM` (0x5F1D): `U8 servo` (same indexing as
  `MSP_SET_SERVO_CURVE`), `S16 trim` in us. Limited like every other way of
  setting it.
- CLI: `servo trim` lists the saved trims, `servo trim <servo> <us>` sets one.
  `diff`/`dump` print them after the `servo` lines.
- Trims already folded into a servo center by older firmware stay there; the
  saved trims start at 0.

## Tune Advisor Statistics

The FC measures, during plain rate flight, how the airframe answers the rate
loop, so the radio or Configurator can suggest tuning changes per axis
(`flight/tune_advisor.c`). It only measures; the advice rules live in the
clients. Flight behaviour is unchanged.

- Samples count only when armed, airborne, the body has rotated in the last
  2 s, and no ANGLE, ATT HOLD, TRAINER, GPS, failsafe, MANUAL or PASSTHROUGH
  layer is active. The PID loop is averaged into 100 Hz samples.
- Feed-forward match: gyro / setpoint for 40-200 deg/s requests with no
  surface saturated, at the delay (0-250 ms) with the best correlation.
  1.0 means F matches the airframe. Also split by request size and throttle.
- Full stick: saturation share and the rate reached against the rate asked.
- Stick releases: rebound as a fraction of the peak rate, the controller's
  counter-surface and the I-term at release.
- Statistics accumulate across flights. Two tunes are never mixed: editing the
  PID gains, master gains, I-term relax, PID mode or rates of the profile flown
  (RC adjustment, MSP write) starts them again, when arming or in flight.
  Switching to another PID or rate profile keeps them: the reply describes the
  profile with more data from the last flight and the gains it was measured on,
  whichever profile is active by then.
- `MSP2_WING_TUNE_ADVISOR` (0x5F18) reads one axis per request. Request:
  `U8 axis` (0 roll, 1 pitch, 2 yaw). Reply (48 bytes: one CRSF frame),
  payload v2: `U8 version, U8 flags` (bits 0-1 axis, bit 2 collecting),
  `U16 seconds`, then `U32 P | F << 10 | B << 20, U8 iterm_relax, U8 rc_rate`,
  `U16 ffCount, U8 ffGain x64, S8 ffCorr x100, U8 ffLagMs`,
  3 x `U8 gain x64, U16 count` by request (40-100, 100-200, 200+ deg/s),
  3 x `U8 gain x64, U16 count` by throttle (<30%, 30-60%, 60%+),
  `U16 fullCount, U16 fullSatCount, U8 fullRatio x100, U8 fullMaxRate`
  (10 deg/s steps), `U16 releases, U16 bigRebounds, U8 meanRebound x100,
  U8 meanOvershoot x64, U8 meanCounter x100, S16 meanIterm x1000`. Scaled
  values saturate at their byte's range, counts at 65535. Payload v1
  (65 bytes, snapshots 0.0.32 to 0.0.38) was 16-bit throughout.
- Request axis 3 for the profiles the statistics were measured on. Reply
  (6 bytes): `U8 version, U8 flags, U16 seconds` as above (axis bits 3),
  `U8 pid_profile, U8 rate_profile` (from 1). Firmware without it answers with
  an error.
- `MSP2_WING_TUNE_ADVISOR_CLEAR` (0x5F19) clears them.
- New messages only, so the API version is unchanged. Firmware without the
  feature answers 0x5F18 with an error.
- Built on targets with more than 128 KB flash (`USE_TUNE_ADVISOR`).

## Gentler GPS Nav Bearing Gain

`nav_bearing_kp` now defaults to 120 (1.2° of bank per degree of bearing
error) instead of 200, so LOITER, RTH and GPS rescue turn onto track more
gently. `nav_throttle` now defaults to 65 % instead of 60 %. `PG_GPS_NAV`
is bumped to version 1, so all `nav_*` settings reset
to their defaults on upgrade.

## Snap Relax for Pop Tops, Pinwheels and Snaps

Pop tops, pinwheels and snaps start with roll, pitch and yaw slammed in
together. The airframe stalls and autorotates past the commanded rate (2 to
2.5 times the roll setpoint in the logs), and the rate loop fought it: up to
35 % opposite aileron with the stick held full over, then the I-term it wound
up came back as a bump on the exit. Rotating the roll/pitch I-term with yaw
rate also carried roll I into pitch, because the aircraft yaws 100-200° on
the way through.

`updateSnapRelax()` in `flight/pid.c` detects a snap when the roll, pitch and
yaw sticks all pass `snap_relax_threshold` within `snap_relax_window` of each
other, so a slow build-up of the same inputs does not count. While all three
stay past the threshold, and fading out over `snap_relax_hold` after, roll and
pitch P and D are scaled down by `snap_relax_strength` only where they push
against the direction the stick was snapped in. I stops building up against
that direction, and the I-term rotation is paused. Feedback that helps the
rotation, F, B and yaw are unchanged. If the stick is reversed during the
fade, full feedback comes back.

New per-profile settings, in their own parameter group
(`PG_SNAP_RELAX_CONFIG`) so existing PID profiles are not reset:

| Setting | Range | Default |
| --- | --- | --- |
| `snap_relax_strength` | 0-100 % (0 = off) | 100 |
| `snap_relax_threshold` | 20-100 % stick | 60 |
| `snap_relax_window` | 0-1000 ms | 400 |
| `snap_relax_hold` | 0-1000 ms | 150 |

`MSP_PID_PROFILE` / `MSP_SET_PID_PROFILE` append the four values after the
level damping byte (u8 strength, u8 threshold, u16 window, u16 hold), taking
the reply from 65 to 71 bytes. Older clients omit them on set and leave the
settings untouched. New debug mode `SNAP_RELAX`: relax ×1000, active flag,
stick-crossing spread (ms), and roll, pitch, yaw deflection ×1000. New
blackbox header line `snap_relax`.

## MANUAL Full-Stick Throw Floor and I-Term Hold

MANUAL's throw is `Kf · rate`, so its authority at full stick is F times the
maximum rate. The F-gain floor (`PID_F_GAIN_MIN`) only covered half of that:
a low rate profile, or an in-flight `rc_rate` adjustment down to 1 (5 °/s),
still left MANUAL with almost no travel. `getManualDeflection()` in
`flight/setpoint.c` now takes the stick shape from the rates/expo curve,
normalised to full stick, and floors the full-stick throw at 30 %
(`MANUAL_MIN_THROW`). Above the floor the output is `Kf · rate`, unchanged.
With the default rates and F the floor is not reached (47 % roll and pitch,
66 % yaw).

While MANUAL or PASSTHROUGH drives the surfaces, the PID loop no longer
integrates I (`mixerStabilizationBypassed()` in `flight/mixer.c`, used by
`pidApplyMode1` in `flight/pid.c`). The gyro is not tracking the setpoint in
those modes, so I wound up and was released as a bump on switching back.
With a leveling mode also on, I decay is suspended and nothing bled it off.
I decay still applies while bypassed.

No setting or MSP changes.

## Default F 75 and B 35

The default F gain drops from 100 to 75 and the default B gain rises from 0
to 35 on every axis, in both the main PID profile (`pg/pid.c`) and the
thrust-vector profile (`pg/tv_pid.c`). The split cuts bounce-back at the end
of a roll or loop: B kicks the surface while the stick moves, including a
stopping kick as it returns to centre, so less steady F throw has to unwind.

Both parameter groups are version-bumped, so saved PID and thrust-vector
profiles reset to the new defaults on flashing. The PID profile version was
already 15, the 4-bit maximum, so it wraps to 0 (see the comment in
`pg/pid.c`).

MANUAL mode's throw is `Kf · rate`, so it drops by a quarter with F. With
the default rates (250 °/s roll and pitch, 350 °/s yaw), full stick now gives
about 47 % travel on roll and pitch (was 63 %) and 66 % on yaw (was 88 %).

No setting or MSP layout changes.

## TPA and GPS Speed Attenuation Also Scale F and B

Throttle attenuation (`fw_tpa_gain`, `fw_tpa_curve`) and GPS speed
attenuation (`fw_spa_*`) now scale F and B as well as P and D
(`pidApplyMode1` in `flight/pid.c`). F sets most of the surface deflection
for a commanded rate, so when prop wash or airspeed makes the surfaces more
effective, attenuating only P and D could not bring the achieved rate back
to the setpoint. I is still not scaled. ANGLE damping goes out through F, so
it follows the attenuation too.

The combined TPA x SPA factor is now floored at 25 % (`PID_ATTENUATION_MIN`),
so a curve point near zero, or both baselines at their minimum, can no longer
leave the surfaces without throw. The floor applies to P and D as well.

MANUAL (`pidGetFeedforward`) is deliberately not attenuated: it is the
bail-out mode, and `PID_F_GAIN_MIN` keeps it at least half travel at full
stick whatever the tune.

The MSP effective-gains reply now reports attenuated F and B.

No setting or MSP layout changes. With `fw_tpa_gain` and `fw_spa_gain` at
100 and no curve assigned (the defaults) nothing changes. Profiles with a TPA
or SPA curve, or a baseline other than 100, get lower roll and pitch rates
wherever the attenuation is below 100 %.

## ANGLE Engagement, Rate Cap and Damping (MSP API 22.13)

ANGLE mode (and the GPS and failsafe modes that share `angleModeApply` in
`flight/leveling.c`) no longer steps the rate command on engagement:

- The level target starts at the current attitude and moves toward the stick
  target no faster than the rate profile's full-stick rate. Engaging 49° off
  level used to ask for 196 °/s at once; the command now ramps in over about
  `1 / (angle_level_strength / 10)` seconds.
- The rate command is capped at the rate profile's full-stick rate for that
  axis (known issue L-6).
- New per-profile setting `angle_level_damping` (0-100 %, default 25)
  subtracts that fraction of the measured roll/pitch rate from the command.
  The damping reaches the surfaces through the rate PID's F term, so it scales
  with each airframe's tune. It also lowers the steady-state tracking rate by
  `1 / (1 + damping)`.

MSP: `MSP_PID_PROFILE` / `MSP_SET_PID_PROFILE` append one byte (damping,
percent). Older clients omit it and the stored value is left untouched. The
setting has its own parameter group (`PG_LEVEL_CONFIG`), so existing PID
profiles are not reset. The blackbox header gains `level_damping`.

## PARALYZE, STICK COMMANDS DISABLE, ALTHOLD and CALIB Removed

Four modes the Configurator already hid, or that never did anything, are
removed. No MSP payload or setting changes, so the API version is unchanged;
clients build their mode list from what the FC reports.

- PARALYZE (box permanent ID 45): gone, along with the sticky-mode logic in
  `fc/rc_modes.c` it was the only user of. `ARMING_DISABLED_PARALYZE` (bit
  17) is reserved and never set.
- STICK COMMANDS DISABLE (ID 51): gone. Stick arming and stick commands are
  always available when enabled in the usual way.
- ALTHOLD (ID 3): the box was defined but never offered and nothing acted on
  it. Flight mode bit 4 is reserved; CRSF no longer reports `ALTHOLD`.
- CALIB (ID 17): never offered; it only fed the accelerometer calibration
  check.

The box IDs stay in `boxId_e` as placeholders, so nothing renumbers. A saved
mode range on any of them is inert.

## HORIZON Removed (MSP API 22.12)

The HORIZON flight mode (`horizonModeApply` in `flight/leveling.c`) is
removed. ANGLE, ATT HOLD, TRAINER and the GPS modes are unchanged.

Every slot it used is reserved rather than reused or renumbered, so the MSP
and storage layouts do not move:

- Mode: box permanent ID 2 ("HORIZON") is no longer offered. A saved mode
  range on it is inert. `BOXHORIZON` stays in `boxId_e` as a placeholder.
- Flight mode bit 2 is reserved and never set.
- Adjustment function 46 (Horizon level gain) has no entry; a saved
  adjustment range on it does nothing.
- LED strip mode colour slot 1 (`LED_MODE_HORIZON`) is kept but never used,
  so the stored ANGLE and RESCUE colours stay at their indexes.
- CLI: `horizon_level_strength`, `horizon_transition`, `horizon_tilt_effect`
  and `horizon_tilt_expert_mode` are removed. Restoring an older diff reports
  them as unknown settings.
- MSP_PID_PROFILE keeps the byte after the ANGLE level limit: the FC sends
  zero and ignores what a client writes.
- Storage: the 4 bytes in `pidProfile_t` become `horizon_reserved`, same size
  and alignment, so `PG_PID_PROFILE` stays at v15 and saved profiles are kept.
- Blackbox header `levelPID` carries only the ANGLE level strength and limit.
- Telemetry (CRSF, LTM, iBUS, iBUS2) no longer reports a HORIZON mode.

The API minor goes to 22.12 only so clients can tell the mode is gone and
hide its settings; the payload is unchanged.

## AUTO HOVER Removed (MSP API 22.11)

The AUTO HOVER flight mode (`flight/autohover.c`) is removed, along with its
throttle assist and the rudder-travel widening the mixer applied while it
held. ATT HOLD and THRUST VECTOR ATTITUDE HOLD are unchanged.

Every slot it used is reserved rather than reused or renumbered, so the MSP
and storage layouts do not move:

- Mode: box permanent ID 58 ("AUTO HOVER") is no longer offered. A saved mode
  range on it is inert. `BOXAUTOHOVER` stays in `boxId_e` as a placeholder.
- Flight mode bit 9 is reserved and never set.
- Adjustment function 87 (Auto Hover gain) has no entry; a saved adjustment
  range on it does nothing.
- Debug mode 79 is `UNUSED_79`.
- CLI: `autohover_gain`, `autohover_max_angle`, `autohover_max_rate`,
  `autohover_roll_deadband`, `autohover_throttle_assist_gain`,
  `autohover_throttle_assist_max` and `autohover_throttle_assist_trigger_ms`
  are removed. Restoring an older diff reports them as unknown settings.
- MSP_PID_PROFILE keeps the 9 bytes (4 after the master gains, 5 after the
  ATT HOLD max rate): the FC sends zeros and ignores what a client writes.
- Storage: the 10 bytes in `pidProfile_t` become `autohover_reserved`, same
  size and alignment, so `PG_PID_PROFILE` stays at v15 and saved profiles
  are kept.
- CRSF flight mode text no longer reports `AUTOHOVER`.

The API minor goes to 22.11 only so clients can tell the mode is gone and
hide its settings; the payload is unchanged.

## GPS Speed Attenuation (MSP API 22.10)

A second gain attenuation next to TPA, driven by GPS speed instead of
throttle (`src/main/flight/speed_atten.c`). It scales P and D, multiplied
with TPA, so a tune that is right at cruise does not oscillate in a fast
dive with the throttle closed. The shape mirrors `fw_tpa_gain` /
`fw_tpa_curve`: a baseline gain times a curve from the shared gain-curve
pool, evaluated at `speed / fw_spa_speed_max`.

- CLI (per PID profile, not on targets without GPS): `fw_spa_gain` (25-200 %,
  default 100), `fw_spa_curve` (0-8, default 0 = off), `fw_spa_speed_max`
  (10-600 km/h, default 150).
- Speed is 3D speed where the receiver reports it (u-blox), otherwise ground
  speed. It is low-passed at 1 Hz. GPS speed is not airspeed; wind shifts it.
- No fix: SPA holds its last scale for 3 s, then eases back to 100 % at
  20 %/s. When SPA engages (first fix, fix regained, profile change) it eases
  onto the curve at the same rate.
- Storage: new `PG_FW_SPA_CONFIG` (one entry per PID profile), so existing
  PID profiles are kept.
- MSP: 4 bytes appended to MSP_PID_PROFILE / MSP_SET_PID_PROFILE (gain U8,
  curve U8, speed_max U16). MSP2_WING_EFFECTIVE_PID_GAINS payload v3 appends
  the SPA scale (U32, centi-percent), filtered speed (U16, 0.1 km/h) and an
  enabled flag (U8); P and D effective gains now include SPA.
- Blackbox: header `fw_spa` (gain, curve, speed_max) and debug mode
  `GAIN_ATTEN`: [0] TPA x1000, [1] SPA x1000, [2] filtered speed 0.1 km/h,
  [3] raw GPS speed cm/s, [4] GPS fix.

## Minimum F Gain of 50

MANUAL mode moves the surfaces by the F-term alone (`getManualDeflection()`
in `src/main/flight/setpoint.c`), so an F gain of 0 left MANUAL with no
surface movement at all. Roll, pitch and yaw F gain now have a floor of 50
(`PID_F_GAIN_MIN` in `src/main/flight/pid.h`), which at 400 deg/s rates still
gives half surface travel at full stick.

The floor applies to the CLI (`roll_f_gain`, `pitch_f_gain`, `yaw_f_gain`),
in-flight adjustments and `MSP_SET_PID_TUNING`. A profile saved below 50 is
raised to 50 when the config loads. The default (100) is unchanged. Thrust
Vector F gains do not drive MANUAL and can still be 0.

## Accelerometer-Fused Altitude and Vario

Altitude and vario now come from a vertical inertial estimator
(`src/main/flight/alt_fusion.c`, wired in `src/main/flight/position.c`): a
third-order complementary filter, the same structure as INAV's position
estimator and ArduPilot's AP_InertialNav. The earth-frame vertical
acceleration carries the short term; the baro (or GPS altitude on boards
without one) pulls altitude, velocity and an accelerometer-bias estimate back
in over a time constant. Vario no longer lags behind a filtered baro
derivative, which is what GPS nav altitude hold, telemetry vario and Blackbox
all read.

If the altitude measurement drops out (a GPS-only board losing its fix), the
estimate coasts on the accelerometer for 5 s, then reports itself invalid and
holds the last altitude with zero vario. Before, altitude read 0.

Vertical acceleration is clipped at about 3 g and the learned bias at
2 m/s^2, so a snap or a momentarily lost attitude estimate cannot run the
estimate away.

Without an accelerometer, altitude and vario are the filtered measurement and
its derivative, as before.

New settings (CLI):

- `position_fusion_baro_tc` (20 = 2.0 s) and `position_fusion_gps_tc`
  (40 = 4.0 s): how long the accelerometer is trusted over each measurement,
  in 0.1 s. Longer gives a smoother estimate but slower correction.

Fixes in the same code:

- GPS altitude was never used on the default `position_alt_source`: the test
  was `source & ALT_SOURCE_DEFAULT`, and `ALT_SOURCE_DEFAULT` is 0. A board
  without a baro had no altitude at all unless the source was set to GPS
  only.
- `position_gps_min_sats` default 12 -> 6, matching `nav_min_sats`. At 12,
  GPS altitude was unavailable on most fixes.
- Recorded ground offsets are flagged explicitly instead of testing the offset
  against 0.0, which a baro zeroed at calibration can legitimately average to.

`DEBUG_ALTITUDE` fields are now: 0 altitude, 1 vario, 2 measured altitude,
3 measured (derivative) vario, 4 baro altitude, 5 GPS altitude, 6 vertical
acceleration (cm/s^2), 7 accelerometer bias (cm/s^2).

## GPS Nav Dead Reckoning

LOITER and RTH now ride through short GPS dropouts
(`src/main/flight/gps_nav.c`). Every GPS task tick with a good fix records the
position, ground speed, course and IMU heading. When the fix drops out, the
position is carried forward at the last ground speed along a course turned by
the IMU heading change since, for up to 5 s. Only after that does nav report the
mode unavailable and ease the wings level. Before this, a single bad frame or a
satellite lost in a bank dropped guidance, and telemetry reported
"loiter/RTH unavailable", for as long as the blip lasted.

Nav health still needs a 3D fix and `nav_min_sats`, the same on every GPS
provider (UBLOX, NMEA, CRSF, FBUS, MSP); it does not use HDOP or receiver
accuracy, which CRSF and FBUS don't supply. While the estimate is fresh, one
satellite under `nav_min_sats` (never under 4) is still accepted, so a count on
the threshold no longer flips nav in and out.

Two fixes in the same code:

- Switching LOITER or RTH on during a dropout used to leave nav inactive
  (flying level at `nav_throttle`) until the switch was cycled. Nav now
  engages and captures its target once the position is usable. Loiter still
  holds the altitude from the moment the switch was flipped.
- RTH switched on with no recorded home no longer steers toward latitude and
  longitude 0,0; it flies level instead (home is only recorded at arming).

Nav altitude hold now needs a real altitude estimate (`hasEstimatedAltitude()`
in `src/main/flight/position.c`). Without a baro, and with GPS altitude not
passing `position_gps_min_sats` (default 12), the estimate reads 0, which the
altitude hold took as far below its target and answered with full nose-up.
Nav now holds level pitch until an estimate exists; loiter engaged without one
holds the first real altitude it gets.

The `nav_min_sats` default drops from 8 to 6 (`src/main/pg/gps_nav.c`), in line
with INAV's `gps_min_sats`. 8 left a single-satellite margin over a typical
9-10 satellite fix at arming, and a banked wing easily loses two or three.
Saved configurations keep their value; set `nav_min_sats = 6` to take the new
default on an existing model.

## I-Term Relax Score (MSP API 22.9)

The per-axis I-term relax cutoff is replaced by an **I-term relax** score,
1-10, default 5, where higher means more relax, so less bounce-back after a
fast stick move (`src/main/pg/pid.h`, `src/main/flight/pid.c`). The firmware turns the
score into the relax filter cutoff through one table in
`pidItermRelaxCutoff()`:

| Score | 1 | 2 | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
|---|---|---|---|---|---|---|---|---|---|---|
| Cutoff (Hz) | 50 | 30 | 20 | 15 | 10 | 8 | 7 | 6 | 5 | 3 |

Score 5 is the previous 10 Hz default, and 5-9 cover the 10-5 Hz range wing
pilots tune in. The CLI, MSP, adjustment functions and blackbox all carry the
score, so every tool shows the same number in the same direction.

- CLI: `iterm_relax_cutoff` / `tv_iterm_relax_cutoff` become `iterm_relax` /
  `tv_iterm_relax` (three values, 1-10). Out-of-range values are clamped.
- MSP: same byte positions in MSP_PID_PROFILE and MSP2_WING_TV_PID_CONFIG,
  now the score.
- Adjustment functions 120-125 are `ITERM_RELAX_ROLL`/`_PITCH`/`_YAW` and
  `TV_ITERM_RELAX_*`, range 1-10.
- Blackbox header `iterm_relax_cutoff` becomes `iterm_relax`.
- `PG_PID_PROFILE` v15, `PG_THRUST_VECTOR_PROFILE` v5 (profiles reset).

`iterm_relax_level` is unchanged. Pilot-facing tools show the score as I-Term
Relax in the Flight Feel panel.

## I-Term Relax Always On, Level in MSP (MSP API 22.8)

I-term relax (bounce-back suppression) is always on for roll, pitch and yaw
in both the main and thrust-vector loops. `iterm_relax_type` and
`tv_iterm_relax_type` (OFF/RP/RPY) are removed: a fixed-wing always wants
relax on every axis (`src/main/flight/pid.c`, `src/main/flight/tv_pid.c`).
A CLI diff that sets `iterm_relax_type` now reports an unknown setting; drop
that line.

`iterm_relax_cutoff` (Hz, 1-100, default 10) is the per-axis tuning value:
lower suppresses more bounce-back after a stick move, higher keeps more I
through sustained high-rate turns. Out-of-range CLI or MSP values are
clamped on profile load. `iterm_relax_level` is unchanged.

MSP_PID_PROFILE now carries `iterm_relax_level` (three bytes where the type
byte was), so the main-loop level is no longer CLI-only.
MSP2_WING_TV_PID_CONFIG drops its type byte. The blackbox header replaces
`iterm_relax_type` with `iterm_relax_level`.

New per-axis adjustment functions for the cutoff:
`ITERM_RELAX_CUTOFF_ROLL`/`_PITCH`/`_YAW` (120-122) and
`TV_ITERM_RELAX_CUTOFF_ROLL`/`_PITCH`/`_YAW` (123-125).

`PG_PID_PROFILE` v14 and `PG_THRUST_VECTOR_PROFILE` v4, so PID and TV
profiles reset to defaults.

## Per-Axis I-Term Decay Time (MSP API 22.7)

`iterm_decay_time` and `tv_iterm_decay_time` are now set per axis (roll,
pitch, yaw), in the same 0.01 s units and 1-100 range, default `60,60,60`
(`src/main/pg/pid.h`, `src/main/flight/pid.c`, `src/main/flight/tv_pid.c`).
Yaw is the axis a 3D pilot is most likely to want different, for example a
longer memory for rudder lock in knife-edge and hover while roll stays free.
`iterm_decay_limit` stays a single value.

The CLI takes three values (`iterm_decay_time = 40,40,70`). Array settings
are not range-checked by the CLI, so out-of-range values are clamped when the
profile loads.

MSP_PID_PROFILE and MSP2_WING_TV_PID_CONFIG carry three bytes where they
carried one. `PG_PID_PROFILE` v13 and `PG_THRUST_VECTOR_PROFILE` v3, so PID
and TV profiles reset to defaults again.

The adjustment functions are per axis too, replacing 114/115 from API 22.6:
`ITERM_DECAY_TIME_ROLL`/`_PITCH`/`_YAW` (114-116) and
`TV_ITERM_DECAY_TIME_ROLL`/`_PITCH`/`_YAW` (117-119). A 22.6 adjustment range
on 115 (TV decay) now tunes main-loop pitch decay.

## Thrust Vector Gain Curves (MSP API 22.7)

The thrust-vector loop's master gain can now be shaped by a gain curve per
axis, like the main loop: `tv_gain_curve` (0 = none, 1-8 = a slot of the
shared gain-curve pool) scales `tv_master_gain` by |stick deflection|
(`src/main/pg/tv_pid.h`, `src/main/flight/tv_pid.c`). Both loops evaluate the
curve through `pidGetGainCurveScale()` in `src/main/flight/pid.c`. As with
`tv_master_gain`, the curve scales the TV loop's F term too.
MSP2_WING_TV_PID_CONFIG appends three bytes for it.

The main loop's `gain_curve` also gets a CLI entry (`gain_curve = 0,0,0`); it
was MSP-only before, so it was missing from `diff`.

## I-Term Decay Time in 0.01 s, Capped at 1 s (MSP API 22.6)

`iterm_decay_time` and `tv_iterm_decay_time` are now in 0.01 s units with a
range of 1-100 (0.01-1.00 s). The default stays 0.6 s, now stored as `60`
(`src/main/pg/pid.h`, `src/main/flight/pid.c`, `src/main/flight/tv_pid.c`).
This time constant sets how long the rate loop remembers a disturbance: longer
feels more locked, shorter feels freer. 3D pilots typically want less than the
default, so the finer steps are in the range they tune in. Above about 1 s the
rate loop starts to feel like attitude hold, which is ATTHOLD's job, so the
range stops there. `0` no longer means "decay off" (unlimited lock); MSP writes
outside the range are clamped.

The meaning of the stored byte changed, so the PID profile (`PG_PID_PROFILE`
v12) and the thrust-vector profile (`PG_THRUST_VECTOR_PROFILE` v2) reset to
defaults on upgrade. A CLI diff from older firmware that sets
`iterm_decay_time` must be multiplied by 10 before it is restored (an old `4`
is now `40`). Otherwise it is read as a tenth of the intended time.

New adjustment functions `ITERM_DECAY_TIME` (114) and `TV_ITERM_DECAY_TIME`
(115) tune the value in flight, in the same 0.01 s units.

## AUTOHOVER Yaw Authority

While AUTOHOVER is holding, the stabilised-yaw mixer input (`mixer input SY`)
no longer caps rudder travel at its `rate` (`src/main/flight/mixer.c`,
`src/main/flight/autohover_authority.h`). The mixer applies a mixer input's
`rate` after clamping the input, so a cruise setting such as `SY` rate 350 was
a hard 35% travel ceiling in a prop hang, where the yaw correction is the axis
that saturates first. With this change the clamp on that input is widened by
`1000 / |rate|` only while AUTOHOVER is holding, so `rate` still acts as the
same gain (the linear behaviour is unchanged) but the input now travels until
the output reaches the limit `min`/`max` define (full travel by default). Servo
travel limits still apply. Rates of 0 or of 1000 and above are unaffected, so
the change can only add authority, never remove it.

There is no new setting and no configuration change: every other flight mode,
PASSTHROUGH and MANUAL are unchanged. A pilot who deliberately set a low `SY`
rate to limit rudder travel in hover should set `min`/`max` on that input
instead, which are still honoured. The yaw I-term anti-windup now engages at the
widened clamp during a hold, so it winds up further before it is held.

## FBUS GPS Satellite Count

FBUS GPS sensors that report the FrSky GPS satellite-count app ID range
`0x0860`-`0x086F` now feed the real satellite count into `gpsSol.numSat`
(`src/main/drivers/fbus_sensor.c`). Older FBUS GPS sensors that do not send
that value report `0` satellites, so RTH, Loiter, GPS Rescue and other
minimum-satellite checks are not satisfied by a guessed count. Users who accept
that risk can set the CLI-only `gps_fbus_assumed_sats` value to provide an
assumed satellite count for older FBUS GPS sensors; real sensor data always
overrides the assumed value when the satellite-count app ID is present.


## Telemetry Status Words

Two new telemetry sensors carry the flight controller's status as packed
bitfields, so a radio script can decode many flags from one sensor slot
(`src/main/telemetry/status.h`, `src/main/telemetry/status.c`):

| ID | Sensor | S.Port | CRSF | Rate |
|---|---|---|---|---|
| 120 | `SYSTEM_STATUS` | `0x5140` | `0x1230` | 100 ms |
| 121 | `SYSTEM_CONFIG` | `0x5141` | `0x1231` | 500 ms |

`SYSTEM_STATUS` holds live state: armed, airborne, motors running, main and
backup RX link, backup RX in control, failsafe phase, GPS fix and GPS health,
LOITER/RTH switched on but unable to fly, battery state, control surfaces at
their mixer limit, gyro overflow, ACC not calibrated, Configurator test
override active, a flight aid holding, autotrim state, Blackbox logging, and
logic conditions 1-4.

`SYSTEM_CONFIG` holds slower state: PID, rates, battery and TV profile
numbers, unsaved settings, save in progress, reboot required, beeper on,
ACC/baro/mag/GPS present, backup RX configured, Blackbox full, and RPM
telemetry present.

The radio Lua decodes by bit position, so a layout change needs a matching Lua
update. Bit 31 is never set because S.Port sends a signed value.

This is a hard cut. These sensors are removed, and their IDs are free for reuse:

- 90 `ARMING_FLAGS` (the ARMED bit is in `SYSTEM_STATUS`)
- 95-98 `PID_PROFILE`, `RATES_PROFILE`, `BATTERY_PROFILE`, `LED_PROFILE`
- 118 `TV_PROFILE`
- 119 `GPS_FIX_TYPE`

`FLIGHT_MODE` (89) is plain `flightModeFlags` again. Bit 15 ("GPS mode
unavailable") and the requested-mode bit that came with it are gone; that state
is the `NAV_BLOCKED` field of `SYSTEM_STATUS`. Models that had the removed
sensors selected need `SYSTEM_STATUS` and `SYSTEM_CONFIG` selected instead. The
Jeti EX Bus arming-flag and profile values are unchanged.

`telemetry_sensors` now defaults to the sensors the Wingflight Lua suites read,
instead of none (`src/main/pg/telemetry.c`). It is the same list, in the same
order, that the Ethos suite's "Default" button writes:

```
set telemetry_sensors = 3,4,5,6,15,43,50,52,58,59,60,89,91,99,120,121,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0
```

New and reset configs also have telemetry on (`FEATURE_TELEMETRY`, all targets,
`src/main/pg/feature.c`) and CRSF telemetry in custom mode
(`crsf_telemetry_mode = CUSTOM`, `src/main/pg/telemetry.c`), which the Lua
suites decode. Native CRSF telemetry (standard battery, attitude and GPS
frames) is still available by setting `crsf_telemetry_mode = NATIVE`.

SmartFuel now defaults to current mode (`smartfuel = CURRENT`,
`src/main/pg/battery.c`). With no current sensor, or no pack capacity set, it
falls back to its voltage estimate. SmartFuel stays inactive until a battery
voltage source is set, but the saved mode is no longer cleared to OFF when
there isn't one, so the default survives first setup
(`src/main/sensors/smartfuel.c`).

Saved configs keep their current settings; only new or reset configs get
these defaults.


## Bus Servo Speed Limit

The servo `speed` limit on bus servos (SBUS and F.Bus output) now steps by the
real time since that output's previous frame. It used the PID loop time
instead, while running only once per output frame, so bus servos with a speed
set moved far slower than configured (about 20x at the default 50 Hz SBUS
rate on a 1 kHz loop). SBUS and F.Bus output also keep separate speed-limit
state now, so running both no longer steps it twice
(`src/main/drivers/sbus_output.c`, `src/main/drivers/fbus_master.c`). Bus
servos with a speed limit set will now move at the configured speed.

The default bus servo scale (`rneg`/`rpos`) is now 500, as for PWM servos,
instead of 1000. With the ±500us bus servo travel limits, 1000 reached full
travel at half stick and the rest of the stick did nothing. Only new or reset
configs get the new default; saved bus servos keep their scale, so set Scale
neg/pos to 500 on the Servos tab (`src/main/pg/bus_servo.h`).


## Removed Protocols

The following receiver and telemetry protocols are no longer compiled in
(`src/main/target/common_pre.h`):

- RX: ImmersionRC GHOST (`USE_SERIALRX_GHST`, and with it `USE_TELEMETRY_GHST`),
  CPPM (`USE_PPM`) and parallel PWM (`USE_PWM`).
- Telemetry: FrSky Hub (`USE_TELEMETRY_FRSKY_HUB`), MAVLink
  (`USE_TELEMETRY_MAVLINK`) and LTM (`USE_TELEMETRY_LTM`).

FrSky SmartPort telemetry is kept because F.PORT, F.PORT2 and FBUS telemetry
and MSP over telemetry depend on it. MSP RX is also kept.

The source files, the `serialrx_provider` values, the `FEATURE_RX_PPM` and
`FEATURE_RX_PARALLEL_PWM` bits and the serial port function bits are unchanged,
so IDs stay stable. `FEATURE_RX_PPM` and `FEATURE_RX_PARALLEL_PWM` are cleared
at boot (`src/main/config/config.c`). The `resource PWM` pins and the
`input_filtering_mode` CLI setting are no longer available. A port still set to a removed telemetry function
stays configured but idle. A `serialrx_provider` still set to GHST leaves the
receiver unconfigured. The FrSky Hub CLI settings (`frsky_default_lat`,
`frsky_default_long`, `frsky_gps_format`, `frsky_unit`, `frsky_vfas_precision`)
and `mavlink_mah_as_heading_divisor` are no longer available.


## 24-Channel F.Bus (MSP API 22.5)

### Output

Bus output channel counts are set per output:

| Setting | Values | Default | Frame |
|---|---|---|---|
| `fbus_master_channels` | `8`, `12`, `16`, `24` | `24` | 8 -> 8-channel, 12/16 -> 16-channel, 24 -> 24-channel F.Bus frame |
| `sbus_out_channels` | `8`, `12`, `16` | `16` | Always the 16-channel SBUS frame (there is no 24-channel SBUS frame) |

Channels past the count are sent at center. The two digital channels (CH17-18)
are only sent with a count of 16 (`src/main/drivers/fbus_master.c`,
`src/main/drivers/sbus_output.c`).

Bus servos go from 18 to 24 (`BUS_SERVO_CHANNELS`), so servos are now S1-S32
and `MSP_STATUS` reports 6 more servos. Bus servo N is always channel N on the
wire.

Mixer output numbers used before this change do not move, so saved mixer
rules, CLI diffs and backups keep their meaning: 1-26 are S1-S26, 27-30 are
M1-M4, and the new bus servos S27-S32 are outputs 31-36
(`src/main/flight/mixer.h`).

`MSP_MIXER_CONFIG` appends the SBUS count, the F.Bus count and the count the
configured bus outputs drive (the larger if SBUS and F.Bus are both set up, 0
with none). SBUS and F.Bus output can run at the same time.
`MSP_SET_MIXER_CONFIG` accepts the SBUS and F.Bus counts as two optional
trailing bytes.

The 16-channel F.Bus frame used to fill the CH17-18 flag bits from past the end
of its channel array. It now sends bus servos 17 and 18 as those two digital
channels, on at 1500us and above.

### Input

RC channels go from 18 to 24 (`MAX_SUPPORTED_RC_CHANNEL_COUNT`), so a
24-channel F.Bus receiver delivers CH19-24. Other receivers are unchanged.
`MSP_RC` and `MSP_RXFAIL_CONFIG` report up to 24 channels, modes and
adjustments can use AUX channels up to CH24, and `rxfail` accepts channels up to
23. Saved failsafe settings for CH1-18 are kept.

Mixer inputs CH19-CH24 are added after the thrust-vector inputs (input numbers
30-35), so existing input numbers do not move. The mixer's input mapping is
now 64-bit to fit them (`src/main/flight/mixer.c`).

The backup receiver's F.Bus/F.Port2 decoder accepts the 8-, 16- and
24-channel frames, like the main receiver
(`src/main/drivers/rx_input_backup_fbus.c`). A backup provider's `update()`
now returns how many channels the decoded frame carried. When the backup
receiver takes over, channels its latest frame does not carry (for example
CH19-24 from a 16-channel backup frame) go to stick center (`rc_center`)
instead of dropping to minimum (`src/main/drivers/rx_input_backup.c`). A mode
or switch on those channels therefore moves to its middle position on
takeover. `MSP2_WING_RX_INPUT_BACKUP_STATUS` reports a backup value for every
main RX channel, center for the ones the backup does not carry. F.Port (v1)
stays at 16 + 2 channels on both receivers: its frame has no 24-channel form.


## Memory Usage

SmartPort keeps its sensor catalogue in flash and reserves runtime state only
for the 40 configurable sensor slots, plus the extra GPS coordinate and
adjustment-value entries. This reduces the sensor table's RAM allocation from
3,000 to 1,680 bytes on STM32 targets. Sensor IDs, encodings and configurable
intervals are preserved. See `src/main/telemetry/smartport.c`.

CRSF also keeps its native and custom sensor catalogues in flash. The two
modes share runtime storage for 40 configured sensors plus the custom discovery
marker, reducing their sensor arrays from 3,760 to 1,640 bytes on STM32 targets
(plus a runtime entry count). Native packets, custom discovery and sensor
encodings are preserved. See `src/main/telemetry/crsf.c`.

The SmartPort longitude flag now uses an unsigned shift, avoiding signed-shift
undefined behaviour while keeping the same transmitted bits.

## Flight Performance

Airborne detection now requires at least 10% pilot roll or pitch input with
at least 15 degrees/second gyro response in the same direction for 250 ms
continuously. Each axis and direction qualifies independently. Arming alone,
static tilt, yaw steering, motor output and altitude do not establish flight.
Once detected, flight is latched until disarm, preserving full attitude
correction through hands-off flight and motor-off glides. Ground reduction
therefore returns on disarm, not automatically after landing while armed.
The existing armed GPS-rescue/failsafe override and hands-on detection remain.
Normal rate/manual behavior and TRAINER are unchanged. ANGLE/HORIZON, ATT HOLD,
TV hold and AUTO HOVER retain their existing airborne-based correction policy.
Debug AIRBORNE indexes 3 and 5 now show roll/pitch response duration in ms.
These initial thresholds need bench/flight validation: hand movement can
imitate a response, and flight without a qualifying input remains undetected.
See `src/main/flight/airborne.c`.

TRAINER now keeps normal rate-mode I-term decay independently on roll and pitch
until its envelope limiter changes that axis's rate command. Stronger pilot
input back into the envelope also retains normal decay. Active limiting still
suspends decay to sustain correction (`src/main/flight/trainer.c`,
`src/main/flight/pid.c`). Mode exit and profile reload clear limiter state.


ANGLE and TRAINER now support independent roll and pitch limits per PID profile
(`src/main/flight/leveling.c`, `src/main/flight/trainer.c`). Explicit roll limits
use 10–90° and pitch limits 10–75°, matching SAFE's documented configuration
ranges. ANGLE commands attitude and self-levels; TRAINER retains rate control
with envelope limiting and no self-leveling. This does not change the trainer's
prediction algorithm or airborne detection, and is not stall protection.

New CLI settings: `angle_roll_limit`, `angle_pitch_limit`,
`acro_trainer_roll_limit`, `acro_trainer_pitch_limit`. Zero inherits the existing
`angle_level_limit` / `acro_trainer_angle_limit`; positive values below 10 are
effectively 10. Inherited legacy values remain unchanged, including pitch limits
above 75°. The new PG_ATTITUDE_LIMITS array preserves existing PID-profile
storage and participates in profile copy/reset. MSP API 22.4 appends four U8
values to PID_PROFILE in ANGLE roll/pitch, TRAINER roll/pitch order. Older writes
leave them intact; updated clients expose the independent controls. The ANGLE
limits also apply to the shared leveling path used by HORIZON and GPS navigation.


Fixed-wing cross-axis relax is added for normal stabilization. When enabled,
yaw/rudder command can attenuate roll and/or pitch P and D feedback, and slow
the I accumulation (the I output itself is not scaled), so rudder-induced
coupling is not held artificially flat. The feature is
configured by `cross_axis_relax_strength`,
`cross_axis_relax_pitch_strength`, `cross_axis_relax_level`, and
`cross_axis_relax_cutoff`, and defaults to off.

The decimator is changed to use a Bessel filter (#287). It should give more
consistent D-term reaction on transients.

PID Mode 4 is introduced for testing new features (#293). The current default
PID Mode 3 is maintained for backward compatibility.

`nav_loiter_direction` now orbits the way it says. Loiter and RTH steered the
wrong way round the target (`CW` orbited anticlockwise and the other way
round). If you set the opposite value to get the direction you wanted, swap it
back after updating.

GPS LOITER and RTH reworked after a flight log showed wide, full-bank orbits
and a steady descent (`src/main/flight/gps_nav.c`):

- **Altitude gain was 10x too weak.** `nav_altitude_kp` was applied as
  decidegrees per meter, so the documented 1.0 deg/m default gave 0.1 deg/m:
  25 m below the RTH altitude commanded only 2.5 deg of nose-up. It now gives
  the documented degrees per meter. Anyone who raised `nav_altitude_kp` to
  compensate should divide it by 10. New `nav_altitude_kd` (default 200, 2.0
  deg of pitch per m/s of climb rate) damps the now-stronger correction.
- **Orbit guidance.** The two-phase approach/tangent logic had no correction for
  distance from the circle, so an aircraft that could not turn as tight as
  `nav_loiter_radius` circled at full bank on its own turn radius. The desired
  track is now a vector field that converges onto the circle, plus a
  feedforward of the bank needed to follow the circle at the current GPS ground
  speed. The bank command is slew-limited to 45 deg/s (bank reversals were
  logged at over 400 deg/s). Default `nav_loiter_radius` raised from 75 to
  100 m; existing configs keep their stored value.
- **Turn coordination.** Nav left yaw in rate mode with a zero setpoint, so the
  yaw PID held about 10% rudder against every nav turn. LOITER/RTH now add the
  coordinated-turn yaw rate (g*sin(bank)*cos(pitch)/ground speed) to the yaw
  setpoint (`src/main/flight/leveling.c`). New `nav_turn_coordination`, percent,
  default 100, 0 disables.
- **Throttle.** New `nav_throttle`, percent, default 60. Switch LOITER/RTH and
  the failsafe GPS-rescue phase now all fly at it, once the in-flight latch has
  set (`src/main/flight/mixer.c`, `src/main/flight/failsafe.c`). Failsafe
  landing and drop still use `failsafe_throttle`.
- Arming is now blocked while the LOITER switch is on, as it already was for
  RTH (`src/main/fc/core.c`).
- The blackbox header logs the nav settings as `gps_nav`.

`MSP2_WING_GPS_NAV_CONFIG` / `MSP2_WING_SET_GPS_NAV_CONFIG` append
`nav_altitude_kd` (U16), `nav_throttle` (U8) and `nav_turn_coordination` (U8).
Clients that send only the original fields leave them unchanged.

## Configuration Changes

The shared roll/pitch stick deadband (a helicopter "cyclic" leftover) is split
into independent `roll_deadband` and `pitch_deadband` CLI settings, alongside
the existing `yaw_deadband`. The CLI name `deadband` is gone. The
`rcControlsConfig` PG version is bumped (1 -> 2), so all its settings
(`rc_center`, `rc_deflection`, throttle range, deadbands, smoothness,
thresholds) reset to defaults on upgrade. The blackbox header `deadband` is
replaced by `roll_deadband` and `pitch_deadband`.

Added airborne re-arm grace settings `rearm_grace_seconds` and
`rearm_min_armed_seconds`. After the aircraft has been armed for the minimum
time and has latched in-flight state, an accidental disarm opens a short re-arm
window where only throttle and angle arming checks are ignored; all hard safety
checks still apply.

The fixed-wing I-term decay settings are renamed from
`error_decay_time_cyclic` / `error_decay_limit_cyclic` to
`iterm_decay_time` / `iterm_decay_limit`. The old CLI names remain accepted
as aliases for compatibility with existing dumps. MSP byte layout is unchanged.

Added `cross_axis_relax_strength`, `cross_axis_relax_pitch_strength`,
`cross_axis_relax_level`, and `cross_axis_relax_cutoff` PID profile settings.

`master_gain` now scales only the stabilizing P/I/D terms. Feedforward (`F`)
is no longer scaled by `master_gain`, keeping F as a separate command-response
tuning parameter while master gain remains focused on loop authority.

Fixed-wing throttle PID attenuation (`fw_tpa_breakpoint` / `fw_tpa_rate`) is
replaced by `fw_tpa_gain` and `fw_tpa_curve`, mirroring `master_gain` /
`gain_curve`: `fw_tpa_gain` is a baseline percent scale (100 = unscaled), and
`fw_tpa_curve` is an optional index (0=off, 1..`GAIN_CURVE_COUNT`) into the
same shared gain-curve pool used by per-axis `gain_curve`, further scaling
`fw_tpa_gain` by throttle instead of |stick deflection|. This allows a
non-linear attenuation shape instead of the previous fixed linear ramp.
Existing PID profiles are reset to defaults on upgrade.

Added `model_type` to `mixerConfig_t` (`REGULAR_AIRPLANE` / `FLYING_WING` /
`V_TAIL_AIRPLANE` / `DELTA_WING` / `RUDDER_ELEVATOR_TRAINER` / `CUSTOM`).
This is descriptive metadata only -- the firmware does not read it or change
mixer behavior based on it. It exists so the configurator can show a
simplified mixer view for named airframes and reserve the full raw rule
editor for `CUSTOM`. Defaults to `REGULAR_AIRPLANE` on upgrade, matching the
default mixer rule set.

Removed `tail_rotor_mode` (and the `TAIL_MODE_VARIABLE` / `TAIL_MODE_MOTORIZED`
/ `TAIL_MODE_BIDIRECTIONAL` enum) from `mixerConfig_t`. This was a legacy
helicopter tail-rotor setting with no meaning for wingflight's fixed-wing
mixer. The RPM filter and motor code that used to key off it (selecting the
"tail motor" for RPM-based notch filtering, and deriving a synthetic tail
frequency from the main motor via a gear ratio when there was no separate
tail motor) now just checks whether a second motor is configured
(`getMotorCount() > 1`), so genuine dual-motor airframes keep independent
per-motor RPM notch filtering without a manual mode switch. Because removing
the field shifts `model_type` into `tail_rotor_mode`'s old byte offset,
`mixerConfig` PG version is bumped (1 -> 2) this time, so `model_type` resets
to its default on upgrade instead of being overlaid with the old
`tail_rotor_mode` byte.

Renamed the "main/tail" (main rotor / tail rotor) naming leftover from this
firmware's helicopter origins to "motor1/motor2" throughout, since it's
generic per-motor RPM/gear-ratio handling now, not heli-specific:

- CLI: `main_rotor_gear_ratio` -> `motor1_gear_ratio`,
  `tail_rotor_gear_ratio` -> `motor2_gear_ratio`. MSP wire layout (2x U16
  pairs in `MSP_MOTOR_CONFIG`/`MSP_SET_MOTOR_CONFIG`) is unchanged, only the
  field names changed -- not a breaking wire change.
- Internal: `getMainGearRatio()`/`getTailGearRatio()` ->
  `getMotor1GearRatio()`/`getMotor2GearRatio()`; `getHeadSpeed()`/
  `getHeadSpeedf()`/`getTailSpeed()`/`getTailSpeedf()` ->
  `getMotor1Speed()`/`getMotor1Speedf()`/`getMotor2Speed()`/
  `getMotor2Speedf()`.
- Telemetry sensor identifiers: `TELEM_HEADSPEED`/`TELEM_TAILSPEED` ->
  `TELEM_MOTOR1SPEED`/`TELEM_MOTOR2SPEED` (numeric sensor IDs 60/61
  unchanged). CRSF and S.Port app IDs (`0x10C0`/`0x10C1`,
  `0x0500`/`0x0501`) are unchanged, so radio-side sensor names for those
  protocols are unaffected here -- they're defined by the receiving
  Lua/radio scripts, not transmitted by the firmware. Jeti EX Bus *does*
  send its sensor name as text: `"Headspeed"`/`"Tailspeed"` ->
  `"Motor1Speed"`/`"Motor2Speed"`, so Jeti radios will show the new name.
- Blackbox log fields: `headspeed`/`tailspeed` -> `motor1speed`/
  `motor2speed`. This changes the log field/column names, so blackbox log
  tooling needs to follow.

Renamed the RC adjustment function `ADJUSTMENT_GOV_HEADSPEED` ->
`ADJUSTMENT_GOV_RPM` (numeric id 80 unchanged) for the same reason -- the
governor now targets a plain RPM value (`governor_rpm`), not a
helicopter-specific "headspeed". This id has no `get_`/`set_` implementation
in `rc_adjustments.c` yet, so it's an identifier-only rename with no wire or
runtime effect.


## MSP Changes

### MSP_RC_CONFIG / MSP_SET_RC_CONFIG

- The deadbands after `rc_max_throttle` are now `rc_roll_deadband`,
  `rc_pitch_deadband`, `rc_yaw_deadband` (U8 each). This is a breaking layout
  change with no API version bump; update the configurator and Lua suite
  together with the firmware.

### Heli-only placeholder bytes removed (MSP API 22.3)

The always-zero bytes left over from Rotorflight are dropped from the wire, so
every field after each one moves up. This is a breaking layout change for the
messages below, and the MSP API version is bumped from 22.2 to 22.3 so clients
can tell the two layouts apart. Read and write use the same new layout.

- `MSP_RC_TUNING` / `MSP_SET_RC_TUNING`: `rates_type` (first byte), the collective
  block (`rcRates`, `rcExpo`, `sRates`, `response_time` U8 each, `accel_limit` U16),
  the collective `setpoint_boost_gain`/`cutoff` pair, and the trailing
  `cyclic_ring`/`cyclic_polar`. 11 bytes.
- `MSP_PID_PROFILE` / `MSP_SET_PID_PROFILE`: the three error-decay placeholders,
  `error_rotation`, the eight yaw stop-gain/precomp/collective-FF placeholders,
  the three cyclic cross-coupling bytes, and the two yaw inertia precomp bytes.
  17 bytes.
- `MSP_PID_TUNING` / `MSP_SET_PID_TUNING`: the trailing two U16 `O` terms. 4 bytes.
- `MSP_SETPOINT`: the trailing collective S16. 2 bytes.
- `MSP_TELEMETRY_CONFIG` / `MSP_SET_TELEMETRY_CONFIG`: the U32 `enableSensors`
  after `halfDuplex`. 4 bytes.
- `MSP_ESC_SENSOR_CONFIG` / `MSP_SET_ESC_SENSOR_CONFIG`: the U32 HW4 parameters
  after `current_offset`. 4 bytes.
- `MSP_RC_CONFIG` / `MSP_SET_RC_CONFIG`: the U16 `rc_arm_throttle` after
  `rc_deflection`. 2 bytes.
- `MSP_SENSOR_CONFIG` / `MSP_SET_SENSOR_CONFIG`: the U16 `gyro_offset_yaw` after
  `gyroCalibrationDuration`. 2 bytes.

`MSP_STATUS` still carries its two compat placeholder bytes.

### MSP_PID_PROFILE

- appended `cross_axis_relax_strength`, `cross_axis_relax_level`,
  `cross_axis_relax_cutoff`, and `cross_axis_relax_pitch_strength`.
- `error_rotation` parameter is unused (#294)
- `fw_tpa_breakpoint` and `fw_tpa_rate` are replaced by `fw_tpa_gain` (U8,
  baseline percent scale) and `fw_tpa_curve` (U8, gain-curve index).

### MSP_SET_PID_PROFILE

- accepts optional appended `cross_axis_relax_strength`,
  `cross_axis_relax_level`, `cross_axis_relax_cutoff`, and
  `cross_axis_relax_pitch_strength`.
- `error_rotation` parameter is unused (#294)
- `fw_tpa_breakpoint` and `fw_tpa_rate` are replaced by `fw_tpa_gain` (U8,
  baseline percent scale) and `fw_tpa_curve` (U8, gain-curve index).

### MSP_PILOT_CONFIG

- added `modelFlags` parameter (#317)

### MSP_FLIGHT_STATS

- added `MSP_FLIGHT_STATS` and `MSP_SET_FLIGHT_STATS` (#317)

### MSP_SET_MOTOR_OVERRIDE

A 1.0s timeout is added to the override. The MSP call must be repeated
at least once per second to keep the override active (#304).

### MSP_SET_MOTOR

This legacy MSP call is disabled, as it does not have a timeout (#304).

### MSP_SET_4WIF_ESC_FWD_PROG

New MSP command (244) to select an ESC for forward programming over the 4-way interface. Payload: U8 ESC id; values in `0..MAX_SUPPORTED_MOTORS-1` select that ESC, while values `>= MAX_SUPPORTED_MOTORS` (for example `0xFF`) are treated as deselect/exit and return success. The only error conditions for command `244` are: the system is armed, the payload length is not exactly 1 byte, or the 4-way selection fails.

When a 4-way ESC is selected, `MSP_ESC_PARAMETERS` / `MSP_SET_ESC_PARAMETERS` now expose the detected target EEPROM payload for both AM32 and BLHeli_S SiLabs targets. AM32 continues to use the compact 48-byte payload; BLHeli_S uses the 0x70-byte BLHeli_S EEPROM layout and erases the containing settings page before writes.

### MSP_SET_PID_PROFILE

The `pid_mode` parameter can be now changed.

### MSP_GOVERNOR_PROFILE

Multiple changes (#314) (#353).

### MSP_GOVERNOR_CONFIG

Multiple changes (#314) (#353).

### MSP_MIXER_CONFIG

- `tail_rotor_mode` (U8) is removed. Payload is now just `model_type` (U8,
  descriptive-only airframe type, see Configuration Changes). This is a
  breaking wire change -- older configurator builds that expect the old
  2-byte payload will misread `model_type` as `tail_rotor_mode`.

### MSP_SET_MIXER_CONFIG

- `tail_rotor_mode` (U8) is removed. Payload is now just `model_type` (U8).
  Breaking wire change, same as `MSP_MIXER_CONFIG` above.

### MSP_SERVO_TRIM

New MSP command (233) returning the live, runtime-only servo trim in us set by
continuous (mapped) `SERVO_TRIM_*` adjustments. It is never saved and starts from
zero at boot, so a client can show that a trim is in effect even though the servo
center is unchanged. Returns: U8 count, then one S16 per servo, in the same order
and count as `MSP_SERVO_CONFIGURATIONS`. Read-only, and small enough to fit the
MSP response buffers at any servo count. The API version is not bumped: firmware
without it answers the command as unsupported, which is how a client tells.

### MSP_BUS_SERVO_CONFIG

New MSP command (152) to retrieve BUS servo source configuration (18 channels).

### MSP_SET_BUS_SERVO_CONFIG

New MSP command (153) to configure individual BUS servo source settings. Payload: U8 index (0-17) + U8 sourceType (0=MIXER, 1=RX).

### MSP_GET_BUS_SERVO_CONFIG

New MSP command (157) to retrieve individual BUS servo source configuration. Payload: U8 index (0-17). Returns: U8 sourceType.

### MSP_SET_SERVO_CONFIG

New MSP command (124) to configure individual servo settings (PWM and BUS servos). Payload: U8 index + 8x U16 fields (mid, min, max, rneg, rpos, rate, speed, flags).

### MSP_GET_SERVO_CONFIG

New MSP command (125) to retrieve individual servo configuration. Payload: U8 index. Returns: 8x U16 fields (mid, min, max, rneg, rpos, rate, speed, flags).

### MSP_SET_SERVO_OVERRIDE_ALL

New MSP command (196) to set servo overrides for all servos in one call. Payload: U16 value (0=enable/center, 2001=disable).

### MSP_SET_SERVO_CENTER

New MSP command (213) to set just the servo center point. Payload: U8 index + U16 mid.

### MSP_GET_MIXER_INPUT

Add msp call to allow retrieving a single mixer line at a time (#361)

### MSP_GET_ADJUSTMENT_RANGE

Add msp call to allow retrieving a single adjustment line at a time (#362)

### MSP_SERVO

Modified to support bus servos:

- Condition: when bus servos are configured — e.g. the `SBUS_OUT` or `FBUS_MASTER` serial function is enabled.
- Returns: configured PWM servo outputs `S1–Sn` (up to `getServoCount()`), followed by all bus servo outputs `S9–S26` (starting at `BUS_SERVO_OFFSET`).
- Skipping behavior: any unconfigured PWM servos between `getServoCount()` and `BUS_SERVO_OFFSET` are skipped.

### MSP_SERVO_CONFIGURATIONS

Modified to support bus servos. When bus servos are configured:

- Mapping (indices → servo outputs):
	- indices `0` to `getServoCount()-1` → PWM servos `S1–S{getServoCount()}`
	- indices `getServoCount()` to `getServoCount()+17` → bus servos `S9–S26`

- Note: `getServoCount()` is used to determine how many PWM servos are present; any unconfigured PWM servos between `getServoCount()` and `BUS_SERVO_OFFSET` are skipped when assembling the returned list.

### MSP_SET_SERVO_CONFIGURATION

Modified to support bus servos. When bus servos are configured, the index parameter is mapped: indices 0 to (getServoCount()-1) map to PWM servos S1-Sn, indices getServoCount() to (getServoCount()+17) map to bus servos S9-S26.

### MSP_RC_TUNING

The `cyclic_ring` parameter is added (#345).

The `cyclic_polar` parameter is added (#426).

### MSP_GET_ADJUSTMENT_FUNCTION_IDS

Added a call to deliver the function id in use per slot (#398)

### MSP_BATTERY_STATE

The `batteryProfile` field is added. (#415)

### MSP_BATTERY_CONFIG

The `batteryCapacity` array is added. (#415)

The `batteryCellCount`, `vbatmincellvoltage`, `vbatmaxcellvoltage`,
`vbatfullcellvoltage` and `vbatwarningcellvoltage` arrays are added, one value
per battery profile. The legacy single-value fields report the active profile.

### MSP_SET_BATTERY_CONFIG

The `batteryCapacity` array is added. (#415)

The `batteryCellCount`, `vbatmincellvoltage`, `vbatmaxcellvoltage`,
`vbatfullcellvoltage` and `vbatwarningcellvoltage` arrays are added (optional).
The legacy single-value fields are stored into the active profile.

### MSP_BATTERY_PROFILE

New MSP command to get the active battery profile. (#415)

### MSP_SET_BATTERY_PROFILE

New MSP command to set the active battery profile. (#415)

### MSP_SETPOINT

New MSP command to get the current setpoint. (#443)

### MSP2_GET_SMARTFUEL_CONFIG

New Rotorflight MSPv2 command (`0x4000`) to get the SmartFuel configuration.

### MSP2_SET_SMARTFUEL_CONFIG

New Rotorflight MSPv2 command (`0x4001`) to set the SmartFuel configuration.


## CLI Changes

`pid_process_denom` is a divider for the PID loop speed vs. the gyro
output data rate (ODR). With #291 the output rate is halved, dropping
the PID loop rate to half too.

`error_rotation` parameter is removed in #294.

`model_set_name` parameter added (ON/OFF). Corresponds with bit 0 of `pilotConfig_t.modelFlags` and is used to indicate whether the Lua scripts should set the name of the model on the radio.

`model_tell_capacity` parameter added (ON/OFF). Corresponds with bit 1 of `pilotConfig_t.modelFlags` and is used to indicate whether the Lua scripts should announce the remaining capacity of the battery.

`board_name`, `board_design`, and `manufacturer_id` now display a detailed
incompatible-configuration warning and halt the system when an attempt is made
to change them after they have been set. Previously only an error was shown.

`deadband` parameter maximum value is changed from 32 to 100 (#327).

`rc_arm_throttle` parameter is removed (#332).

`rc_min_throttle` and `rc_max_throttle` parameters default to zero, indicating that
the actual values are calculated automatically (#332).

`gov_mode` now accepts values `OFF`, `LIMIT`, `DIRECT`, `ELECTRIC`, `NITRO`.

`gov_throttle_type` is added, with possible values `NORMAL`, `SWITCH`, `FUNCTION`.

`gov_spooldown_time` is added. Value in 1/10s increments.

`gov_idle_throttle` is added. Value in 0%..25%, with 0.1% steps.

`gov_auto_throttle` is added. Value in 0%..25%, with 0.1% steps.

`gov_bypass_throttle` is added. Value array of 9, with values in 0..200. Step is 0.5%.

`gov_use_<xyz>` flags have been added. Value is `OFF` or `ON`.

`gov_fallback_drop` is added. Value in 0..50%.

`gov_dyn_min_throttle` is added. Value in 0..100%.

`gov_collective_curve` is added. Value in 5..40.

`gov_autorotation_bailout_time` is removed.

`gov_autorotation_min_entry_time` is removed.

`gov_lost_headspeed_timeout` is removed.

`gov_spoolup_min_throttle` is removed.

`blackbox_log_governor` flag is added.

`bus_servo_source_type` parameter added. Array of 18 uint8 values where element `bus_servo_source_type[i]` selects the source type for BUS servo channel `i` (array indices 0–17 map to channel numbers 0–17). Value selects the source type: `MIXER` = 0, `RX` = 1. The "source index" is equal to the channel number — i.e. when `RX` is selected the RX input index equals the channel number, and when `MIXER` is selected the mixer channel index equals the channel number.

`fbus_master_frame_rate` parameter added. Value in 25..550 Hz, controls the FBUS Master output frame rate.

`fbus_master_pinswap` parameter added (ON/OFF). Swaps TX/RX pins on the FBUS Master serial port.

`fbus_master_inverted` parameter added (ON/OFF). Controls electrical inversion of the FBUS Master UART output.

`freq_input_minhz` parameter added. Value in 1..100 Hz, sets the minimum accepted frequency on the input sensor.

`rates_type` accepts `ROTORFLIGHT` (#345).

`cyclic_ring` meaning is changed. The value indicates % of the max rate.

`resource GYRO_CLK` added. Sets the pin for the gyro synchronisation clock, if supported.

`gyro_offset_yaw` is removed (#391).

`bat_capacity` parameter changed from a single value to an array of 6 values (one for each battery profile).

`bat_profile` parameter added. Value in 0-5, selects the active battery profile.

`battery_cell_count`, `vbat_max_cell_voltage`, `vbat_full_cell_voltage`,
`vbat_min_cell_voltage` and `vbat_warning_cell_voltage` changed from a single
value to an array of 6 values (one for each battery profile). This allows
profiles with different cell counts (e.g. 3S and 4S) and chemistries
(e.g. LiPo and LiHV). A single value in an old `diff` only sets profile 0.
Each profile must be ordered `min` <= `warning` <= `full` <= `max`; a profile
that is not ordered is reset to the defaults.

`pid_gyro_filter_type` and `yaw_precomp_filter_type` parameters are removed (#414).

`serialrx_provider` extended to include `IBUS2` as a protocol option

`smartfuel` parameter added (`OFF`/`VOLTAGE`/`CURRENT`/`COMBINED`). Selects the SmartFuel charge estimator mode.

`smartfuel_voltage_drop_rate` is in **millivolts per second** (mV/s): maximum downward slew of the internal filtered **per-cell** voltage used by the estimator. Range 0..250, default 10.

`smartfuel_charge_drop_rate` is in **0.01% units per second** (maximum drop rate of the displayed percentage once armed). Range 0..250, default 50.

`smartfuel_sag_gain` scales sag compensation from cyclic and collective stick load while airborne. Range 0..100, default 40.

`bus_servo_clone_pwm` parameter added (ON/OFF). When ON, bus servo channel N mirrors PWM servo output S(N+1) one-to-one for every bus channel that has a physical PWM counterpart, so a PWM-only mixer setup (e.g. a named model type built via the configurator wizard) drives bus servos too without separate mixer rules. Bus channels beyond the physical PWM servo count are unaffected and always use their own mixer rule. `MSP_MIXER_CONFIG`/`MSP_SET_MIXER_CONFIG` gain a second byte carrying this value.


## Defaults

`cbat_alert_percent` changed from 10 to 35 to better reflect heli usage.

`rescue_flip` default is changed from OFF to ON.

`deadband` and `yaw_deadband` defaults changed to 5.

`rc_min_throttle` and `rc_max_throttle` defaults are changed to 0.

`motor_poles` default is changed to 0,0,0,0.

`bus_servo_source_type` defaults to MIXER (0) for first 8 channels, RX (1) for channels 8-17.

`fbus_master_frame_rate` defaults to 500 Hz.

`fbus_master_pinswap` defaults to OFF (0).

`fbus_master_inverted` defaults to ON (SERIAL_INVERTED), which is the standard for FBUS receivers.

`rates_type` default is changed to `ROTORFLIGHT`.

`cyclic_ring` default is changed to 150%.

`rc_threshold` default for collective (4th element) is changed from 50 to 100 (5% to 10% stick) for airborne/hands-on detection.

`gyro_decimation_hz` default is changed to 500Hz (#405).

`blackbox_mode` default is changed to ARMED (#412).

`blackbox_log_governor` default is changed to ON (#412).

`blackbox_rolling_erase` default is changed to ON (#412).

`bus_servo_clone_pwm` defaults to ON.

`roll_srate` default is changed to 12 (#413).

`pitch_srate` default is changed to 12 (#413).

`yaw_srate` default is changed to 12 (#413).

`collective_srate` default is changed to 12 (#413).

`error_limit` default is changed to 45,45,60 (#425).

`offset_limit` default is changed to 90,90 (#425).

`stats_min_armed_time_s` default is changed to 15 (#460).


## CRSF Custom Telemetry

`BATTERY_PROFILE` sensor 0x1214 type U8 is added.


## Features

### Drop gyro ODR to 4k on F4 and F7 (#291)

The gyro output data rate is changed from 8k to 4k on F4 and F7.
This lowers the real-time load considerably, and gives more headroom for
other functions. It should not affect performance.

### Use Bessel filter in the decimator (#287)

Using a Bessel filter in decimator should give better phase response
near the cutoff frequency. This should give more consistent D-term
reaction to fast movements.

### Motor Override (#304)

A safety mechanism is added to the Motor Override that will turn off the throttle
if the override command is not repeated continuously. This guarantees that
the motor is not left running if the connection to the FC is interrupted.

### ELRS Custom Telemetry maximum frame size (#323)

The maximum size of custom telemetry frames is reduced to 32.
This will improve telemetry reception in poor radio conditions.

### ELRS RPM and Temperature telemetry frame types (#326)

The native ELRS telemetry can now send RPM and temperature data.
The RPM frame (0x0C) supports sending headspeed and tail speed.
The temperature frame (0x0D) supports MCU and ESC temperatures.

Two new RF Telemetry sensors are added: RPM (108) and TEMP (109).

### Throttle Range calculated automatically (#332)

The input throttle range is now calculated automatically from `rc_deflection`.
It can be still set by the user with `rc_min_throttle` and `rc_max_throttle`.
The parameter `rc_arm_throttle` is removed, and arming is allowed when
input throttle is well below `rc_min_throttle`.

### Motor Pole Count (#333)

The default pole count is now zero, which is effectively disabling the RPM input.
This forces the user to enter the correct number, before the RPM input can be used.

### PID Mode 4 (#293)

All new features and changes to the PID controller are done in the new PID mode 4.
The current PID Mode 3 will be kept as-is for backward compatibility.

**Changes:**
- axis_error changed from actual angle to I-term units
- I-gains, O-gains and F-gains forced to be the same for roll & pitch
- I-term decay forced if I-gain is zero (Rate Mode)
- Pitch B-gain scaled x10
- Roll B-gain and D-gain scaled /5
- Yaw precomp cutoff scaled by /10

### Governor Refactoring (#314) (#343) (#353)

The Governor has been refactored to accomodate I.C./nitro and other new features.

### Rotorflight Rates (#345)

A new Rates systems is added for helicopter applications. `ROTORFLIGHT` rates is
controlled by three parameters: maximum rate, expo, and shape.

### Gyro calibration (#391)

The previous gyro calibration (sum/variance and sample counting) is replaced
with a filter-based flow: raw data is passed through a Bessel noise filter,
then split into DC (bias) and high-frequency components via PT filters.
When the minimum sample count (from `gyro_calib_duration`) is reached and
the smoothed high-frequency envelope is below `gyro_calib_noise_limit` on
all axes, the DC estimate is stored as the gyro zero and calibration
completes. The existing CLI parameters are unchanged.

### RPM Filter Presets (#406)

Minor changes introduced to all three presets for better match to common
use cases.

### Servo/Mixer Override disables arming (#431)

A new arming disabled flag `OVERRIDE` was added. It is activated if either
servo or mixer override is active.

### SmartFuel Battery Charge Estimator (#463)

A new battery charge estimator is added that provides a monotonically
non-increasing remaining-charge percentage suitable for telemetry, audible
warnings, and Lua scripts.

The estimator runs at the voltage task rate and combines:
- a slew-rate-limited per-cell voltage (`smartfuel_voltage_drop_rate`),
- a stick-load voltage-sag compensation while airborne, scaled by
  `smartfuel_sag_gain` (cyclic + collective deflection),
- a sigmoid voltage-to-charge curve clamped between `vbat_min_cell` and
  `vbat_full_cell`,
- optional coulomb counting from the measured current and the active
  `bat_capacity` profile,
- a slew-rate limit on the displayed charge level while armed
  (`smartfuel_charge_drop_rate`), so the reported percentage cannot
  bounce back up during flight.

The mode is selected by the `smartfuel` parameter (`OFF` / `VOLTAGE` /
`CURRENT` / `COMBINED`). When enabled, `getBatteryChargeLevel()` returns
the SmartFuel estimate instead of the legacy capacity-based percentage,
and the value is always reported as available regardless of whether
`bat_capacity` is configured.

## Receiver Protocols

### IBUS 2 Support (#424)

Support for the IBUS2 protocol for control link and basic telemetry using the ibus hub protocol.

## Bug Fixes

### XDFLY, OMPHOBBY and ZTW ESC telemetry times out

When the ESC stopped sending, the last voltage and current were kept forever. The
data now becomes invalid after about 5 seconds, as with the other ESC protocols.
Ported from rotorflight-firmware#661. No MSP or configuration changes.

### MSP_SET_PASSTHROUGH is refused while armed

Serial passthrough and the ESC 4way interface could be started on an armed board,
which stopped the motor outputs. The request is now answered with an error.
Ported from rotorflight-firmware#646. No layout changes.

### MSP_REBOOT is refused while armed

`MSP_REBOOT` restarted an armed board and stopped the motor. It is now answered
with an error, on serial ports and over telemetry. Ported from
rotorflight-firmware#645. No layout changes.

### A setting set back after an in-flight adjustment is saved again

The save after the disarm left the change detection on the settings of the last
load. A setting then set back to its value from before the adjustment was taken
for unchanged: the save was skipped and the adjusted value came back. Ported
from rotorflight-firmware#653. No MSP or configuration changes.

### Endless restart after a firmware update with default settings

When the stored version of a parameter group had changed and the board still had
its untouched defaults, the new defaults were not written and every start reset
the board again. They are now written once. Ported from
rotorflight-firmware#662. No MSP or configuration changes.

### CLI commands with missing arguments or a negative index

`aux`, `adjfunc`, `serial`, `led` and `color` read from a NULL pointer when the
command ended before all of its arguments; they now handle it. `aux` and `color`
refuse a negative index, which wrote in front of the configuration array.
`flash_erase_sector <address>` works without the optional length and erases one
sector; without an address it is refused. Ported from rotorflight-firmware#651,
except for `flash_erase_sector`. No MSP or configuration changes.

### Continuous servo trim no longer changes the saved servo center

A continuous ("Absolute") `SERVO_TRIM_ROLL/PITCH/YAW` adjustment, where a pot or
channel position is the trim, used to be written into the servo center and saved.
After a reboot the pot applied itself again on top of its own saved result, and a
bad reading (e.g. a channel that was not valid yet at boot) left a wrong center
behind.

It is now a runtime-only offset added at the servo output. It starts from zero at
boot, follows the pot, is never saved, and is limited to 20% of the servo's scale
(the larger of `rneg`/`rpos`). Switch-stepped adjustments and `BOXAUTOTRIM` still
edit the servo center as before, and auto trim leaves the pot's part out of the
center it saves. No MSP or configuration changes.

### Servo trim (SERVO_TRIM_*) could snap on a boot-time or reacquired RX link

The mapped/continuous ("Absolute") in-flight adjustment mode had no debounce
of its own, unlike the stepped mode: it wrote whatever the adjustment channel
read straight to the servo center on every tick. A single garbage or
not-yet-settled frame right at boot, or immediately after the RX link was
reacquired following a brief dropout, could snap a servo's trimmed center
before the pilot had any control over it.

`SERVO_TRIM_ROLL/PITCH/YAW` adjustments now require the RX link to have been
continuously valid for 1000 ms (was 300 ms) before they are evaluated at all, and the
continuous/mapped mode now uses the same +-2 / 100 ms channel-stability
debounce that stepped mode already had. Other adjustment functions (PID
gains, rates, etc.) are unaffected.

### Servo trim (SERVO_TRIM_*) could still snap in continuous/"Absolute" mode, and was sluggish to use

The boot/reacquisition debounce added above narrowed the window but didn't
close it: continuous ("Absolute") mode maps a channel position straight to
the servo center with no per-tick increment of its own (unlike stepped
mode's step size), so once a reading cleared the settle/stability checks it
could still move the physical servo center by the whole adjustment range in
a single tick. Reports of the original snap still occurring, specifically
on channel-mapped (not switch-stepped) trim setups, confirmed this path.
The same +-2 / 100 ms stability debounce also meant a continuously-moving
pot/channel never updated at all while it was moving -- it only caught up
100 ms after the pilot stopped and held still, making live trimming feel
sluggish and coarse.

Continuous-mode `SERVO_TRIM_ROLL/PITCH/YAW` now tracks the channel live on
every tick (the stability debounce is gone for this mode), but the applied
value slews toward the mapped target instead of jumping straight to it,
capped to roughly 200us/sec (the full +-200 range takes ~2s to traverse, in
line with the auto-trim capture window). A bad reading can now only nudge
the servo center a little before the next good one corrects it back --
never a snap -- while legitimate movement is followed in real time instead
of waiting for the pilot to stop and hold still. Stepped mode is
unaffected -- it already couldn't snap and was never subject to the
stability debounce's live-tracking issue.

### S.PORT telemetry Scaling for attitude sensors

The attitiude sensors where found to be out by a factor of 10.  The scaling
in the firmware has been adjusted to set these correctly. (#313)

### Servo `speed` limiting no longer couples independent wing surfaces

`servoUpdate()` (PWM) and the SBUS-out mixer path shared a Rotorflight-heritage
"cyclic" mode: any servo fed by stabilized/RC roll or pitch was synchronized
with every other such servo, so that one overrunning its `speed` limit scaled
*all* of them down together to keep a helicopter swashplate in plane. On a
fixed-wing airframe roll and pitch feed independent, unrelated surfaces (e.g.
left aileron and elevator), so a slow aileron servo incorrectly slowed the
elevator too. `DEFAULT_SERVO_SPEED` is 0, so this only showed up once a pilot
configured a nonzero `servo_speed`. (#109)

Each servo (and each SBUS-out channel) is now speed-limited independently, in
both `src/main/flight/servos.c` and `src/main/drivers/sbus_output.c`. The
swashplate-coupling logic, `mixerIsCyclicServo()` and the mixer's
`cyclicMapping` bitmap, is removed entirely -- Wingflight targets fixed-wing
airframes only and has no cyclic/swashplate output to keep synchronized. No
MSP or CLI changes; `servo_speed` behaves the same for servos that were never
coupled, and now behaves correctly for the roll/pitch-fed ones that were.

### NaN/Inf can no longer reach the servo output or the mixer

A NaN reaching a comparison-based clamp (`if (x > max) ... else if (x < min)
... else x`) fails every comparison and falls through untouched, since NaN is
"unordered" -- this pattern was used, unguarded, at the servo hardware
boundary (`servoSetOutput()`'s `lrintf(pos * resolution)`, written straight
into a timer compare register -- `lrintf()` of a NaN/Inf is undefined
behaviour), in the mixer's per-input clamp (`mixerApplyInputLimit()`) and
per-rule output (`mixerUpdateRules()`), and in the shared `constrainf()`/
`limitf()` helpers used throughout the codebase. Once a NaN reached a
speed-limited servo's or mixer rule's own slew state (`servoInput[]`,
`sbusServoInput[]`, `mixer.ruleOutput[]`), it stayed there permanently. (#107)

This is defense in depth rather than a currently-reachable flight-time bug
via any first-party input path, with one exception: `MSP_SET_RC_CONFIG`
writes `rc_deflection`/`rc_deadband` with no cross-validation at all (unlike
the CLI's own independent range checks on each), and applies live on the next
`MSP_EEPROM_WRITE` with no reboot required. A deadband at or beyond deflection
zeroed or inverted `rc.range[]` in `initRcProcessing()`
(`src/main/fc/rc.c`), and `data / rc.range[axis]` in `updateRcCommands()`
could then divide by zero (a 0/0 is a NaN) or go negative. `rc.range[]` is
now floored to a minimum of 1.

Fixed by adding `isfinitef()` to `common/maths.h` -- checking the IEEE-754
exponent bits directly, since this firmware is built with `-ffast-math`
(`OPTIMISATION_BASE` in the Makefile), which lets the compiler assume every
float is finite and fold `isnan()`/`isfinite()`/the `x != x` idiom away as
dead code returning a constant (verified against this project's actual
arm-none-eabi-gcc invocation -- a naive `isnan()`/`isfinite()` guard would
silently compile to nothing). `constrainf()` and `limitf()` now use it, and
the same pattern is applied at each hand-rolled equivalent: `limitTravel()`
and `servoSetOutput()` in `servos.c`, `sbusLimitTravel()` and the input stage
of `sbusOutGetValueMixer()` in `sbus_output.c`, and `mixerApplyInputLimit()`
and `mixerUpdateRules()` in `mixer.c`. Existing `+-Inf` clamping (already
correct, since ordered comparisons are unaffected by `-ffast-math`) is
unchanged; only the NaN fallthrough is now defined, resolving to the clamp's
low bound or, at the servo/mixer state-protecting boundaries, to zero. No MSP
or CLI changes.

### Flight-controller failsafe stage 2 is re-enabled and adapted for fixed-wing

`failsafeStartMonitoring()` had its body commented out ("RTFL: Keep disabled until code
refactored"), so `failsafeIsMonitoring()` was always false and `failsafeUpdateState()` (run every
10ms) returned immediately without ever executing. In practice, signal loss was handled entirely
by `rx.c`'s per-channel RX fallback (hold last value 300ms, then configured fallback), never
`FAILSAFE_MODE` -- no staged landing, no disarm-on-loss, no GPS rescue, and every
`failsafe_*` setting was dead. This is documented as finding H-1 in the [Flight Dynamics tech
reference](https://doc.wingflight.org/contributing/tech/flight-dynamics/).

Monitoring is re-enabled (`failsafeStartMonitoring()`), and each of the three
`failsafe_procedure` options now does something real and appropriate for a plane:

- **AUTO-LAND** / **DROP** already worked correctly once monitoring was on, with no changes
  needed: `FAILSAFE_MODE` was already wired into the self-leveling pipeline
  (`pid.c`/`leveling.c`), and disarming a plane only cuts the motor (`motors.c` gates motor
  output on `ARMING_FLAG(ARMED)` independently) -- control surfaces keep self-leveling
  regardless of arm state. AUTO-LAND self-levels for `failsafe_off_delay` before cutting; DROP
  cuts immediately.
- **GPS-RESCUE** previously drove `gps_rescue.c`, a multirotor/heli hover-throttle-learning
  descent algorithm -- neither meaningful nor safe on a fixed-wing airframe. It, and the
  independent `BOXGPSRESCUE` pilot switch that triggered the same thing (already live today,
  regardless of this fix -- see below), now both drive the existing fixed-wing-native
  `navRthStart()`/`updateGpsNav()` controller (`gps_nav.c`, previously only reachable via
  `BOXRTH`) via `RTH_MODE` instead: fly home and orbit at the configured loiter radius/altitude,
  for up to `failsafe_off_delay`, then hand off to the same motor-off self-level glide-down
  AUTO-LAND/DROP already use. If GPS isn't healthy or no home position was ever recorded, it
  falls back to AUTO-LAND's behaviour outright, rather than flying toward `GPS_home == {0,0}`.
  **This is deliberately a bounded, first-cut rescue**: one fixed configured cruise throttle
  (`failsafe_throttle`, below -- since superseded by `nav_throttle` for the fly-home phase, see
  Flight Performance), no altitude-managed pitch-to-throttle correction, no stall/min-
  speed protection, no autoland/flare. A proper altitude-managed autoland (see iNav's
  `navigation_fixedwing.c` for prior art) is a substantial, separate, sensor-dependent
  (baro/airspeed) undertaking, tracked as a follow-up rather than attempted here.
- `failsafe_throttle` (CLI/MSP setting, PWM 1000-2000, documented "throttle level used for
  landing") existed but was never read anywhere in the flight code -- it's now wired into
  `mixer.c`'s throttle input, applied whenever any failsafe procedure is active. Default (1000 =
  off) preserves today's motor-cut behaviour for existing configs; raise it to fly the AUTO-LAND
  glide or the GPS-RESCUE fly-home leg under power. `failsafe_stick_threshold` ("stick deflection
  to exit GPS Rescue") is likewise still declared but unread -- left as a follow-up, same as the
  altitude-managed rescue above.

Two related correctness fixes, found while re-enabling this:

- `BOXGPSRESCUE` ("GPS RESCUE") was already live and independent of this fix -- a pilot switch
  that triggered the heli `gps_rescue.c` algorithm on any armed, GPS-fixed aircraft, switch or no
  failsafe involved. Retargeting it to `RTH_MODE` (above) fixes this too, rather than just the
  failsafe-triggered path. `GPS_RESCUE_MODE` is no longer set anywhere on this fork;
  `gps_rescue.c` stays compiled in but is now a guaranteed no-op (its own internal
  `if (!FLIGHT_MODE(GPS_RESCUE_MODE)) rescueStop();` check), and is a reasonable candidate for a
  follow-up pruning pass, matching how #109 removed `mixerIsCyclicServo()`.
- `BOXPASSTHROUGH`/`BOXMANUAL` bypass PID/leveling entirely at the mixer level, using whatever the
  RC channel currently reads. Since aux/mode channels hold their last value through a real signal
  loss (`RX_FAILSAFE_MODE_HOLD`, the default), a switch that happened to be left engaged the
  moment the link dropped would otherwise keep commanding raw/stale stick position straight to
  the surfaces for as long as failsafe was active -- silently defeating the self-leveling
  `FAILSAFE_MODE` is specifically meant to provide, for all three procedures. `mixer.c` now defers
  to failsafe whenever it's genuinely active, regardless of switch state.

Also: `processRxModes()` (TASK_RX, ~33Hz) and `failsafeUpdateState()` (the 10ms scheduler path)
are independently scheduled with no guaranteed ordering. `core.c`'s per-cycle `BOXRTH`/
`BOXGPSRESCUE` re-evaluation would otherwise clobber `RTH_MODE` back off on any cycle where the
pilot's switch itself isn't engaged (the normal case during a real signal loss) -- `core.c` now
explicitly defers to failsafe.c for the duration of its own GPS-rescue phase.

No unit test coverage exists for failsafe, leveling, airborne detection, or GPS navigation --
verified with a full build and by tracing the state machine for each `failsafe_procedure`/
`failsafe_switch_mode` combination; bench-test (props off) before trusting this in the field.

### GPS RTH/loiter altitude hold was commanding the wrong pitch direction

`updateGpsNav()`'s altitude term (`gps_nav.c`) computed `pitchDdeg = altitudeKp * (targetAltitude -
currentAltitude)` and fed it straight into the pitch target, positive when below target. Pitch in
this codebase's convention is positive **nose-down** (bench-confirmed in `autohover.c`: `+900`
drives the elevator toward nose-down, `-900` is the physically-vertical nose-up target -- the same
convention `attitude.raw[]`/`navAngle[]` use throughout, see `leveling.c`'s
`calcLevelErrorAngle()`). So being below target altitude commanded nose-**down**, diving further
away from it, and being above target commanded nose-up, climbing further away -- actively
divergent, not just ineffective. This affected both `BOXRTH`/`BOXLOITER` (already live) and the
new GPS-rescue failsafe procedure above, which now depends on this same code with no pilot able to
intervene. The roll/bearing term was unaffected (already fixed in #139); only the pitch/altitude
term was inverted. Fixed by negating it. Added `GpsNavAltitudeTest` to `gps_nav_unittest.cc`
(below/above/at target, and clamping to `maxPitchAngleDeg`); confirmed the new tests fail without
the fix and pass with it.

### GPS RTH/Loiter could navigate on a stale position, and wouldn't resume after a fix drop

Two bugs found in code review of the GPS Navigation work above, both in `gps_nav.c`:

- `navIsHealthy()` checked `gpsIsHealthy()` (GPS frames are being received) and satellite count,
  but not `STATE(GPS_FIX)`. `gpsIsHealthy()` says nothing about whether the last frame was
  actually a fix, and UBLOX PVT sets `gpsSol.numSat` from the frame's `numSV` field
  unconditionally, independent of `fixType`/`NAV_STATUS_FIX_VALID` -- so a receiver could report a
  healthy satellite count with no valid fix at all, and RTH/Loiter would keep commanding bank/pitch
  toward `gpsSol.llh.lat/lon` using that stale or invalid position. Fixed by requiring
  `STATE(GPS_FIX)` too.
- When GPS did become unhealthy, `updateGpsNav()` called `navStop()`, but `fc/core.c`'s
  `wasRthActive`/`wasLoiterActive` switch-latch only calls `navRthStart()`/`navLoiterStart()`
  again on the mode switch's off->on edge -- so once `nav.active` was cleared, it stayed cleared
  (RTH_MODE/LOITER_MODE remained flagged "on", but nav commanded nothing) until the pilot cycled
  the switch, even after GPS recovered. Fixed by zeroing the commanded bank/pitch on a health loss
  instead of stopping nav outright, so it resumes toward the original target the moment health
  returns, with no pilot action needed.

Added `GpsNavHealthTest` to `gps_nav_unittest.cc` (healthy satellite count with no fix commands
nothing; nav resumes toward the original target after a fix is lost and reacquired, without
restarting).

Also: `src/test/Makefile` unconditionally passed a few clang-only warning flags
(`-Wno-c99-extensions`, `-Wno-reorder`, `-Wno-error=unused-command-line-argument`) that GCC
rejects as unrecognized under `-Werror`, breaking `make test CC=gcc CXX=g++` on a machine without
clang installed (the comment right above them already said they were clang-specific; they just
weren't gated). Now gated behind `ifeq ($(CC),clang)`. Also fixed a latent MinGW portability gap
in `gps_nav_unittest.cc`'s own test stub: `M_PI` isn't standard C++ and needs a platform-specific
feature-test macro that MinGW's `<cmath>` doesn't define by default -- replaced with a local
literal.

### MSP_FAILSAFE_CONFIG / MSP_SET_FAILSAFE_CONFIG gain `failsafe_recovery_delay`

Found while wiring up Configurator/Lua-suite UI for the failsafe stage-2 work above: this MSP
pair only ever carried six of the seven `failsafeConfig_t` fields (`failsafe_delay`,
`failsafe_off_delay`, `failsafe_throttle`, `failsafe_switch_mode`, `failsafe_throttle_low_delay`,
`failsafe_procedure`) -- `failsafe_recovery_delay` (how long a recovered RX link must stay good
before re-arming is allowed, `failsafeState.rxDataRecoveryPeriod`) was CLI-only, with no MSP
path at all. Appended as a 7th field (U16) on both messages. `MSP_SET_FAILSAFE_CONFIG` only reads
it when present (`sbufBytesRemaining(src) >= 2`, same pattern used elsewhere in `msp.c`, e.g.
`MSP_SET_TELEMETRY_CONFIG`), so older clients that only send the original six fields are
unaffected.

### New MSP command: `gpsNavConfig` (BOXRTH/BOXLOITER/GPS-rescue tuning)

`gpsNavConfig_t` (`PG_GPS_NAV` -- `nav_rth_altitude`, `nav_loiter_radius`, `nav_loiter_direction`,
`nav_max_bank_angle`, `nav_max_pitch_angle`, `nav_min_sats`, `nav_bearing_kp`, `nav_altitude_kp`)
had no MSP command at all -- CLI-only, so `BOXRTH`/`BOXLOITER` and, since the change above,
`FAILSAFE_PROCEDURE_GPS_RESCUE`, were all untunable from the Configurator or the Lua suite even
though they were flyable. New MSPv2 pair, `MSP2_WING_GPS_NAV_CONFIG`/
`MSP2_WING_SET_GPS_NAV_CONFIG` (`0x5F16`/`0x5F17`, next free ID after
`MSP2_WING_CRSF_SENSORS_STATUS`), one flat 12-byte record matching `gpsNavConfig_t`'s field order
exactly. No existing MSP surface changed.

### New custom-telemetry sensor: GPS fix type

The only existing way to see GPS fix state over CRSF/S.Port was `armdisableflags`' GPS bit
(`ARMING_DISABLED_GPS`) -- and that bit permanently clears the first time the model is ever armed
(`WAS_EVER_ARMED`), so it stops reflecting reality right when GPS Rescue/RTH actually needs a
live answer. Added `TELEM_GPS_FIX_TYPE` (custom-telemetry sensor id 119, next free id after
`TELEM_TV_PROFILE`; ids 92-94 stay reserved, heli rescue/governor removed, not reused): `0` = no
fix, `1` = fix, `2` = fix + home captured, read straight off `STATE(GPS_FIX)`/`STATE(GPS_FIX_HOME)`
every time it's polled. Registered in both `crsf.c` (appId `0x112C` -- `0x112B` is taken by the Lua
suite's synthetic GPS Longitude sensor split out of `0x1125` GPS Coord -- after the
existing GPS block `0x1121`-`0x112A`) and `smartport.c` (appId `0x5124`, next free id after
`ARMING_DISABLE_FLAGS`, which also covers FPort/FPort2 -- `smartport.c` already serves
`FSSP_MSPC_FRAME_FPORT` frames on the same sensor table). Not added to any other telemetry
protocol.

### GPS RESCUE switch removed (was a redundant alias for GPS RTH)

`BOXGPSRESCUE` and `BOXRTH` drove the identical fixed-wing RTH controller
(`navRthStart()`/`gps_nav.c`) -- the old multirotor hover-descent GPS Rescue algorithm was
disconnected from both switches earlier (see "Flight-controller failsafe stage 2" above). Two
switches for the same behavior was confusing, and the prearm GPS-fix check only recognized the
legacy `BOXGPSRESCUE`/failsafe-procedure trigger, so a craft wired with only `BOXRTH` -- the
natural fixed-wing choice -- got no GPS-fix protection at all (already fixed separately).

`BOXGPSRESCUE` is now retired: `msp_box.c` no longer registers it (permanentId 46 reserved, not
reused), so it no longer appears in the Modes tab or any MSP box list. The `boxId_e` enum slot is
kept and marked reserved (`fc/rc_modes.h`), matching this codebase's existing convention for
retired boxes (`BOXRESCUE`, `BOXOSD`, `BOXVTXPITMODE`, etc.) -- no renumbering, so existing saved
configs aren't affected. Any leftover `BOXGPSRESCUE` mode-activation-condition from an older
config is now cleared unconditionally on load.

The Failsafe tab's Stage 2 "GPS Rescue" *procedure* (`FAILSAFE_PROCEDURE_GPS_RESCUE`) is
unaffected -- it's a separate config value that also drives the RTH controller automatically on
signal loss, and still works exactly as before.
