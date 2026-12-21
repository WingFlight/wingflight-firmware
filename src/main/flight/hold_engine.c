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
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

#include "platform.h"

#ifdef USE_ACC

#include "common/axis.h"
#include "common/maths.h"

#include "flight/airborne.h"
#include "flight/imu.h"
#include "flight/pid.h"
#include "flight/setpoint.h"

#include "hold_engine.h"

// Quaternion-based hold of *whatever attitude the aircraft was in* -- any orientation, not just
// level or vertical. Quaternion-based because this must work right through inverted/knife-edge/
// harrier attitudes where Euler roll/pitch error terms couple and leveling.c's Euler math would
// misbehave. It uses a deadband-gated track/freeze model, so a hold gives
// full, zero-lag stick authority while the pilot is actively flying and locks onto an attitude
// once a stick returns to center and that axis has stopped rotating (see HOLD_SETTLE_RATE
// below -- capturing mid-rotation would snap the aircraft back). That behavioral model
// (continuously recapture the hold target while a stick is deflected so a future freeze is
// seamless; freeze and correct only inside a deadband) is carried over from an older Euler-angle-
// based attitude hold (removed in commit e10a57cd4) -- this file reimplements that behavior in
// quaternion math instead, since the old Euler implementation could not survive attitudes away
// from level.
//
// The engine can hold any subset of the three axes at once -- each axis tracks or freezes independently based on its
// own stick, e.g. holding pitch/yaw attitude while aileron alone is worked (a clean axial roll or
// rifle roll), or holding roll/yaw while riding the elevator through a high-alpha attitude. There
// is no fixed reference attitude to decompose into independent per-axis offsets, so per-axis
// freezing is done
// directly in quaternion space instead (see the qKeep construction below), never by extracting or
// composing Euler angles -- that's what keeps this safe through inverted/knife-edge attitudes
// where an Euler decomposition would couple axes or hit gimbal lock.
//
// Known limitation (documented, not fixed here):
// - Does not subtract accelerometerConfig()->accelerometerTrims, so a pilot with
//   board-mount trim dialled in will hold systematically off from where they released the sticks.

// After an axis's stick returns to center, its target keeps free-tracking until the aircraft has
// actually stopped rotating on that axis (below HOLD_SETTLE_RATE) or HOLD_SETTLE_MAX_S has
// passed, whichever comes first. Freezing the target at the instant of release instead would pin
// it to an attitude the aircraft is still rotating through, so the hold would haul it back past
// where the pilot actually stopped -- a rubber-band snap-back, unlike plain acro/rate flight,
// where the rate loop just brakes and the attitude stays put. The time cap keeps a persistent
// disturbance rotation (torque roll, spin-up) from ever holding the axis in tracking forever.
#define HOLD_SETTLE_RATE     15.0f   // deg/s
#define HOLD_SETTLE_MAX_S    0.4f

// If a frozen axis has a sizeable attitude error (above HOLD_STALL_ERROR_DEG) yet has not moved
// (below HOLD_STALL_RATE) for HOLD_STALL_TIME_S, the correction isn't achieving anything --
// the aircraft is pinned, sitting on the bench, or the surface has no authority. A hold that keeps
// pushing forever against something it can't move isn't holding anything useful and leaves the
// surfaces pegged, so the axis gives up and re-captures its target at the current attitude (which
// lets the surfaces re-center). A small steady error held in balance by the I term -- e.g.
// sagging a couple of degrees against torque roll -- stays under the error threshold and keeps
// holding indefinitely.
#define HOLD_STALL_ERROR_DEG 5.0f
#define HOLD_STALL_RATE      5.0f    // deg/s
#define HOLD_STALL_TIME_S    3.0f

// After a stall re-capture the error is zero but the I that wound up against the pinned aircraft
// is still there, and the slow hold-rate bleed would take ~15 s to clear it (longer on yaw, whose
// I ceiling is far higher) -- surfaces left deflected for no reason. For this long afterwards the
// axis bleeds at the normal full rate instead, which clears a saturated I in about 2-3 s.
#define HOLD_STALL_BLEED_S   3.0f

// A frozen target more than HOLD_LOST_ERROR_DEG away has been lost: the aircraft keeps turning
// away and the correction can't stop it, e.g. torque roll in a reverse-thrust hang, where the
// surfaces get no airflow. Holding on is worse than useless. The error would grow to 180 degrees,
// where the shortest way back flips to the other side and the correction jumps from full one way
// to full the other way in a single loop: a full-throw surface snap once per turn. So the hold
// gives up first: the frozen axes go back to tracking (rate mode) and stay there until the
// aircraft has actually stopped turning (no HOLD_SETTLE_MAX_S cap, which would re-freeze mid-turn
// and lose it again a moment later). The correction it was commanding fades out over
// HOLD_LOST_FADE_S instead of dropping in one step, or at once when the pilot takes that axis.
#define HOLD_LOST_ERROR_DEG  90.0f
#define HOLD_LOST_FADE_S     0.3f

// Lowest max_rate (deg/s) the hold runs with.
#define HOLD_MIN_MAX_RATE    10.0f

void quatHoldInit(quatHold_t *hold, float gain, float deadband, float maxRate)
{
    hold->Gain = gain;
    // Constrained here, not just at the CLI (settings.c) or MSP boundary -- MSP's
    // SET_PID_PROFILE handler writes the raw wire byte with no clamping of its own, and an
    // out-of-range deadband (>100%) would make fabsf(getDeflection()) > Deadband never true for
    // normal [-1, 1] stick input, so the hold would keep correcting instead of passing through
    // even at full stick.
    hold->Deadband = constrainf(deadband, 0.0f, 1.0f);
    // max_rate accepts 0, which scaled every correction to nothing and quietly turned
    // the hold into plain rate mode. Keep a small floor so the limit stays a limit.
    hold->MaxRate = MAX(maxRate, HOLD_MIN_MAX_RATE);
}

void quatHoldSetGain(quatHold_t *hold, float gain)
{
    hold->Gain = gain;
}

void quatHoldSetFree(quatHold_t *hold, int axis, bool free)
{
    hold->Free[axis] = free;
}

// Swing part of q about body axis k: q = swing (x) twist, where twist is the rotation about axis k
// and swing has no component along it. swing moves body axis k exactly where q does, so re-basing
// the target on swing alone keeps where that axis points and drops any rotation about it. Left
// unchanged when the twist is undefined (q is a 180 degree swing).
static void quatHoldSwing(quaternion *q, int k)
{
    const float qk = (k == FD_ROLL) ? q->x : (k == FD_PITCH) ? q->y : q->z;
    const float norm = sqrtf(sq(q->w) + sq(qk));

    if (norm < 1e-6f) {
        return;
    }

    quaternion twistConj = { .w = q->w / norm };
    if (k == FD_ROLL) {
        twistConj.x = -qk / norm;
    } else if (k == FD_PITCH) {
        twistConj.y = -qk / norm;
    } else {
        twistConj.z = -qk / norm;
    }

    quaternion swing;
    imuQuaternionMultiplication(q, &twistConj, &swing);
    *q = swing;
}

// Called once on the rising edge of the mode so a stale target from a previous engagement can
// never linger.
void quatHoldSetState(quatHold_t *hold, bool state)
{
    if (state && !hold->Active) {
        getQuaternion(&hold->qTarget);

        for (int i = 0; i < 3; i++) {
            hold->Tracking[i] = false;
            hold->SettleTime[i] = 0.0f;
            hold->StallTime[i] = 0.0f;
            hold->BleedTime[i] = 0.0f;
            hold->ErrorDeg[i] = 0.0f;
            hold->Lost[i] = false;
            hold->FadeTime[i] = 0.0f;
            hold->FadeRate[i] = 0.0f;
            hold->FadeCapture[i] = false;
        }
        hold->RecaptureCount = 0;
        hold->LastRecaptureAxis = -1;
    }

    hold->Active = state;
}

bool quatHoldIsHolding(const quatHold_t *hold, int axis)
{
    return hold->Active && !hold->Tracking[axis];
}

float quatHoldIDecayScale(const quatHold_t *hold, int axis)
{
    if (!quatHoldIsHolding(hold, axis) || hold->BleedTime[axis] > 0.0f) {
        return 1.0f;
    }

    return QUATHOLD_HOLD_I_DECAY_SCALE;
}

void quatHoldGetDebug(const quatHold_t *hold, int axis, int16_t out[QUATHOLD_DEBUG_COUNT])
{
    out[0] = lrintf(constrainf(hold->ErrorDeg[axis] * 10.0f, -32767.0f, 32767.0f));
    out[1] = lrintf(hold->StallTime[axis] * 1000.0f);
    out[2] = lrintf(hold->BleedTime[axis] * 1000.0f);
    out[3] = hold->RecaptureCount;
    out[4] = hold->LastRecaptureAxis;
    out[5] = (hold->Tracking[FD_ROLL] ? 1 : 0) | (hold->Tracking[FD_PITCH] ? 2 : 0) | (hold->Tracking[FD_YAW] ? 4 : 0)
           | (hold->Lost[axis] ? 8 : 0);
}

float quatHoldApply(quatHold_t *hold, int axis, float pidSetpoint)
{
    if (!hold->Active) {
        return pidSetpoint;
    }

    // The per-axis activity gate and the shared quaternion-error work only need computing once
    // per PID loop iteration, not once per axis call -- do that work on the first axis touched
    // each iteration and cache it.
    if (axis == FD_ROLL) {
        // Deliberately not gated on isAirborne() -- see the pre-airborne attenuation below
        // instead. Forcing tracking (pure passthrough) whenever grounded, as this used to, meant
        // a hold gave zero correction authority on the bench no matter how long you sat there,
        // unlike angleModeApply, which still
        // corrects pre-airborne, just at reduced strength.
        const pidAxisData_t *pidData = pidGetAxisData();
        const float dT = pidGetDT();

        for (int i = 0; i < 3; i++) {
            if (hold->BleedTime[i] > 0.0f) {
                hold->BleedTime[i] = fmaxf(0.0f, hold->BleedTime[i] - dT);
            }
            if (hold->FadeTime[i] > 0.0f) {
                hold->FadeTime[i] = fmaxf(0.0f, hold->FadeTime[i] - dT);
            }

            const bool stickOut = fabsf(getDeflection(i)) > hold->Deadband;
            if (hold->Free[i] || stickOut) {
                hold->Tracking[i] = true;
                hold->SettleTime[i] = 0.0f;
                hold->Lost[i] = false;
                // The pilot has this axis: a lost target's fading correction would oppose them
                if (stickOut) {
                    hold->FadeTime[i] = 0.0f;
                }
            } else if (hold->Tracking[i]) {
                hold->SettleTime[i] += dT;

                // A lost axis waits for the rotation to really stop (see HOLD_LOST_ERROR_DEG)
                const bool settled = fabsf(pidData[i].gyroRate) < HOLD_SETTLE_RATE;
                if (settled || (!hold->Lost[i] && hold->SettleTime[i] >= HOLD_SETTLE_MAX_S)) {
                    hold->Tracking[i] = false;
                    hold->Lost[i] = false;
                }
            }
        }

        quaternion qCurrent;
        getQuaternion(&qCurrent);

        quaternion qCurrentConj = { .w = qCurrent.w, .x = -qCurrent.x, .y = -qCurrent.y, .z = -qCurrent.z };

        quaternion qError;
        imuQuaternionMultiplication(&qCurrentConj, &hold->qTarget, &qError);

        // Shortest-path sign correction -- q and -q represent the same physical rotation, but
        // without this the error can decompose onto the "long way around" axis instead of the
        // direct one.
        if (qError.w < 0.0f) {
            qError.w = -qError.w;
            qError.x = -qError.x;
            qError.y = -qError.y;
            qError.z = -qError.z;
        }

        // One free axis: hold only where it points (see quatHoldSetFree). Without this, rotation
        // about the free axis -- e.g. torque roll in a thrust-vector hang -- leaves the held
        // offset on the other two axes expressed in a turning body frame, so the held direction
        // drifts with the roll. Zeroing the free axis's component (the qKeep step below) alone
        // does not remove the twist exactly.
        int freeAxis = -1;
        int freeCount = 0;
        for (int i = 0; i < 3; i++) {
            if (hold->Free[i]) {
                freeAxis = i;
                freeCount++;
            }
        }
        if (freeCount == 1) {
            quatHoldSwing(&qError, freeAxis);
        }

        // Target lost (see HOLD_LOST_ERROR_DEG): the error is a single rotation of
        // 2 * asin(|vector part|), so this is error > HOLD_LOST_ERROR_DEG. Caught long before
        // 180 degrees, since the aircraft turns far less than that in one loop. Frozen axes only:
        // an axis the pilot has just taken still has its old error in qTarget this loop (it is
        // closed below), and that must not count against the axes still holding.
        float frozenErrorSq = 0.0f;
        const float qErrorAxis[3] = { qError.x, qError.y, qError.z };
        for (int i = 0; i < 3; i++) {
            if (!hold->Tracking[i]) {
                frozenErrorSq += sq(qErrorAxis[i]);
            }
        }
        if (frozenErrorSq > sq(sin_approx(DEGREES_TO_RADIANS(HOLD_LOST_ERROR_DEG / 2.0f)))) {
            int lostAxis = -1;
            for (int i = 0; i < 3; i++) {
                if (!hold->Tracking[i]) {
                    hold->Tracking[i] = true;
                    hold->Lost[i] = true;
                    hold->SettleTime[i] = 0.0f;
                    hold->StallTime[i] = 0.0f;
                    hold->BleedTime[i] = HOLD_STALL_BLEED_S;
                    // What this axis was commanding last loop, including what is left of an
                    // earlier fade. Made relative to the incoming setpoint in the axis's own call
                    // below (FadeCapture), where that setpoint is known.
                    hold->FadeRate[i] = hold->Rate[i] + hold->FadeRate[i] * (hold->FadeTime[i] / HOLD_LOST_FADE_S);
                    hold->FadeTime[i] = HOLD_LOST_FADE_S;
                    hold->FadeCapture[i] = true;
                    if (lostAxis < 0 || fabsf(hold->ErrorDeg[i]) > fabsf(hold->ErrorDeg[lostAxis])) {
                        lostAxis = i;
                    }
                }
            }
            if (lostAxis >= 0) {
                hold->RecaptureCount = (hold->RecaptureCount + 1) & 0x7FFF;
                hold->LastRecaptureAxis = lostAxis;
            }
        }

        // Standard geometric attitude-control error term (2 * vector part), singularity-free
        // across the full 0-180 degree range, unlike an axis-angle/acos decomposition. All three
        // axes feed this vector.
        float errorDeg[3] = {
            (2.0f * qError.x) / M_RADf,
            (2.0f * qError.y) / M_RADf,
            (2.0f * qError.z) / M_RADf,
        };

        for (int i = 0; i < 3; i++) {
            hold->ErrorDeg[i] = errorDeg[i];
        }

        // Stall detection uses the raw error (before the pre-airborne attenuation below), since
        // that's the true distance from the held attitude. Sends a stalled axis back through the
        // tracking path -- which re-aims just that axis's target at the current attitude -- and
        // lets the normal settle logic above hand it back to frozen a loop or two later.
        for (int i = 0; i < 3; i++) {
            if (!hold->Tracking[i] && fabsf(errorDeg[i]) > HOLD_STALL_ERROR_DEG
                && fabsf(pidData[i].gyroRate) < HOLD_STALL_RATE) {
                hold->StallTime[i] += dT;

                if (hold->StallTime[i] >= HOLD_STALL_TIME_S) {
                    hold->Tracking[i] = true;
                    hold->SettleTime[i] = 0.0f;
                    hold->StallTime[i] = 0.0f;
                    hold->BleedTime[i] = HOLD_STALL_BLEED_S;
                    hold->RecaptureCount = (hold->RecaptureCount + 1) & 0x7FFF;
                    hold->LastRecaptureAxis = i;
                }
            } else {
                hold->StallTime[i] = 0.0f;
            }
        }

        // Same pre-airborne attenuation angleModeApply
        // use, so the mode can be armed/tested on the ground without snapping at full strength --
        // reduced authority, not the zero authority a hard isAirborne() gate on tracking used to
        // give (see above). Applied to all three axes uniformly, since all three go through the
        // same track/freeze machinery.
        if (!isAirborne()) {
            errorDeg[0] *= 0.25f;
            errorDeg[1] *= 0.25f;
            errorDeg[2] *= 0.25f;
        }

        // Correction rates: only the axes that are actually frozen this loop are being asked to
        // move anything, so only they take part in the magnitude clamp below -- a tracking axis
        // isn't part of the correction at all (it's a pure pidSetpoint passthrough, same as
        // before), and folding its raw error into the clamp vector would distort the frozen axes'
        // rotation direction for no reason.
        float magnitude = 0.0f;
        for (int i = 0; i < 3; i++) {
            if (!hold->Tracking[i]) {
                hold->Rate[i] = errorDeg[i] * hold->Gain;
                magnitude += sq(hold->Rate[i]);
            } else {
                hold->Rate[i] = 0.0f;
            }
        }
        magnitude = sqrtf(magnitude);

        if (magnitude > hold->MaxRate && magnitude > 0.0f) {
            const float scale = hold->MaxRate / magnitude;
            for (int i = 0; i < 3; i++) {
                if (!hold->Tracking[i]) {
                    hold->Rate[i] *= scale;
                }
            }
        }

        // Advance qTarget so a tracking axis's error is ~0 again next loop (seamless future
        // freeze) while a frozen axis's held offset is carried forward completely unchanged.
        // This is a per-axis partial version of "getQuaternion(&hold->qTarget)" (the old
        // all-tracking capture): qError's vector part is, to the small-per-loop-step accuracy
        // this runs at, an axis-separable measure of how far qTarget currently sits from
        // qCurrent along each body axis. Zeroing a tracking axis's component before recomposing
        // says "close that gap"; leaving a frozen axis's component untouched says "keep exactly
        // the offset already held on that axis". Re-deriving qTarget = qCurrent (x) qKeep this
        // way (rather than integrating a running per-axis offset) avoids ever constructing an
        // intermediate Euler triple, which is what would reintroduce gimbal lock/coupling here
        // since any of this mode's 3 axes can legitimately end up frozen near a
        // 90 degree offset from the other two.
        if (hold->Tracking[FD_ROLL] || hold->Tracking[FD_PITCH] || hold->Tracking[FD_YAW]) {
            quaternion qKeep = {
                .x = hold->Tracking[FD_ROLL]  ? 0.0f : qError.x,
                .y = hold->Tracking[FD_PITCH] ? 0.0f : qError.y,
                .z = hold->Tracking[FD_YAW]   ? 0.0f : qError.z,
            };
            qKeep.w = sqrtf(fmaxf(0.0f, 1.0f - sq(qKeep.x) - sq(qKeep.y) - sq(qKeep.z)));

            quaternion qTargetNew;
            imuQuaternionMultiplication(&qCurrent, &qKeep, &qTargetNew);

            const float targetNormRecip = 1.0f / sqrtf(sq(qTargetNew.w) + sq(qTargetNew.x) + sq(qTargetNew.y) + sq(qTargetNew.z));
            qTargetNew.w *= targetNormRecip;
            qTargetNew.x *= targetNormRecip;
            qTargetNew.y *= targetNormRecip;
            qTargetNew.z *= targetNormRecip;

            hold->qTarget = qTargetNew;
        }
        // else: every axis is frozen -- leave qTarget completely untouched rather than
        // recomputing an identical result through the quaternion algebra above, so a long hold
        // can't accumulate floating-point drift loop after loop.
    }

    // A lost target's command fades into the incoming setpoint (see HOLD_LOST_ERROR_DEG): a blend
    // from what the hold was commanding, not an addition, so a hold fed a setpoint that already
    // carries another hold's fade (TV HOLD after ATT HOLD, tv_pid.c) does not add a second one
    if (hold->FadeCapture[axis]) {
        hold->FadeRate[axis] -= pidSetpoint;
        hold->FadeCapture[axis] = false;
    }
    const float fade = hold->FadeRate[axis] * (hold->FadeTime[axis] / HOLD_LOST_FADE_S);

    if (hold->Tracking[axis]) {
        return pidSetpoint + fade;
    }

    // Frozen again before the fade ended (the rotation stopped quickly): the new target's
    // correction, with the rest of the fade still on top, so the old command doesn't drop out
    return hold->Rate[axis] + fade;
}

#endif
