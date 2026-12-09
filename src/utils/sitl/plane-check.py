#!/usr/bin/env python3
"""
SITL closed-loop check: the firmware flies a JSBSim fixed-wing model.

    pip install jsbsim
    python3 src/utils/sitl/plane-check.py obj/main/wingflight_SITL.elf <models>/jsbsim/aircraft

<models> is a checkout of https://github.com/WingFlight/wingflight-sim-models. The
model starts in the air (60 m up, 20 m/s, level) and is held there while the
firmware arms with ANGLE (self-level) on; then it flies:

  1. sticks centred: the wings stay level (within 15 deg; ANGLE is at a quarter of its
     authority until the airborne state latches)
  2. right roll stick for 1 s: the model banks right (the sign through mixer, output
     and model)
  3. stick centred again: ANGLE levels the wings within 4 s
  4. all the while: no crash, the model stays above 20 m and its attitude sane

The servo outputs drive the model as the wingflight-sitl-hitl JSBSim bridge does
(S1/S2 ailerons differenced around 1500 us, S3 elevator, S4 rudder, M1 throttle),
and the FDM packets are built the same way. Ports 5761, 9002 and 9003 must be free.
PLANE_TRACE=1 prints the attitude every half second.
"""

import importlib.util
import math
import os
import shutil
import socket
import struct
import sys
import tempfile
import threading
import time

import jsbsim

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("smoke", os.path.join(HERE, "..", "sitl-smoke-test.py"))
smoke = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(smoke)
Failure, Sitl, Msp, cli, connect_uart1, log = (smoke.Failure, smoke.Sitl, smoke.Msp, smoke.cli,
                                               smoke.connect_uart1, smoke.log)

AIRCRAFT = "wingflight_3d_2m"
FDM_RATE = 250                      # packets per second, as the bridge sends them
SUBSTEPS = 4                        # JSBSim steps per packet (1 kHz physics)
G = 9.80665
FT = 0.3048
START_AGL_M = 60.0
START_SPEED_KTS = 40.0              # ~20 m/s
MIN_AGL_M = 20.0
CRUISE_THROTTLE = 1650              # us

ARM_ON = 1900


class Rc(threading.Thread):
    """Sends the sticks over MSP RX at 50 Hz and polls the arming state."""

    def __init__(self, msp):
        super().__init__(daemon=True)
        self.msp = msp
        self.frame = smoke.rc_frame()
        self.armed = False
        self.flags = []
        self.status_seen = False    # flags/armed are only meaningful once a status came back
        self.error = None
        self.running = True

    def run(self):
        n = 0
        try:
            while self.running:
                self.msp.rc(self.frame)
                if n % 10 == 0:
                    self.armed, self.flags = self.msp.status()
                    self.status_seen = True
                n += 1
                time.sleep(0.02)
        except Exception as e:      # reported by the main loop
            self.error = e

    def set(self, **sticks):
        # AUX2 high: ANGLE (see configure())
        frame = smoke.rc_frame(**sticks)
        frame[5] = ARM_ON
        self.frame = frame


class Model:
    """The JSBSim aircraft, its actuators set from the firmware's output packets."""

    def __init__(self, aircraft_dir):
        self.fdm = jsbsim.FGFDMExec(None)
        self.fdm.set_debug_level(0)
        self.fdm.set_aircraft_path(aircraft_dir)
        self.fdm.set_engine_path(os.path.join(aircraft_dir, AIRCRAFT, "Engines"))
        if not self.fdm.load_model(AIRCRAFT):
            raise Failure("JSBSim could not load %s from %s" % (AIRCRAFT, aircraft_dir))
        self.fdm.set_dt(1.0 / (FDM_RATE * SUBSTEPS))
        fdm = self.fdm
        fdm["ic/terrain-elevation-ft"] = 0.0
        fdm["ic/h-agl-ft"] = START_AGL_M / FT
        fdm["ic/vc-kts"] = START_SPEED_KTS
        fdm["ic/alpha-deg"] = 2.0
        fdm["ic/gamma-deg"] = 0.0
        fdm["ic/psi-true-deg"] = 0.0
        fdm.run_ic()
        fdm["propulsion/set-running"] = -1
        self.h0_ft = fdm["position/h-sl-ft"]

    @staticmethod
    def _quat(phi, theta, psi):
        cphi, sphi = math.cos(phi / 2), math.sin(phi / 2)
        cth, sth = math.cos(theta / 2), math.sin(theta / 2)
        cpsi, spsi = math.cos(psi / 2), math.sin(psi / 2)
        return (cphi * cth * cpsi + sphi * sth * spsi, sphi * cth * cpsi - cphi * sth * spsi,
                cphi * sth * cpsi + sphi * cth * spsi, cphi * cth * spsi - sphi * sth * cpsi)

    def packet(self, moving=True):
        """fdm_packet (136 bytes). Held (not moving): at rest in the start attitude."""
        f = self.fdm
        phi, theta, psi = f["attitude/phi-rad"], f["attitude/theta-rad"], f["attitude/psi-rad"]
        if moving:
            rates = (f["velocities/p-rad_sec"], f["velocities/q-rad_sec"], f["velocities/r-rad_sec"])
            acc = (f["accelerations/n-pilot-x-norm"] * G, f["accelerations/n-pilot-y-norm"] * G,
                   f["accelerations/n-pilot-z-norm"] * G)
        else:
            rates = (0.0, 0.0, 0.0)
            # gravity alone, as the accelerometer senses it at rest (NED body, 1 g up)
            acc = (G * math.sin(theta), -G * math.sin(phi) * math.cos(theta),
                   -G * math.cos(phi) * math.cos(theta))
        return struct.pack("<17d", f.get_sim_time(), *rates, *acc, *self._quat(phi, theta, psi),
                           f["velocities/v-north-fps"] * FT, f["velocities/v-east-fps"] * FT,
                           f["velocities/v-down-fps"] * FT, 0.0, 0.0,
                           -(f["position/h-sl-ft"] - self.h0_ft) * FT)

    @staticmethod
    def _surface(us):
        if us <= 0:
            return 0.0
        return max(-1.0, min(1.0, (us - 1500.0) / 500.0))

    def actuate(self, outputs):
        motors, servos = outputs[:4], outputs[4:12]
        f = self.fdm
        f["fcs/aileron-cmd-norm"] = 0.5 * (self._surface(servos[0]) - self._surface(servos[1]))
        f["fcs/elevator-cmd-norm"] = self._surface(servos[2])
        f["fcs/rudder-cmd-norm"] = self._surface(servos[3])
        f["fcs/throttle-cmd-norm"] = max(0.0, min(1.0, motors[0]))

    def step(self):
        for _ in range(SUBSTEPS):
            self.fdm.run()

    def bank_deg(self):
        return math.degrees(self.fdm["attitude/phi-rad"])

    def pitch_deg(self):
        return math.degrees(self.fdm["attitude/theta-rad"])

    def agl_m(self):
        return self.fdm["position/h-agl-ft"] * FT


def configure(elf, rundir):
    sitl = Sitl(elf, rundir, "1-first-start")
    try:
        if sitl.wait(30) != 0:
            raise Failure("first start did not write the defaults")
    finally:
        sitl.stop()     # also on a timeout, so the process doesn't keep the ports
    sitl = Sitl(elf, rundir, "2-config")
    try:
        sock = connect_uart1(sitl)
        # ARM on AUX1, ANGLE on AUX2 (permanent box ids 0 and 1)
        out = cli(sock, ["aux 0 0 0 1700 2100 0 0", "aux 1 1 1 1700 2100 0 0", "save"])
        sock.close()
        if sitl.wait(15) != 0:
            raise Failure("configuration was not saved\n%s" % out)
    finally:
        sitl.stop()
    log("PASS configured: ARM on AUX1, ANGLE on AUX2")


def fly(elf, rundir, aircraft_dir):
    model = Model(aircraft_dir)
    out_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    out_sock.bind(("127.0.0.1", smoke.OUTPUT_PORT))
    out_sock.setblocking(False)
    fdm_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fdm_addr = ("127.0.0.1", smoke.FDM_PORT)
    outputs = [0.0] * 4 + [1500.0] * 8

    sitl = Sitl(elf, rundir, "3-fly")
    rc = None
    stop = threading.Event()

    def hold_feed():
        # Held in the start attitude until released
        while not stop.is_set():
            fdm_sock.sendto(model.packet(moving=False), fdm_addr)
            time.sleep(1.0 / FDM_RATE)

    holder = threading.Thread(target=hold_feed, daemon=True)
    holder.start()
    try:
        msp = Msp(connect_uart1(sitl))
        msp.request(smoke.MSP_ACC_CALIBRATION)
        rc = Rc(msp)
        rc.set(throttle=1000, aux1=1000)
        rc.start()

        deadline = time.time() + 30
        seen = None
        while time.time() < deadline:
            time.sleep(0.2)
            if rc.error:
                raise Failure("RC: %s" % rc.error)
            if rc.status_seen and not rc.flags:
                break
            if rc.status_seen and rc.flags != seen:
                log("     waiting on %s" % rc.flags)
                seen = rc.flags
        if not rc.status_seen:
            raise Failure("no MSP status within 30 s")
        if rc.flags:
            raise Failure("arming blockers did not clear within 30 s: %s" % rc.flags)
        rc.set(throttle=1000, aux1=ARM_ON)
        deadline = time.time() + 3
        while not rc.armed and time.time() < deadline:
            time.sleep(0.1)
        if not rc.armed:
            raise Failure("not armed: %s" % rc.flags)
        log("PASS armed in the air, ANGLE on, held at %.0f m, %.0f m/s" % (model.agl_m(), START_SPEED_KTS * 0.5144))

        # Release: real-time flight from here
        stop.set()
        holder.join()
        rc.set(throttle=CRUISE_THROTTLE, aux1=ARM_ON)

        t0 = time.perf_counter()
        n = 0
        phases = [  # (until s, roll stick, name)
            (3.0, 1500, "level"),
            (4.0, 1900, "roll right"),
            (8.0, 1500, "recover"),
        ]
        worst = {"level": 0.0, "recover_end": None, "max_bank_roll": -999.0}
        for until, roll, name in phases:
            rc.set(throttle=CRUISE_THROTTLE, aux1=ARM_ON, roll=roll)
            while True:
                t = n / FDM_RATE
                if t >= until:
                    break
                while True:     # newest output packet
                    try:
                        data = out_sock.recv(256)
                    except (BlockingIOError, socket.timeout):
                        break
                    except OSError:
                        break
                    if len(data) >= 48:
                        outputs = list(struct.unpack_from("<12f", data))
                model.actuate(outputs)
                model.step()
                fdm_sock.sendto(model.packet(), fdm_addr)
                n += 1

                bank, pitch, agl = model.bank_deg(), model.pitch_deg(), model.agl_m()
                if agl < MIN_AGL_M or abs(pitch) > 60 or not all(map(math.isfinite, (bank, pitch, agl))):
                    raise Failure("%s, t=%.1f s: bank %.0f deg, pitch %.0f deg, %.1f m up"
                                  % (name, t, bank, pitch, agl))
                if name == "level" and t > 1.0:
                    worst["level"] = max(worst["level"], abs(bank))
                if name == "roll right":
                    worst["max_bank_roll"] = max(worst["max_bank_roll"], bank)
                if rc.error:
                    raise Failure("RC: %s" % rc.error)
                if os.environ.get("PLANE_TRACE") and n % (FDM_RATE // 2) == 0:
                    f = model.fdm
                    log("       t=%.1f bank %+.3f pitch %+.3f agl %.2f p %+.3f ail %+.3f thr %.2f simt %.2f"
                        % (t, bank, pitch, agl, f["velocities/p-rad_sec"], f["fcs/aileron-cmd-norm"],
                           f["fcs/throttle-cmd-norm"], f.get_sim_time()))

                delay = t0 + n / FDM_RATE - time.perf_counter()
                if delay > 0.002:
                    time.sleep(delay - 0.001)
                while time.perf_counter() < t0 + n / FDM_RATE:
                    pass
            if name == "recover":
                worst["recover_end"] = abs(model.bank_deg())
            log("     %-10s t=%.1f s: bank %+5.1f deg, pitch %+5.1f deg, %.0f m up, armed %s"
                % (name, until, model.bank_deg(), model.pitch_deg(), model.agl_m(), rc.armed))

        late = time.perf_counter() - t0 - n / FDM_RATE
        if not rc.armed:
            raise Failure("disarmed in flight: %s" % rc.flags)
        # Before the airborne state latches (the roll input below does that), ANGLE levels at
        # a quarter of its authority by design (flight/airborne.c), so allow some drift here
        if worst["level"] > 15:
            raise Failure("sticks centred, ANGLE on: banked up to %.0f deg" % worst["level"])
        log("PASS level: bank within %.1f deg with the sticks centred" % worst["level"])
        if worst["max_bank_roll"] < 15:
            raise Failure("right roll stick: bank only %+.0f deg (a negative bank is a sign error)"
                          % worst["max_bank_roll"])
        log("PASS roll right: banked to %+.0f deg" % worst["max_bank_roll"])
        if worst["recover_end"] > 8:
            raise Failure("stick centred: still %.0f deg of bank after 4 s" % worst["recover_end"])
        log("PASS recovered: %.1f deg of bank 4 s after centring the stick (%.0f m up, %.0f ms behind real time)"
            % (worst["recover_end"], model.agl_m(), late * 1000))
    finally:
        stop.set()
        if rc:
            rc.running = False
        sitl.stop()
        out_sock.close()
        fdm_sock.close()


def main():
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    elf = os.path.abspath(sys.argv[1])
    aircraft_dir = os.path.abspath(sys.argv[2])
    rundir = tempfile.mkdtemp(prefix="wingflight-plane-")
    try:
        configure(elf, rundir)
        fly(elf, rundir, aircraft_dir)
    except Failure as e:
        log("FAIL %s" % e)
        for name in sorted(os.listdir(rundir)):
            if name.endswith(".log"):
                with open(os.path.join(rundir, name), errors="replace") as f:
                    log("---- %s (last 2000 chars) ----\n%s" % (name, f.read()[-2000:]))
        return 1
    finally:
        shutil.rmtree(rundir, ignore_errors=True)
    log("SITL plane check passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
