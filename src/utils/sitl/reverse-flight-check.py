#!/usr/bin/env python3
"""SITL checks for bidirectional (4D) throttle and reverse flight.

    make TARGET=SITL
    python3 src/utils/sitl/reverse-flight-check.py obj/main/wingflight_SITL.elf

Starts SITL in a fresh temporary directory three times: to write the defaults, to apply the
4D test config through the CLI (the save ends the process), and for the checks:
  RC      -> MSP_SET_RAW_RC on TCP 5761 (streamed at 50 Hz)
  queries -> MSP v1/v2 on TCP 5763
  sensors -> fdm_packet to UDP 9003 (fake gyro: rates follow the sticks, so the
             airborne latch can be triggered; level attitude otherwise)
  outputs <- servo_packet from UDP 9002 (motor_speed[4], servo[8] us)

Uses only the Python standard library. Ports 5761, 5763, 9002 and 9003 must be free.
"""
import os, shutil, socket, struct, subprocess, sys, tempfile, threading, time

HOST = "127.0.0.1"
RC_PORT, MSP_PORT, FDM_PORT, OUT_PORT = 5761, 5763, 9003, 9002
G = 9.80665

MSP_STATUS, MSP_SET_RAW_RC, MSP_SET_MODE_RANGE, MSP_ACC_CAL = 101, 200, 35, 205
MSP_BOXIDS, MSP_MODE_RANGES = 119, 34
MSP2_RF_CONFIG, MSP2_RF_SET_CONFIG, MSP2_RF_STATUS = 0x5F42, 0x5F43, 0x5F44
MSP2_BASE_MODE_CONFIG, MSP2_SET_BASE_MODE_CONFIG = 0x5F3E, 0x5F3F
MSP2_TRIM_CAPTURE, MSP2_SET_TRIM_CAPTURE = 0x5F40, 0x5F41
RF_SETTINGS_SIZE, RF_CONFIG_SIZE = 21, 24   # what SET takes, what GET returns
BOX_ARM, BOX_MANUAL, BOX_THRUST_VECTOR = 0, 59, 63
BOX_TRIM_CAPTURE = 60
BOX_RETIRED = (66,)       # RATE
MSP_SET_MIXER_OVERRIDE = 191
MIXER_IN_TV_ROLL, MIXER_IN_TV_PITCH = 27, 28
MIXER_OVERRIDE_OFF = 2501
ESC_NEUTRAL = 1467                      # set by the config phase
TWIN_LEFT, TWIN_RIGHT = 6, 7            # S7, S8: two-motor tilt servos (0-based)
FLAG_NAMES = ["NO_GYRO", "FAILSAFE", "RX_FAILSAFE", "BAD_RX_RECOVERY", "BOXFAILSAFE",
              "GOVERNOR", "RPM_SIGNAL", "THROTTLE", "ANGLE", "BOOT_GRACE_TIME",
              "NOPREARM", "LOAD", "CALIBRATING", "CLI", "NO_ARM_SWITCH", "BST", "MSP",
              "PARALYZE", "GPS", "RESC", "RPMFILTER", "REBOOT_REQUIRED",
              "DSHOT_BITBANG", "ACC_CALIBRATION", "MOTOR_PROTOCOL", "OVERRIDE",
              "RX_INPUT_BACKUP", "ARM_SWITCH"]
STATES = ["off", "disarmed", "ground", "motorStopped", "forward", "handover", "reverse"]

results = []


def check(name, ok, detail=""):
    results.append((name, ok))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}" + (f"  -- {detail}" if detail else ""), flush=True)


def flags_str(f):
    return "|".join(n for i, n in enumerate(FLAG_NAMES) if f & (1 << i)) or "(none)"


def crc8_dvb_s2(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


class Msp:
    def __init__(self, port):
        self.sock = socket.create_connection((HOST, port), timeout=2)
        self.lock = threading.Lock()
        self.buf = b""

    def send_v1(self, cmd, payload=b""):
        crc = len(payload) ^ cmd
        for b in payload:
            crc ^= b
        self.sock.sendall(b"$M<" + bytes([len(payload), cmd]) + payload + bytes([crc]))

    def send_v2(self, cmd, payload=b""):
        body = struct.pack("<BHH", 0, cmd, len(payload)) + payload
        self.sock.sendall(b"$X<" + body + bytes([crc8_dvb_s2(body)]))

    def _read(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("MSP socket closed")
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def recv(self, want, timeout=1.0):
        """Next reply for command `want`; skips others."""
        end = time.time() + timeout
        while time.time() < end:
            # resync on '$'
            while True:
                c = self._read(1)
                if c == b"$":
                    break
            kind = self._read(2)
            if kind[0:1] == b"M":
                size, cmd = self._read(2)
                payload = self._read(size)
                self._read(1)
                err = kind[1:2] == b"!"
            elif kind[0:1] == b"X":
                _, cmd, size = struct.unpack("<BHH", self._read(5))
                payload = self._read(size)
                self._read(1)
                err = kind[1:2] == b"!"
            else:
                continue
            if cmd == want:
                return None if err else payload
        raise TimeoutError(f"no reply for {want:#x}")

    def query(self, cmd, payload=b"", v2=False):
        with self.lock:
            (self.send_v2 if v2 or cmd > 254 else self.send_v1)(cmd, payload)
            return self.recv(cmd)


class Sim:
    """RC streamer, fake FDM and output listener."""

    def __init__(self):
        self.ch = [1500] * 18
        self.ch[4:8] = [1000, 1000, 1000, 1000]   # AUX1-4 low
        self.rc_on = True
        self.gyro_follow = 0.0      # rad/s per unit of roll stick, to latch "airborne"
        self.pitch_rate = 0.0       # rad/s, injected to see which way the gyro corrects
        self.out = None             # (motor[4], servo[8])
        self.out_t = 0
        self.stop = False
        self.rc = Msp(RC_PORT)
        self.fdm = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.listen = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.listen.bind((HOST, OUT_PORT))
        self.listen.settimeout(0.2)
        for fn in (self._rc_loop, self._fdm_loop, self._out_loop):
            threading.Thread(target=fn, daemon=True).start()

    def set(self, roll=None, pitch=None, thr=None, yaw=None, aux1=None, aux2=None, aux3=None):
        for i, v in ((0, roll), (1, pitch), (2, thr), (3, yaw), (4, aux1), (5, aux2), (6, aux3)):
            if v is not None:
                self.ch[i] = int(v)

    def _rc_loop(self):
        while not self.stop:
            if self.rc_on:
                try:
                    self.rc.send_v1(MSP_SET_RAW_RC, struct.pack("<18H", *self.ch))
                    self.rc.sock.setblocking(False)
                    try:
                        while self.rc.sock.recv(4096):
                            pass
                    except (BlockingIOError, OSError):
                        pass
                    self.rc.sock.setblocking(True)
                except OSError:
                    pass
            time.sleep(0.02)

    def _fdm_loop(self):
        t0 = time.time()
        while not self.stop:
            roll = (self.ch[0] - 1500) / 500.0
            p = self.gyro_follow * roll
            pkt = struct.pack("<17d", time.time() - t0, p, self.pitch_rate, 0.0, 0.0, 0.0, -G,
                              1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
            try:
                self.fdm.sendto(pkt, (HOST, FDM_PORT))
            except OSError:
                pass
            time.sleep(0.0025)

    def _out_loop(self):
        while not self.stop:
            try:
                data, _ = self.listen.recvfrom(256)
            except socket.timeout:
                continue
            if len(data) == 48:
                v = struct.unpack("<12f", data)
                self.out = (v[:4], v[4:])
                self.out_t = time.time()

    def motor(self):
        return self.out[0][0] if self.out else None

    def servo(self, i):
        return self.out[1][i] if self.out else None


def status(msp):
    p = msp.query(MSP_STATUS)
    armed = struct.unpack_from("<I", p, 6)[0] & 1
    flags = struct.unpack_from("<I", p, 17)[0]
    return bool(armed), flags


def rf_status(msp):
    p = msp.query(MSP2_RF_STATUS, v2=True)
    ver, en, st, dr, indb, ch = struct.unpack_from("<BBBbBH", p, 0)
    vals = [v / 1000 for v in struct.unpack_from("<6h", p, 7)]
    return dict(enabled=en, state=STATES[st] if st < len(STATES) else st, dir=dr, indb=indb,
                ch=ch, stick=vals[0], motor=vals[1], thrust=vals[2], speed=vals[3],
                vec=vals[4], surf=vals[5])


def step(us):
    return struct.pack("<b", int((us - 1500) / 5))


def mode_range(msp, slot, box, aux, lo, hi):
    msp.query(MSP_SET_MODE_RANGE, bytes([slot, box, aux]) + step(lo) + step(hi))


def cli(cmds):
    s = socket.create_connection((HOST, MSP_PORT), timeout=3)
    out = b""

    # Read after every command: "save" resets SITL, and on Windows the reset connection
    # drops whatever was still unread
    def drain(wait):
        nonlocal out
        s.settimeout(wait)
        try:
            while True:
                chunk = s.recv(65536)
                if not chunk:
                    return
                out += chunk
                s.settimeout(0.05)
        except (socket.timeout, OSError):
            pass

    s.sendall(b"#\r\n")
    drain(0.5)
    for c in cmds:
        s.sendall(c.encode() + b"\r\n")
        drain(0.15)
    drain(0.5)
    s.close()
    return out.decode(errors="replace")


def do_config():
    out = cli([
        "set throttle_mode = BIDIRECTIONAL",
        "set motor_control_mode = 1,1,1,1",   # SITL has four motor outputs
        "set reverse_yaw_gyro = THRUST",      # rudder linked to the gimbal yaw
        "mixer rule 5 set TP S5 1000 0",
        # Two-motor roll as the Configurator's mixer setup builds it with Roll and
        # Pitch ticked (thrust_vector_rules.js): each tilt servo SET pitch, ADD roll,
        # roll against each other. On S7/S8, away from the servos the checks use.
        "mixer rule 10 set TP S7 1000 0 1000",
        "mixer rule 11 add TR S7 1000 0 1000",
        "mixer rule 12 set TP S8 1000 0 1000",
        "mixer rule 13 add TR S8 -1000 0 -1000",
        f"set esc_neutral = {ESC_NEUTRAL}",
        "get esc_neutral",
        "get throttle_mode",
        "get reverse_yaw_gyro",
        "save",
    ])
    print(out[-1500:])
    check("config: no CLI errors", "###ERROR" not in out)
    for line in ("throttle_mode = BIDIRECTIONAL", "reverse_yaw_gyro = THRUST",
                 f"esc_neutral = {ESC_NEUTRAL}"):
        check(f"config: {line}", line in out)


def wait(sim, msp, secs, sample=None):
    end = time.time() + secs
    while time.time() < end:
        if sample:
            sample()
        time.sleep(0.01)


def rf_config(msp):
    return msp.query(MSP2_RF_CONFIG, v2=True)


def esc_neutral_of(cfg):
    return struct.unpack_from("<H", cfg, 18)[0]


def set_payload(cfg, neutral):
    """MSP2_WING_SET_REVERSE_FLIGHT_CONFIG from a GET reply: its first 21 bytes."""
    return cfg[:18] + struct.pack("<H", neutral) + cfg[20:RF_SETTINGS_SIZE]


def check_msp_config(msp):
    cfg = rf_config(msp)
    check(f"config reply is version 1, {RF_CONFIG_SIZE} bytes", len(cfg) == RF_CONFIG_SIZE and cfg[0] == 1, f"{len(cfg)}")
    check("throttle mode, yaw gyro and motors as configured",
          cfg[1] == 1 and list(cfg[14:17]) == [0, 0, 1] and cfg[20] & 0x0F == 0x0F, cfg.hex(" "))
    check("neutral is mid stick", struct.unpack_from("<H", cfg, 21)[0] == 1500)
    check("esc_neutral survived save and restart", esc_neutral_of(cfg) == ESC_NEUTRAL,
          f"{esc_neutral_of(cfg)}")

    ok = msp.query(MSP2_RF_SET_CONFIG, set_payload(cfg, 1480), v2=True)
    after = rf_config(msp)
    check("SET changes esc_neutral", ok is not None and esc_neutral_of(after) == 1480,
          f"{esc_neutral_of(after)}")
    check("SET keeps the other settings", after[:18] + after[20:] == cfg[:18] + cfg[20:])

    msp.query(MSP2_RF_SET_CONFIG, set_payload(cfg, 5000), v2=True)
    check("esc_neutral is limited to 2000", esc_neutral_of(rf_config(msp)) == 2000)

    good = set_payload(cfg, 1500)
    for name, payload in (("a longer payload", cfg), ("a shorter payload", good[:-1]),
                          ("another version", b"\x02" + good[1:])):
        check(f"SET refuses {name}", msp.query(MSP2_RF_SET_CONFIG, payload, v2=True) is None)

    msp.query(MSP2_RF_SET_CONFIG, set_payload(cfg, ESC_NEUTRAL), v2=True)
    check("back to the saved settings", rf_config(msp) == cfg)


def check_trim_capture_and_retired_modes(msp):
    """RATE is gone; TRIM CAPTURE is offered, assignable and its messages work."""
    boxes = msp.query(MSP_BOXIDS)
    for box in BOX_RETIRED:
        check(f"box {box} is not offered", box not in boxes)
        check(f"box {box} can't be assigned", msp.query(
            MSP_SET_MODE_RANGE, bytes([3, box, 2]) + step(900) + step(1700)) is None)
        # Linked to one: ANGLE without its link would be on by itself
        check(f"a condition linked to box {box} is refused", msp.query(
            MSP_SET_MODE_RANGE, bytes([3, 1, 2]) + step(900) + step(1700) + bytes([1, box])) is None)
        ranges = msp.query(MSP_MODE_RANGES)
        check(f"and its slot is empty (box {box})", ranges[12] == 0 and ranges[14] == ranges[15], ranges[12:16].hex(" "))

    check(f"box {BOX_TRIM_CAPTURE} is offered", BOX_TRIM_CAPTURE in boxes)
    ok = msp.query(MSP_SET_MODE_RANGE,
                   bytes([3, BOX_TRIM_CAPTURE, 2]) + step(1700) + step(2100))
    ranges = msp.query(MSP_MODE_RANGES)
    check(f"box {BOX_TRIM_CAPTURE} can be assigned",
          ok is not None and ranges[12] == BOX_TRIM_CAPTURE and ranges[14] != ranges[15],
          ranges[12:16].hex(" "))

    # A fresh board has no trim captured or saved: payload version 2, state IDLE, flags 0,
    # 3 x S16 saved and 3 x S16 in use zero, reason none.
    trim = msp.query(MSP2_TRIM_CAPTURE, v2=True)
    check("trim capture read: version 2, 16 bytes, idle and zero",
          len(trim) == 16 and trim[0] == 2 and trim[1] == 0 and trim[2] == 0 and trim[3:16] == bytes(13),
          trim.hex(" "))

    # Ground save over MSP: sticks are centred, so after ~1 s the capture completes
    ok = msp.query(MSP2_SET_TRIM_CAPTURE, b"\x01", v2=True)
    time.sleep(2.2)
    trim = msp.query(MSP2_TRIM_CAPTURE, v2=True)
    saved = struct.unpack_from("<3h", trim, 3)
    in_use = struct.unpack_from("<3h", trim, 9)
    check("trim capture save: captured, saved flag, near-zero trim",
          ok is not None and trim[1] == 2 and trim[2] == 1 and saved == (0, 0, 0) and in_use == (0, 0, 0)
          and trim[15] == 0, trim.hex(" "))

    ok = msp.query(MSP2_SET_TRIM_CAPTURE, b"\x02", v2=True)
    trim = msp.query(MSP2_TRIM_CAPTURE, v2=True)
    check("trim capture clear: saved trim zero",
          ok is not None and struct.unpack_from("<3h", trim, 3) == (0, 0, 0) and trim[9:15] == bytes(6),
          trim.hex(" "))
    check("trim capture refuses an unknown action",
          msp.query(MSP2_SET_TRIM_CAPTURE, b"\x03", v2=True) is None)


def check_msp_base_mode(msp):
    """The lock, the old rate_mode byte (now 0, ignored in the SET) and damped_stick_rate at the end
    of MSP2_WING_BASE_MODE_CONFIG, optional in the SET."""
    get = lambda: msp.query(MSP2_BASE_MODE_CONFIG, v2=True)
    put = lambda payload: msp.query(MSP2_SET_BASE_MODE_CONFIG, payload, v2=True)
    cfg = get()
    check("base mode reply: version 5, 22 bytes, the RATE bytes 0, stick rates off",
          len(cfg) == 22 and cfg[0] == 5 and cfg[10] == 0 and cfg[15] == 0 and cfg[16:] == bytes(6), cfg.hex(" "))
    lock = bytes([40, 25, 8, 15])
    ok = put(cfg[1:10] + cfg[11:16] + struct.pack("<3H", 800, 260, 9999))
    rates = struct.pack("<3H", 800, 260, 2000)
    check("SET of 20 bytes takes the stick rates, limited to 2000",
          ok is not None and get()[11:] == cfg[11:16] + rates, get().hex(" "))
    ok = put(cfg[1:10] + lock + b"\x05")
    check("SET of 14 bytes takes the DAMPED lock, ignores rate_mode, keeps the stick rates",
          ok is not None and get()[11:] == lock + b"\x00" + rates, get().hex(" "))
    ok = put(cfg[1:10] + cfg[11:15])
    check("SET of 13 bytes takes the lock",
          ok is not None and get()[11:] == cfg[11:15] + b"\x00" + rates, get().hex(" "))
    put(cfg[1:10] + lock + b"\x05")
    ok = put(cfg[1:10])
    check("SET of 9 bytes keeps them all", ok is not None and get()[11:] == lock + b"\x00" + rates, get().hex(" "))
    check("SET refuses 10 bytes", put(cfg[1:10] + b"\x05") is None)
    check("SET refuses the reply's own length", put(cfg) is None)
    put(cfg[1:10] + cfg[11:])
    check("base mode settings restored", get()[:10] + get()[11:] == cfg[:10] + cfg[11:])


def override(msp, index, value):
    msp.query(MSP_SET_MIXER_OVERRIDE, struct.pack("<Bh", index, value))


def twin_servos(sim, msp, roll, pitch):
    override(msp, MIXER_IN_TV_ROLL, roll)
    override(msp, MIXER_IN_TV_PITCH, pitch)
    time.sleep(0.4)
    return sim.servo(TWIN_LEFT) - 1500, sim.servo(TWIN_RIGHT) - 1500


def check_twin_roll(sim, msp):
    """Two-motor thrust vector roll: the mixer rules the Configurator builds move the
    two tilt servos against each other for roll and together for pitch."""
    left, right = twin_servos(sim, msp, 0, 0)
    check("twin tilt servos centred", abs(left) < 2 and abs(right) < 2, f"{left:+.0f} {right:+.0f}")

    left, right = twin_servos(sim, msp, 500, 0)
    check("TV roll tilts the two motors against each other",
          left > 100 and right < -100 and abs(left + right) < 5, f"{left:+.0f} {right:+.0f}")

    left, right = twin_servos(sim, msp, 0, 500)
    check("TV pitch tilts the two motors together",
          left > 100 and right > 100 and abs(left - right) < 5, f"{left:+.0f} {right:+.0f}")

    left, right = twin_servos(sim, msp, 300, 300)
    check("TV roll and pitch mix like elevons", left > right + 100, f"{left:+.0f} {right:+.0f}")

    override(msp, MIXER_IN_TV_ROLL, MIXER_OVERRIDE_OFF)
    override(msp, MIXER_IN_TV_PITCH, MIXER_OVERRIDE_OFF)
    time.sleep(0.3)


def do_test():
    sim = Sim()
    time.sleep(1.0)
    msp = Msp(MSP_PORT)

    rf = rf_status(msp)
    check("4D enabled in the firmware", rf["enabled"] == 1, str(rf))
    check("disarmed state, factors 1", rf["state"] == "disarmed" and rf["vec"] == 1 and rf["surf"] == 1)

    check_msp_config(msp)
    check_msp_base_mode(msp)
    check_trim_capture_and_retired_modes(msp)
    check_twin_roll(sim, msp)

    # ---- arming prerequisites: wait for sensors, calibrate acc ----
    sim.set(thr=1500, aux1=1000)
    acc_req = False
    last = None
    for _ in range(160):
        armed, flags = status(msp)
        if flags != last:
            print("  waiting, flags:", flags_str(flags))
            last = flags
        if flags & (1 << 23) and not acc_req:
            msp.query(MSP_ACC_CAL)
            acc_req = True
        # only the missing ARM switch may remain
        if not flags & ~(1 << 14) or flags == (1 << 14):
            break
        time.sleep(0.25)
    armed, flags = status(msp)
    print("flags before any ARM switch:", flags_str(flags))
    check("no ARM switch -> NO_ARM_SWITCH", bool(flags & (1 << 14)), flags_str(flags))

    # ARM on AUX1 high, THRUST VECTOR always on (AUX1 full range), MANUAL on AUX2 high,
    # else DAMPED
    mode_range(msp, 0, BOX_ARM, 0, 1700, 2100)
    mode_range(msp, 1, BOX_THRUST_VECTOR, 0, 900, 2100)
    mode_range(msp, 2, BOX_MANUAL, 1, 1700, 2100)
    time.sleep(0.5)
    armed, flags = status(msp)
    check("ARM switch set -> NO_ARM_SWITCH cleared", not flags & (1 << 14), flags_str(flags))

    # ---- throttle off = deadband around mid stick ----
    for us, expect_throttle_flag in ((1000, True), (1600, True), (1530, False), (1500, False)):
        sim.set(thr=us)
        time.sleep(0.4)
        armed, flags = status(msp)
        check(f"stick {us}us: THROTTLE flag {'set' if expect_throttle_flag else 'clear'}",
              bool(flags & (1 << 7)) == expect_throttle_flag, flags_str(flags))

    # ---- arm at mid stick ----
    sim.set(thr=1500)
    for _ in range(40):
        armed, flags = status(msp)
        if not flags:
            break
        time.sleep(0.25)
    check("all arming flags clear at mid stick", flags == 0, flags_str(flags))
    sim.set(aux1=2000)
    for _ in range(40):
        armed, flags = status(msp)
        if armed:
            break
        time.sleep(0.1)
    check("armed with the switch at mid stick", armed, flags_str(flags))
    if not armed:
        return
    time.sleep(0.3)
    rf = rf_status(msp)
    check("on the ground after arming", rf["state"] == "ground", str(rf))
    m = sim.motor()
    check("motor stopped at mid stick", m is not None and abs(m) < 0.005, f"motor_speed={m}")

    # ---- deadband and hysteresis on the motor output ----
    def motor_at(us, hold=0.4):
        sim.set(thr=us)
        time.sleep(hold)
        return sim.motor()

    m = motor_at(1535); check("1535us (+35, in deadband): motor 0", abs(m) < 0.005, f"{m:.3f}")
    m = motor_at(1550); check("1550us (+50): small forward", 0 < m < 0.05, f"{m:.3f}")
    m = motor_at(1450); check("1450us (-50, latched forward, before flip point): motor 0", abs(m) < 0.005, f"{m:.3f}")
    m = motor_at(1430); check("1430us (-70, past -60): reverse", m < 0, f"{m:.3f}")
    m = motor_at(1550); check("1550us (+50, latched reverse, before flip point): motor 0", abs(m) < 0.005, f"{m:.3f}")
    m = motor_at(1959); check("1959us (full forward): motor ~1", m > 0.98, f"{m:.3f}")
    m = motor_at(1041); check("1041us (full reverse): motor ~-1", m < -0.98, f"{m:.3f}")
    rf = rf_status(msp)
    check("ground: factors follow the latched direction", rf["vec"] == -1 and rf["surf"] == -1, str(rf))

    # ---- latch airborne: roll stick with a gyro that follows it ----
    def take_off():
        sim.set(thr=1800)
        sim.gyro_follow = 2.0
        for _ in range(30):
            sim.set(roll=1800); time.sleep(0.4)
            sim.set(roll=1200); time.sleep(0.4)
            if rf_status(msp)["state"] != "ground":
                break
        sim.set(roll=1500)
        sim.gyro_follow = 0.0
        time.sleep(2.0)
    take_off()
    rf = rf_status(msp)
    check("airborne latched, forward flight", rf["state"] == "forward", str(rf))
    check("forward: gimbal and surface factor +1", rf["vec"] == 1 and rf["surf"] == 1, str(rf))

    def gyro_response():
        # Sticks centred, a short pitch rotation: how far the elevator and the gimbal
        # move against it (change from just before, so leftover I doesn't count)
        before = sim.servo(2), sim.servo(4)
        sim.pitch_rate = 0.5
        time.sleep(0.15)
        out = sim.servo(2) - before[0], sim.servo(4) - before[1]
        sim.pitch_rate = 0.0
        time.sleep(0.5)
        return out
    gyro_elev_f, gyro_gim_f = gyro_response()
    print(f"forward, pitch rate: elevator {gyro_elev_f:+.0f} us, gimbal {gyro_gim_f:+.0f} us")

    # ---- the reversal: hold pitch and yaw stick so the outputs show the signs ----
    sim.set(pitch=1700, yaw=1700, thr=1862)       # ~70 % forward
    time.sleep(2.5)
    base_elev, base_gim, base_rud = sim.servo(2), sim.servo(4), sim.servo(3)
    print(f"forward, stick held: elevator S3={base_elev:.0f} gimbal S5={base_gim:.0f} rudder+gimbal S4={base_rud:.0f}")
    t0 = time.time()
    sim.set(thr=1138)                               # ~70 % reverse
    log = []
    while time.time() - t0 < 1.2:
        r = rf_status(msp)
        log.append((time.time() - t0, r, sim.servo(2), sim.servo(3), sim.servo(4)))
    first = lambda cond: next((t for t, r, *_ in log if cond(r)), None)
    t_handover = first(lambda r: r["state"] == "handover")
    t_vec = first(lambda r: r["vec"] < 0)
    t_surf = first(lambda r: r["surf"] < 0)
    print(f"handover at {t_handover}, gimbal flips at {t_vec}, surfaces back at {t_surf} (s after the stick)")
    check("handover state seen", t_handover is not None)
    check("gimbal flips ~55 ms after the stick (40-150 ms)", t_vec is not None and 0.03 <= t_vec <= 0.15, f"{t_vec}")
    check("surfaces back reversed ~280 ms after the stick (200-400 ms)", t_surf is not None and 0.2 <= t_surf <= 0.4, f"{t_surf}")
    wrong = [t for t, r, *_ in log if t_surf and t < t_surf - 0.01 and r["surf"] > 0.05 and t > 0.03]
    # Without the reversal there is no stopping interval to look at: a failure, not a pass
    check("no forward-sign surface while stopping", t_surf is not None and not wrong,
          f"{len(wrong)} samples" if t_surf is not None else "surfaces never reversed")

    # outputs: the stick moves every servo the same way throughout, the handover
    # included (surface gyro off then, stick still live); only the gyro reverses
    sgn = lambda v: (v > 1505) - (v < 1495)
    mid = [x for x in log if x[1]["state"] == "handover" and x[0] > 0.1]
    if mid:
        _, r, elev, rud, gim = mid[len(mid) // 2]
        print(f"mid-handover: elevator {elev:.0f} rudder+gimbal {rud:.0f} gimbal {gim:.0f}  (factors {r['vec']:+.2f}/{r['surf']:+.2f})")
        check("handover: the stick still moves the elevator", sgn(elev) == sgn(base_elev) != 0, f"{elev:.0f}")
    else:
        check("handover: the stick still moves the elevator", False, "no handover sample after 100 ms")
    time.sleep(2.0)
    r = rf_status(msp)
    end_elev, end_gim, end_rud = sim.servo(2), sim.servo(4), sim.servo(3)
    print(f"reverse, stick held: elevator S3={end_elev:.0f} gimbal S5={end_gim:.0f} rudder+gimbal S4={end_rud:.0f}")
    check("reverse flight state, factors -1", r["state"] == "reverse" and r["vec"] == -1 and r["surf"] == -1, str(r))
    check("stick: elevator moves the same way in reverse", sgn(base_elev) == sgn(end_elev) != 0, f"{base_elev:.0f} -> {end_elev:.0f}")
    check("stick: gimbal moves the same way in reverse", sgn(base_gim) == sgn(end_gim) != 0, f"{base_gim:.0f} -> {end_gim:.0f}")
    check("stick: coupled rudder moves the same way in reverse", sgn(base_rud) == sgn(end_rud) != 0, f"{base_rud:.0f} -> {end_rud:.0f}")

    sim.set(pitch=1500, yaw=1500)
    time.sleep(1.0)
    gyro_elev_r, gyro_gim_r = gyro_response()
    print(f"reverse, pitch rate: elevator {gyro_elev_r:+.0f} us, gimbal {gyro_gim_r:+.0f} us")
    dsgn = lambda d: (d > 5) - (d < -5)
    check("gyro: elevator correction reversed", dsgn(gyro_elev_f) == -dsgn(gyro_elev_r) != 0, f"{gyro_elev_f:.0f} -> {gyro_elev_r:.0f}")
    check("gyro: gimbal correction reversed", dsgn(gyro_gim_f) == -dsgn(gyro_gim_r) != 0, f"{gyro_gim_f:.0f} -> {gyro_gim_r:.0f}")
    sim.set(pitch=1700, yaw=1700)

    # ---- MANUAL (AUX2 high): no gyro, so nothing reverses ----
    sim.set(aux2=2000)
    time.sleep(1.0)
    man_elev, man_gim = sim.servo(2), sim.servo(4)
    sim.set(thr=1862)
    time.sleep(2.0)
    man_elev_f, man_gim_f = sim.servo(2), sim.servo(4)
    print(f"MANUAL reverse: elevator {man_elev:.0f} gimbal {man_gim:.0f} | forward: elevator {man_elev_f:.0f} gimbal {man_gim_f:.0f}")
    check("MANUAL: elevator the same in both directions", sgn(man_elev) == sgn(man_elev_f) != 0)
    check("MANUAL: gimbal driven, the same in both directions", sgn(man_gim) == sgn(man_gim_f) != 0)
    sim.set(aux2=1000)

    # ---- DAMPED: the stick flies the same throw in both directions as MANUAL ----
    time.sleep(1.0)
    damp_f = sim.servo(2)
    sim.set(thr=1138)
    throw = []
    end = time.time() + 2.0
    while time.time() < end:
        throw.append(sim.servo(2))
        time.sleep(0.01)
    print(f"DAMPED: elevator forward {damp_f:.0f}, through the reversal {min(throw):.0f}..{max(throw):.0f}, "
          f"MANUAL {man_elev_f:.0f}")
    check("DAMPED: elevator throw is MANUAL's", abs(damp_f - man_elev_f) <= 3)
    check("DAMPED: the throw stays through the reversal", max(abs(v - damp_f) for v in throw) <= 3)
    check("DAMPED: settled in reverse", rf_status(msp)["state"] == "reverse")
    sim.set(pitch=1500, yaw=1500)
    time.sleep(0.5)
    damp_gyro, _ = gyro_response()
    check("DAMPED: gyro reversed too", dsgn(damp_gyro) == dsgn(gyro_elev_r) != 0, f"{damp_gyro:.0f}")

    # ---- motor stopped in the deadband: no auto-disarm, gimbal fades ----
    sim.set(thr=1500)
    time.sleep(3.0)
    armed, _ = status(msp)
    r = rf_status(msp)
    check("still armed with the stick parked in the deadband", armed)
    check("motor stopped state, gimbal factor ~0", r["state"] == "motorStopped" and abs(r["vec"]) < 0.05, str(r))

    # ---- failsafe while in reverse: zero thrust, never full reverse ----
    sim.set(thr=1138)
    time.sleep(1.5)
    sim.rc_on = False
    peak = 0.0
    t0 = time.time()
    while time.time() - t0 < 2.5:
        m = sim.motor() or 0.0
        peak = min(peak, m) if time.time() - t0 > 1.2 else peak
        time.sleep(0.02)
    m = sim.motor()
    armed, flags = status(msp)
    print(f"failsafe: motor {m}, armed {armed}, flags {flags_str(flags)}")
    check("failsafe: motor at zero thrust (not reverse)", m is not None and abs(m) < 0.01, f"{m}")
    sim.rc_on = True
    sim.set(thr=1500, aux1=1000)
    time.sleep(1.5)
    armed, _ = status(msp)
    check("disarmed after failsafe / switch off", not armed)

    sim.stop = True


def start(elf, rundir, name):
    with open(os.path.join(rundir, name + ".log"), "w") as out:
        return subprocess.Popen([elf], cwd=rundir, stdin=subprocess.DEVNULL, stdout=out,
                                stderr=subprocess.STDOUT)


def wait_for_port(proc, port, timeout=15):
    end = time.time() + timeout
    while time.time() < end and proc.poll() is None:
        try:
            socket.create_connection((HOST, port), timeout=1).close()
            time.sleep(0.5)
            return
        except OSError:
            time.sleep(0.2)
    raise RuntimeError(f"SITL is not serving TCP {port}")


def run_phase(elf, rundir, name, phase, exits):
    """Start SITL and run one phase against it; exits: the phase makes SITL end by itself."""
    proc = start(elf, rundir, name)
    try:
        if phase:
            wait_for_port(proc, MSP_PORT)
            phase()
        if exits:
            check(f"{name}: SITL exited", proc.wait(timeout=20) == 0)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait()


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: reverse-flight-check.py <wingflight_SITL.elf>")
    elf = os.path.abspath(sys.argv[1])
    rundir = tempfile.mkdtemp(prefix="wf-reverse-")
    if os.name == "nt":
        # Windows runs a file by its extension
        elf = shutil.copy(elf, os.path.join(rundir, "wingflight_SITL.exe"))
    try:
        run_phase(elf, rundir, "defaults", None, exits=True)
        run_phase(elf, rundir, "config", do_config, exits=True)
        if all(ok for _, ok in results):    # the checks are meaningless without the 4D config
            run_phase(elf, rundir, "checks", do_test, exits=False)
    except Exception as e:      # a lost connection is a failed check, reported with the rest
        check("run", False, repr(e))
    finally:
        shutil.rmtree(rundir, ignore_errors=True)
    failed = [name for name, ok in results if not ok]
    print(f"\n{len(results) - len(failed)}/{len(results)} checks passed")
    for name in failed:
        print("FAILED:", name)
    return 1 if failed or len(results) < 40 else 0


if __name__ == "__main__":
    sys.exit(main())
