#!/usr/bin/env python3
"""
SITL smoke test: build output in, pass/fail out.

    make TARGET=SITL
    python3 src/utils/sitl-smoke-test.py obj/main/wingflight_SITL.elf [--lock]

With --lock, enable DAMPED lock at 100% and check that it still opposes a
roll after the gyro rate returns to zero. The default run checks release at 0%.

Runs the SITL executable in a fresh temporary directory and checks, in order:

  1. first start: no eeprom.bin yet, the defaults are written and the process exits 0
  2. MSP on TCP 5761 (UART1): FC variant WGFL, board SITL
  3. CLI: an ARM switch on AUX1 is set and saved (the save ends the process)
  4. with a level FDM feed on UDP 9003 and RC frames over MSP RX: the accelerometer
     calibrates, all arming blockers clear, the switch arms, full throttle drives
     motor 1 on the UDP 9002 output, the switch disarms and motor 1 stops
  5. the default fixed-wing mixer, armed: a roll stick moves the ailerons (S1, S2)
     in opposite directions, pitch the elevator (S3), yaw the rudder (S4); with the
     sticks centred, a measured roll rate makes the ailerons counter it, opposite to
     what a stick in the same direction commands
  6. CRSF on UART2 (TCP 5762), configured through the CLI: RC frames clear RXLOSS,
     the firmware's CRSF telemetry arrives with valid CRCs, the CRSF switch arms
     and disarms
  7. with FDM packets sent in bursts (a stalling sender), the firmware clock still
     follows real time

Uses only the Python standard library. Ports 5761, 5762, 9002 and 9003 must be free.
The JSBSim flight model and the other simulator tooling are in the wingflight-sitl-hitl
repo; this test needs neither.
"""

import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time

FDM_PORT = 9003         # we send FDM packets here
OUTPUT_PORT = 9002      # and read the output packets here
UART1_PORT = 5761       # MSP RX and the CLI


def uart_port(n):
    """TCP port of UARTn."""
    return 5760 + n

MSP_API_VERSION = 1
MSP_FC_VARIANT = 2
MSP_BOARD_INFO = 4
MSP_STATUS = 101
MSP_SET_RAW_RC = 200
MSP_ACC_CALIBRATION = 205

# fc/runtime_config.c armingDisableFlagNames
ARMING_FLAG_NAMES = [
    "NOGYRO", "FAILSAFE", "RXLOSS", "BADRX", "BOXFAILSAFE", "GOVERNOR", "CRASH",
    "THROTTLE", "ANGLE", "BOOTGRACE", "NOPREARM", "LOAD", "CALIB", "CLI", "NO_ARM_SWITCH", "BST",
    "MSP", "PARALYZE", "GPS", "RESCUE_SW", "RPMFILTER", "REBOOT_REQD", "DSHOT_BBANG",
    "NO_ACC_CAL", "MOTOR_PROTO", "SETUP", "BACKUPRX", "ARMSWITCH",
]

CENTER = 1500


def rc_frame(throttle=1000, aux1=1000, roll=CENTER, pitch=CENTER, yaw=CENTER):
    """Default channel map AETR1234: roll, pitch, throttle, yaw, aux1..aux4."""
    return [roll, pitch, throttle, yaw, aux1, 1000, 1000, 1000]


class Failure(Exception):
    pass


def log(msg):
    print(msg, flush=True)


class Sitl:
    """One SITL process in the run directory, its output in a log file."""

    def __init__(self, elf, rundir, name):
        self.log_path = os.path.join(rundir, name + ".log")
        self.log_file = open(self.log_path, "w")
        self.proc = subprocess.Popen([elf], cwd=rundir, stdout=self.log_file,
                                     stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)

    def wait(self, timeout):
        try:
            return self.proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            return None

    def stop(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            if self.wait(5) is None:
                self.proc.kill()
                self.proc.wait()
        self.log_file.close()


def connect_uart1(sitl, timeout=15):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if sitl.proc.poll() is not None:
            raise Failure("SITL exited before serving UART1 (see %s)" % sitl.log_path)
        try:
            return socket.create_connection(("127.0.0.1", UART1_PORT), timeout=3)
        except OSError:
            time.sleep(0.2)
    raise Failure("UART1 (TCP %d) not served within %d s" % (UART1_PORT, timeout))


class Msp:
    def __init__(self, sock):
        self.sock = sock

    def request(self, cmd, payload=b""):
        frame = b"$M<" + bytes([len(payload), cmd]) + payload
        checksum = 0
        for b in frame[3:]:
            checksum ^= b
        self.sock.sendall(frame + bytes([checksum]))
        buf = b""
        deadline = time.time() + 3
        while time.time() < deadline:
            try:
                chunk = self.sock.recv(512)
            except socket.timeout:
                continue
            if not chunk:
                raise Failure("MSP connection closed")
            buf += chunk
            i = buf.find(b"$M")
            if i >= 0 and len(buf) >= i + 5:
                size = buf[i + 3]
                if len(buf) >= i + 6 + size:
                    if buf[i + 2:i + 3] == b"!":
                        raise Failure("MSP command %d rejected" % cmd)
                    return buf[i + 5:i + 5 + size]
        raise Failure("no MSP reply to command %d within 3 s" % cmd)

    def status(self):
        """(armed, names of the arming blockers)"""
        st = self.request(MSP_STATUS)
        modes = struct.unpack_from("<I", st, 6)[0]
        flags = struct.unpack_from("<I", st, 17)[0]
        names = [ARMING_FLAG_NAMES[i] if i < len(ARMING_FLAG_NAMES) else str(i)
                 for i in range(32) if flags >> i & 1]
        return bool(modes & 1), names

    def rc(self, channels):
        self.request(MSP_SET_RAW_RC, struct.pack("<%dH" % len(channels), *channels))


def cli(sock, commands):
    """Enter the CLI and send commands; returns the text received."""
    out = b""

    def drain(seconds):
        nonlocal out
        end = time.time() + seconds
        sock.settimeout(0.2)
        while time.time() < end:
            try:
                data = sock.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                return
            if not data:
                return
            out += data

    sock.sendall(b"#\r\n")
    drain(1.0)
    for c in commands:
        sock.sendall(c.encode() + b"\r\n")
        drain(1.5)
    return out.decode(errors="replace")


class FdmFeed(threading.Thread):
    """FDM packets (136-byte fdm_packet) on UDP 9003 at a steady rate: level, at rest,
    turning at `roll_rate` rad/s about the roll axis.

    With burst > 1, packets go out `burst` at a time, back to back, as from a sender
    that stalls and catches up; the average rate and the timestamps stay the same.
    """

    def __init__(self, rate=200.0, burst=1):
        super().__init__(daemon=True)
        self.rate = rate
        self.burst = burst
        self.roll_rate = 0.0
        self.running = True
        self.error = None       # set if the feed died; check() turns it into a Failure

    def run(self):
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            t0 = time.monotonic()
            n = 0
            while self.running:
                for _ in range(self.burst):
                    ts = n / self.rate
                    # timestamp, gyro rpy, accel xyz (NED body, 1 g up), quat wxyz, velocity, position
                    pkt = struct.pack("<17d", ts, self.roll_rate, 0, 0, 0, 0, -9.80665,
                                      1, 0, 0, 0, 0, 0, 0, 0, 0, 0)
                    s.sendto(pkt, ("127.0.0.1", FDM_PORT))
                    n += 1
                delay = t0 + n / self.rate - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
        except Exception as e:
            self.error = e

    def check(self):
        """A stage only counts if its feed ran throughout."""
        if self.error:
            raise Failure("FDM feed stopped: %r" % self.error)
        if not self.is_alive() and self.running:
            raise Failure("FDM feed stopped")


class OutputReader(threading.Thread):
    """Latest output packet (UDP 9002): float motor_speed[4], then float servo[8] in us."""

    def __init__(self):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", OUTPUT_PORT))
        self.sock.settimeout(0.1)
        self.latest = None
        self.count = 0
        self.running = True

    def run(self):
        while self.running:
            try:
                data, _ = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            self.latest = data
            self.count += 1
        self.sock.close()

    def motors(self):
        data = self.latest
        return struct.unpack_from("<4f", data) if data and len(data) >= 16 else None

    def servos(self):
        data = self.latest
        return struct.unpack_from("<8f", data, 16) if data and len(data) >= 48 else None


def crc8_dvb_s2(data):
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0xD5) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def crsf_rc_frame(channels_us):
    """Up to 16 channels in microseconds -> CRSF RC_CHANNELS_PACKED frame."""
    bits = 0
    for i, us in enumerate(channels_us + [1500] * (16 - len(channels_us))):
        ticks = max(172, min(1811, round((us - 1500) * 8 / 5 + 992)))
        bits |= ticks << (11 * i)
    body = bytes([0x16]) + bits.to_bytes(22, "little")
    return bytes([0xC8, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])


class CrsfRadio(threading.Thread):
    """A radio on the CRSF UART: RC frames at 50 Hz out, telemetry frames in."""

    def __init__(self, sock):
        super().__init__(daemon=True)
        self.sock = sock
        self.sock.settimeout(0.005)
        self.channels = rc_frame(1000, 1000)
        self.frames = 0
        self.bad_crc = 0
        self.running = True

    def run(self):
        buf = b""
        next_tx = time.monotonic()
        while self.running:
            try:
                if time.monotonic() >= next_tx:
                    self.sock.sendall(crsf_rc_frame(self.channels))
                    next_tx += 0.02
                data = self.sock.recv(4096)
                if not data:
                    return
                buf += data
            except socket.timeout:
                pass
            except OSError:
                return
            while len(buf) >= 2:
                size = buf[1]
                if size < 2 or size > 62:
                    buf = buf[1:]
                    continue
                if len(buf) < size + 2:
                    break
                frame, buf = buf[:size + 2], buf[size + 2:]
                if crc8_dvb_s2(frame[2:-1]) == frame[-1]:
                    self.frames += 1


def hold(msp, seconds, **sticks):
    end = time.time() + seconds
    while time.time() < end:
        msp.rc(rc_frame(**sticks))
        time.sleep(0.02)
    return msp.status()


def wait_for_no_blockers(msp, seconds, **sticks):
    deadline = time.time() + seconds
    armed, flags = hold(msp, 0.5, **sticks)
    seen = None
    while flags and time.time() < deadline:
        if flags != seen:
            log("     waiting on %s" % flags)
            seen = flags
        armed, flags = hold(msp, 0.2, **sticks)
    if flags:
        raise Failure("arming blockers did not clear within %d s: %s" % (seconds, flags))


def surfaces(outputs, msp, seconds=0.6, **sticks):
    """Hold the sticks, then the S1-S4 outputs relative to their centre (1500 us)."""
    hold(msp, seconds, **sticks)
    servos = outputs.servos()
    if not servos:
        raise Failure("no servo outputs on UDP %d" % OUTPUT_PORT)
    return [s - CENTER for s in servos[:4]]


def check_surfaces(msp, outputs, feed, lock):
    """Stage 5: the default AETR mixer and the rate loop, armed at zero throttle."""
    MIN_US = 20     # a clear deflection, well above any jitter

    rest = surfaces(outputs, msp, throttle=1000, aux1=1900)
    if any(abs(d) > 5 for d in rest):
        raise Failure("centred sticks, surfaces not centred: %s" % rest)

    s1, s2, s3, s4 = surfaces(outputs, msp, throttle=1000, aux1=1900, roll=1800)
    if abs(s1) < MIN_US or abs(s2) < MIN_US or (s1 > 0) == (s2 > 0):
        raise Failure("roll stick: ailerons S1 %+.0f S2 %+.0f us, expected opposite deflections" % (s1, s2))
    roll_sign = 1 if s1 > 0 else -1
    log("PASS roll stick: S1 %+.0f us, S2 %+.0f us (opposite)" % (s1, s2))

    d = surfaces(outputs, msp, throttle=1000, aux1=1900, pitch=1800)
    if abs(d[2]) < MIN_US:
        raise Failure("pitch stick: elevator S3 %+.0f us" % d[2])
    log("PASS pitch stick: S3 %+.0f us" % d[2])

    d = surfaces(outputs, msp, throttle=1000, aux1=1900, yaw=1800)
    if abs(d[3]) < MIN_US:
        raise Failure("yaw stick: rudder S4 %+.0f us" % d[3])
    log("PASS yaw stick: S4 %+.0f us" % d[3])

    # Sticks centred, the aircraft rolling right: the rate loop must command a roll to
    # the left, i.e. move S1 the other way than a right roll stick does
    feed.roll_rate = 2.0    # rad/s, about 115 deg/s: clear of the low default gains (#196)
    s1, s2, _, _ = surfaces(outputs, msp, seconds=0.4, throttle=1000, aux1=1900)
    feed.roll_rate = 0.0
    if abs(s1) < MIN_US or (1 if s1 > 0 else -1) == roll_sign or (s1 > 0) == (s2 > 0):
        raise Failure("roll rate with centred sticks: S1 %+.0f S2 %+.0f us, expected a correction "
                      "against the roll" % (s1, s2))
    log("PASS gyro: a right roll rate makes the ailerons counter it (S1 %+.0f us, S2 %+.0f us)" % (s1, s2))

    # The level attitude feed stays fixed throughout. Only the gyro reports
    # the roll, so an estimate-driven lock would miss it. On the ground
    # the lock has a 25% scale and releases quickly.
    s1, s2, _, _ = surfaces(outputs, msp, seconds=0.08, throttle=1000, aux1=1900)
    if lock:
        if s1 * roll_sign > -7 or s2 * roll_sign < 7:
            raise Failure("no lock correction after roll: S1 %+.0f S2 %+.0f us" % (s1, s2))
    elif max(abs(s1), abs(s2)) > 5:
        raise Failure("residual correction with lock off: S1 %+.0f S2 %+.0f us" % (s1, s2))
    log("PASS after roll stops: S1 %+.0f S2 %+.0f us" % (s1, s2))


def run(elf, rundir, lock):
    # 1. first start writes the defaults and exits
    sitl = Sitl(elf, rundir, "1-first-start")
    rc = sitl.wait(30)
    sitl.stop()
    eeprom = os.path.join(rundir, "eeprom.bin")
    if rc != 0 or not os.path.isfile(eeprom):
        raise Failure("first start: exit %s, eeprom.bin %s"
                      % (rc, "written" if os.path.isfile(eeprom) else "missing"))
    log("PASS first start: exit 0, eeprom.bin %d bytes" % os.path.getsize(eeprom))

    # 2. identity, 3. ARM switch on AUX1 via the CLI
    sitl = Sitl(elf, rundir, "2-config")
    try:
        sock = connect_uart1(sitl)
        msp = Msp(sock)
        api = msp.request(MSP_API_VERSION)
        variant = msp.request(MSP_FC_VARIANT)[:4]
        board = msp.request(MSP_BOARD_INFO)[:4]
        if variant != b"WGFL" or board != b"SITL":
            raise Failure("identity: variant %r board %r" % (variant, board))
        log("PASS MSP identity: %s, API %d.%d, board %s" % (variant.decode(), api[1], api[2], board.decode()))

        commands = ["aux 0 0 0 1700 2100 0 0"]
        if lock:
            commands.append("set damped_lock = 100")
        out = cli(sock, commands + ["save"])
        sock.close()
        rc = sitl.wait(15)
        if rc != 0:
            raise Failure("CLI save did not end the process with exit 0 (exit %s)\n%s" % (rc, out))
        log("PASS CLI: ARM on AUX1 saved, process exited 0")
    finally:
        sitl.stop()

    # 4. arm and disarm with a level FDM feed, 5. the surfaces
    outputs = OutputReader()
    outputs.start()
    sitl = Sitl(elf, rundir, "3-arm")
    feed = FdmFeed()
    try:
        feed.start()
        sock = connect_uart1(sitl)
        msp = Msp(sock)
        msp.request(MSP_ACC_CALIBRATION)

        wait_for_no_blockers(msp, 30)   # the baro calibrates for a few seconds, as on a board
        log("PASS arming blockers clear (acc calibrated, RX up, attitude ready)")

        armed, flags = hold(msp, 1.0, aux1=1900)
        if not armed:
            raise Failure("switch on, not armed: %s" % flags)
        log("PASS armed")

        armed, flags = hold(msp, 1.5, throttle=2000, aux1=1900)
        motors = outputs.motors()
        if not armed or not motors or motors[0] < 0.9:
            raise Failure("full throttle: armed=%s motors=%s" % (armed, motors))
        log("PASS full throttle: motor 1 = %.3f, %d output packets of %d bytes"
            % (motors[0], outputs.count, len(outputs.latest)))

        check_surfaces(msp, outputs, feed, lock)

        armed, flags = hold(msp, 1.0)
        motors = outputs.motors()
        if armed or not motors or motors[0] != 0:
            raise Failure("switch off: armed=%s motors=%s" % (armed, motors))
        feed.check()
        log("PASS disarmed, motor 1 = 0")
        sock.close()
    finally:
        feed.running = False
        outputs.running = False
        outputs.join(2)
        sitl.stop()

    # 6. CRSF receiver and telemetry on UART2 (instead of MSP RX)
    sitl = Sitl(elf, rundir, "4-crsf-config")
    try:
        sock = connect_uart1(sitl)
        out = cli(sock, ["feature -RX_MSP", "feature RX_SERIAL", "feature TELEMETRY",
                         "serial 1 64 115200 57600 0 115200", "set serialrx_provider = CRSF", "save"])
        sock.close()
        if sitl.wait(15) != 0:
            raise Failure("CRSF configuration was not saved\n%s" % out)
    finally:
        sitl.stop()

    feed = FdmFeed()
    sitl = Sitl(elf, rundir, "5-crsf")
    radio = None
    try:
        feed.start()
        msp = Msp(connect_uart1(sitl))
        deadline = time.time() + 10
        while radio is None:
            try:
                radio = CrsfRadio(socket.create_connection(("127.0.0.1", uart_port(2)), timeout=1))
            except OSError:
                if time.time() > deadline:
                    raise Failure("CRSF UART2 (TCP %d) not served" % uart_port(2))
                time.sleep(0.2)
        radio.start()

        deadline = time.time() + 30   # the baro calibrates for 12.5 s, as on a board
        armed, flags = msp.status()
        seen = None
        while flags and time.time() < deadline:
            if flags != seen:
                log("     waiting on %s" % flags)
                seen = flags
            time.sleep(0.2)
            armed, flags = msp.status()
        if flags:
            raise Failure("CRSF: arming blockers did not clear within 30 s: %s" % flags)
        deadline = time.time() + 5      # telemetry starts with the link, a moment after RX
        while radio.frames < 10 and time.time() < deadline:
            time.sleep(0.1)
        if radio.frames < 10 or radio.bad_crc:
            raise Failure("CRSF telemetry: %d frames, %d with a bad CRC" % (radio.frames, radio.bad_crc))
        log("PASS CRSF: RX up, %d telemetry frames, no CRC errors" % radio.frames)

        radio.channels = rc_frame(1000, 1900)
        time.sleep(1.0)
        armed, flags = msp.status()
        if not armed:
            raise Failure("CRSF switch on, not armed: %s" % flags)
        radio.channels = rc_frame(1000, 1000)
        time.sleep(1.0)
        armed, flags = msp.status()
        if armed:
            raise Failure("CRSF switch off, still armed")
        log("PASS CRSF: armed and disarmed with the CRSF switch")
    finally:
        feed.running = False
        if radio:
            radio.running = False
        sitl.stop()

    # 7. the firmware clock follows real time under a bursty FDM feed
    feed = FdmFeed(burst=4)
    feed.start()
    # Same epoch for both clocks: the firmware's uptime starts in systemInit(), just after
    # the process does, so `real` is the uptime plus the boot time and never less
    t0 = time.time()
    sitl = Sitl(elf, rundir, "6-clock")
    try:
        sock = connect_uart1(sitl)
        time.sleep(10)
        out = cli(sock, ["status"])
        real = time.time() - t0
        sock.close()
        feed.check()
        uptime = [int(w) for line in out.splitlines() if "System Uptime" in line
                  for w in line.replace(",", " ").split() if w.isdigit()]
        if not uptime or not (real - 5 <= uptime[0] <= real + 1):
            raise Failure("clock under a bursty feed: firmware uptime %s s, %.1f s after starting the "
                          "process\n%s" % (uptime, real, out))
        log("PASS clock: uptime %d s, %.1f s after starting the process, with packets sent 4 at a time"
            % (uptime[0], real))
    finally:
        feed.running = False
        sitl.stop()


def main():
    if len(sys.argv) < 2 or sys.argv[2:] not in ([], ["--lock"]):
        print(__doc__)
        return 2
    elf = os.path.abspath(sys.argv[1])
    if not os.access(elf, os.X_OK):
        print("not an executable: %s" % elf)
        return 2
    rundir = tempfile.mkdtemp(prefix="wingflight-sitl-")
    try:
        run(elf, rundir, "--lock" in sys.argv[2:])
    except Failure as e:
        log("FAIL %s" % e)
        for name in sorted(os.listdir(rundir)):
            if name.endswith(".log"):
                with open(os.path.join(rundir, name), errors="replace") as f:
                    tail = f.read()[-3000:]
                log("---- %s (last 3000 chars) ----\n%s" % (name, tail))
        return 1
    finally:
        shutil.rmtree(rundir, ignore_errors=True)
    log("SITL smoke test passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
