## SITL

`TARGET=SITL` builds Wingflight as a native executable that talks to an external
flight dynamics model over UDP. The simulator tooling (JSBSim bridge, launcher,
aircraft models, joystick RC, automated checks) lives in the
[wingflight-sitl-hitl](https://github.com/WingFlight/wingflight-sitl-hitl) repo,
whose `setup-sitl.ps1` checks out, builds and launches everything.

### Build

```sh
make mingw_sdk_install      # Windows only, once: native MinGW-w64 GCC into tools/mingw64
make TARGET=SITL            # -> obj/main/wingflight_SITL.elf (a native executable)
```

On Linux/macOS the system `gcc` is used. Delete any stale
`obj/main/wingflight_SITL.exe`: `make` only produces the `.elf`.

### Smoke test

```sh
python3 src/utils/sitl-smoke-test.py obj/main/wingflight_SITL.elf
```

Runs the build in a temporary directory and checks first start, MSP identity, a CLI
save, arming, motor 1 at full throttle, the default mixer's surface outputs (roll,
pitch and yaw sticks, and the ailerons countering a measured roll rate), a CRSF
receiver on UART2 (RC frames, telemetry CRCs, arming by the CRSF switch) and the clock
under a bursty FDM feed. It feeds the FDM packets itself, so no flight model is
needed, and uses only the Python standard library. The `SITL` workflow runs it on
every PR. Ports 5761, 5762, 9002 and 9003 must be free.

### Virtual ESCs

```sh
python3 src/utils/sitl/esc/esc_check.py obj/main/wingflight_SITL.elf [protocol ...]
python3 src/utils/sitl/esc/esc_sim.py --protocol openyge --port 5763     # one ESC, by hand
```

Emulated ESCs answer on UART3 as OpenYGE, Hobbywing V5, Scorpion, FlyRotor, XDFly,
OMPHobby or ZTW would. For each, the check configures the ESC sensor, waits for the
firmware to read the parameter block (`MSP_ESC_PARAMETERS`), checks the telemetry
(`MSP_MOTOR_TELEMETRY`) and writes one setting back (`MSP_SET_ESC_PARAMETERS`) until the
emulated ESC holds the new value: the path the Configurator's ESC tab uses. Standard
library only; from rotorflight-firmware#601.

### Plane check

```sh
pip install jsbsim
git clone https://github.com/WingFlight/wingflight-sim-models
python3 src/utils/sitl/plane-check.py obj/main/wingflight_SITL.elf wingflight-sim-models/jsbsim/aircraft
```

The firmware flies the 2 m 3D plane model in JSBSim, closed loop and in real time:
started in the air with ANGLE on, it has to keep the wings level, bank right on a
right roll stick and level them again, without losing more than 40 m. A reversed
aileron, a wrong mixer sign or a broken rate/level loop fails it. `PLANE_TRACE=1`
prints the attitude every half second. The `SITL` workflow runs it on every PR, on the
commit of wingflight-sim-models named in `MODELS_REF`.

### CRSF receiver and radio in the loop

By default RC arrives as `MSP_SET_RAW_RC` (MSP RX). A radio can instead speak CRSF on
any UART, with CRSF telemetry back on the same port, for example on UART2 (TCP 5762):

```
feature -RX_MSP
feature RX_SERIAL
feature TELEMETRY
serial 1 64 115200 57600 0 115200
set serialrx_provider = CRSF
map RETA1234
save
```

`map RETA1234` matches EdgeTX's default channel order (Rud, Ele, Thr, Ail). CRSF v3 is
left out: it renegotiates the baud rate, which a TCP port has no use for.

`src/utils/sitl/radio/radio_bridge.py` puts EdgeTX itself on that UART. Companion's
simulator library (`edgetx_sim.py`) runs a radio with its own SD card. Its mixer outputs
go to the SITL as CRSF RC frames, and the SITL's CRSF telemetry goes back into the radio,
with link statistics as a receiver sends them. The other direction stops in the radio:
the simulator library discards what the radio sends to its module, so Lua MSP requests
do not reach the SITL. `radio_check.py` checks the link, a stick, the arm switch and
telemetry end to end. The `sitl-radio` job runs it on Linux:

```sh
LD_LIBRARY_PATH=<squashfs-root>/usr/lib python3 src/utils/sitl/radio/radio_check.py \
    obj/main/wingflight_SITL.elf --bindir <squashfs-root>/usr/lib/companion212 \
    --sd-template <rotorflight-lua-edgetx-suite>/simulator
```

`<squashfs-root>` is Companion 2.12.5's Linux AppImage after `--appimage-extract`. Under
WSL1, strip `.note.ABI-tag` from its `usr/lib/libQt6Core.so.6`. On Windows, use
Companion's `bin` directory as `--bindir`; the binding needs the system's `msvcp140.dll`
14.40 or newer. The SD card is the `simulator/` folder of rotorflight-lua-edgetx-suite
(radio settings and a CRSF model), because wingflight-lua-edgetx has none yet. From
rotorflight-firmware#603.

### Ports

| Direction | Address | Payload |
|---|---|---|
| Wingflight -> simulator | `udp://127.0.0.1:9002` | `servo_packet`: `motor_speed[4]` (M1-M4) + `servo[8]` (S1-S8, us) |
| Simulator -> Wingflight | `udp://127.0.0.1:9003` | `fdm_packet`: IMU, attitude quaternion, velocity, NED position; `baro_packet`: absolute pressure and temperature |
| UARTx <-> MSP clients | `tcp://127.0.0.1:576x` | one client per port; config defaults: 5761 RC, 5762 GPS feed (`GPS_MSP`), 5763 Configurator. A CRSF radio can take any of them (see above) |
| UART4 <-> FBUS sensors | `tcp://127.0.0.1:5764` | config default: FBUS master; the simulator answers as a FrSky ESC and echoes each master frame, as the single wire would |

Both structs are defined in [target.h](target.h). `motor_speed[i]` carries M(i+1),
so the wing throttle M1 is `motor_speed[0]`. SITL's RX is `FEATURE_RX_MSP`, so RC
arrives as `MSP_SET_RAW_RC`; SITL-specific config defaults are in [config.c](config.c):
GPS provider MSP, MSP on UART2/UART3, FBUS master on UART4 with
`esc_sensor_protocol = FBUS`, and battery voltage/current from the ESC (there is no ADC).

`udpThread()` tells `fdm_packet` and `baro_packet` apart by size, so a
simulator that sends no `baro_packet` still works: the fake baro then gets an
ISA pressure derived from the `fdm_packet` altitude above the start point. The
fake baro reports nothing until it has a first sample, so it never calibrates
on a made-up value.

TCP serial ports deliver received bytes to a port's `rxCallback`, as a UART
interrupt would, on the port's own thread. Anything such a callback touches
runs concurrently with the main loop; `micros()`/`millis()` are locked for
that reason (see target.c).

### Blackbox

SITL has onboard dataflash: `blackbox_flash.bin` in the working directory,
next to `eeprom.bin`, driven by [drivers/flash_file.c](../../drivers/flash_file.c)
as a 128 MiB NOR chip (`USE_FLASH_FILE`). flashfs, the blackbox FLASH device
(the default here), rolling erase, the CLI's `flash_*` commands and MSP's
dataflash commands all run on it unchanged. The file only grows as far as
data has been written, and every write is flushed, so logs survive SITL being
killed. SITL also sets its RTC from the host clock at boot, so logs carry
real start times.

The file flash deliberately registers no `flashConfig` PG: a newly registered
PG missing from `eeprom.bin` makes the firmware reset the whole config.

### eeprom.bin

`eeprom.bin` in the working directory holds the saved config. Its size is
`EEPROM_SIZE` (32768 bytes) in [target.h](target.h). On a missing `eeprom.bin`,
the first launch writes the default config and exits; start it again. A
wrong-sized file still loads (with a warning) and is rewritten at `EEPROM_SIZE`
on save. A stale `eeprom.bin` from an older build can mask config-default
changes; delete it to re-apply the defaults.

"Save and reboot" writes `eeprom.bin` and then **exits** SITL (there is no
in-process restart). Features SITL doesn't compile in (LED_STRIP, OSD, SOFTSERIAL,
DYN_NOTCH, RPM_FILTER, ...) are cleared when you save, and SITL prints
`[config] features 0x... not supported by this build` on stderr.
