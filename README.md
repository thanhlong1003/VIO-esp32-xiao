# xiao_vo: floor visual odometry on an ESP32-S3 camera board

Firmware that turns a **Seeed XIAO ESP32-S3 Sense** into a small position sensor for a drone. It
looks at the floor and works out how far the drone has moved. It sends that to the flight
controller (ArduPilot or PX4) over one UART as MAVLink `VISION_POSITION_ESTIMATE`. The FC can then
hold position and fly GUIDED / LOITER indoors without GPS or optical flow.

```
 camera (QVGA gray) ─► 160x120 ─► planar VO ─► VISION_POSITION_ESTIMATE ─► flight controller
                                     ▲                                          │
                                     └──── ATTITUDE (50 Hz) + DISTANCE_SENSOR ◄─┘   (same UART)
```

The method is SVO-style sparse direct alignment of 4x4 patches. Because the floor is a known plane,
the 3D points come from the rangefinder height and the FC attitude, with no depth filter. Per frame
it solves for x, y and heading. The FC's roll and pitch remove tilt from the image, and its yaw
is fused with the image heading as a prior. It keeps a small map of keyframes, and coming back to a place pulls
the drift back out. It uses float math only and takes about 17-30 ms per frame on the ESP32-S3.
[docs/design.md](docs/design.md) explains how it works.

![viewer](docs/images/viewer.png)

## Status

| | |
|---|---|
| Synthetic tests (rendered floor, full mission) | Pass: 100 % tracked, < 5 cm back at the start point |
| Real XIAO, bench, held still | 100 % tracked, 1 cm / 0.3° over 72 s, 17-25 fps |
| Real XIAO, moved by hand over a floor | **Not measured yet** |
| Connected to a real FC / flown | **Not done yet**: see the staged plan in [docs/flight_controller.md](docs/flight_controller.md) |

## What you need

- Seeed **XIAO ESP32-S3 Sense** (the version with the camera board and 8 MB PSRAM). Other
  ESP32-S3 camera boards with PSRAM can be selected in `menuconfig` (untested).
- A flight controller running ArduPilot (4.1+) or PX4 with a free UART and a
  **down-facing rangefinder**. Without a rangefinder the scale is only as good as a fixed height.
- A floor with texture: wood, carpet with a pattern, tape marks or a printed mat. Plain glossy
  tiles do not work.
- For development: ESP-IDF v5.3, and Python 3 with `numpy` and `opencv-python` for the viewer.

## Quick start

**1. Install ESP-IDF v5.3** (once, about 10 minutes):

```bash
./scripts/install_idf.sh
```

Then, in every new terminal:

```bash
. ~/esp/esp-idf/export.sh
```

**2. Check the algorithm on your laptop** (no hardware):

```bash
host/run_tests.sh
```

**3. Set up for your drone.** The defaults suit a XIAO looking straight down with the image top
towards the drone's front:

```bash
idf.py menuconfig
```

Look under **XIAO VO** for the camera tilt and rotation, the FC UART pins and baud, and the debug
Wi-Fi. Every option is listed in [docs/configuration.md](docs/configuration.md).

**4. Build and flash** over the XIAO's USB-C port:

```bash
idf.py build flash monitor
```

If the port is not found, add `-p /dev/cu.usbmodemXXXX` on macOS or `-p /dev/ttyACM0` on Linux.
`Ctrl+]` leaves the monitor.

**5. Watch what it sees** (close `idf.py monitor` first, since only one program can hold the port):

```bash
python3 host/viewer.py
```

**6. Wire it to the FC and set its parameters**: see
[docs/hardware.md](docs/hardware.md) and [docs/flight_controller.md](docs/flight_controller.md).

**PlatformIO** (VS Code) also works with this repository as an ESP-IDF project (`platformio.ini`),
but it has not been tested; `idf.py` is the tested path.

`make help` lists shortcuts for the same steps (`make test`, `make flash`, `make viewer`).

## Documentation

| Doc | What is in it |
|---|---|
| [docs/hardware.md](docs/hardware.md) | Boards, wiring, power, mounting (tilt, rotation, offset), lens |
| [docs/flight_controller.md](docs/flight_controller.md) | ArduPilot and PX4 parameters, MAVLink messages, frames, the staged test plan |
| [docs/configuration.md](docs/configuration.md) | Every `menuconfig` option and the VO tuning knobs in `pvo::Config` |
| [docs/debugging.md](docs/debugging.md) | Viewer, logs, UDP CSV, troubleshooting table |
| [docs/design.md](docs/design.md) | The algorithm, what affects accuracy (height, tilt, speed), test results, known limits |

## Repository layout

| Path | What |
|---|---|
| `main/` | Firmware: camera, FC UART, VO task (core 1), debug link, `Kconfig.projbuild` options |
| `components/planar_vo/` | The VO library. Portable C++17, float only, no ESP-IDF dependency |
| `components/mavlink_lite/` | Minimal MAVLink v1/v2 parser and v2 encoder for the 5 messages used |
| `host/` | Laptop side: synthetic tests, MAVLink cross-check, `viewer.py` |
| `scripts/` | ESP-IDF installer |
| `ci/` | Extra `sdkconfig` defaults for CI builds of other boards |
| `.github/workflows/ci.yml` | CI: host tests and a firmware build for each supported board |

## License

MIT, see [LICENSE](LICENSE).
