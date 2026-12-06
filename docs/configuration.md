# Configuration

## Firmware options (`idf.py menuconfig` → XIAO VO)

These are saved in `sdkconfig`, which is generated and not committed. To change a default for
everyone, put the line in `sdkconfig.defaults`. For example:

```
CONFIG_VO_CAMERA_ROTATION_180=y
CONFIG_VO_UART_BAUD=460800
```

Then delete `sdkconfig` and rebuild.

| Option | Default | Notes |
|---|---|---|
| Camera board | XIAO ESP32-S3 Sense | Sets the camera pins. Custom pins appear in a sub-menu |
| Camera tilt (`VO_CAMERA_TILT_DEG`) | 90 | Degrees below horizontal; 90 = straight down. 30-90 allowed |
| Camera rotation (`VO_CAMERA_ROTATION_*`) | top → front | Where the image top points, seen from above. See [hardware.md](hardware.md#mounting) |
| Lens FOV (`VO_CAMERA_FOV_DIAG_DEG`) | 66 | Diagonal, until the lens is calibrated |
| Fisheye (`VO_CAMERA_FISHEYE`) | off | Equidistant model for wide lenses |
| Default height (`VO_DEFAULT_HEIGHT_CM`) | 100 | Used only until the FC sends `DISTANCE_SENSOR` |
| UART TX / RX GPIO | 43 / 44 | XIAO D6 / D7 |
| UART baud (`VO_UART_BAUD`) | 921600 | Same as `SERIALx_BAUD` on the FC |
| MAVLink sys / comp id | 1 / 197 | sysid = the vehicle's; 197 = visual-inertial odometry |
| Debug Wi-Fi (`VO_WIFI_DEBUG`) | on | Access point for the viewer over Wi-Fi and the UDP CSV |
| SSID / password / channel | `XIAO-VO` / `xiaovo1234` / 6 | Change the password if others are around |
| CSV UDP port | 14600 | |

Turn the debug Wi-Fi **off** for flights if the drone uses 2.4 GHz for RC or video. The viewer
still works over USB.

The board prints its settings at boot:

```
xiao_vo: camera tilt 90 deg, rotation 0 deg, FOV 66 deg, default height 100 cm, FC UART tx 43 rx 44 @ 921600
```

## VO tuning (`pvo::Config` in `components/planar_vo/include/planar_vo/planar_vo.h`)

The defaults were tuned in simulation and on a bench. Change them in `voTask()` in `main/main.cpp`
(after `pvo::Config cfg;`). Run `host/run_tests.sh` after every change.

| Field | Default | Raise it when | Lower it when |
|---|---|---|---|
| `gridCols` x `gridRows` | 10 x 8 | You want more patches (slower) | Frame time is too high |
| `minCornerScore` | 3 | Noise is picked as corners | The floor has little texture (fewer patches) |
| `maxFloorRangeRatio` | 3 | | A tilted camera sees far, blurry floor |
| `maxIterationsPerLevel` | 12 | Alignment does not converge on fast motion | Frame time is too high |
| `huberK` | 10 | | Moving objects / shadows in view pull the estimate |
| `yawPriorRelWeight` | 3 | The compass is good and the image heading drifts | The compass is disturbed (indoors, near motors) |
| `minPatches` | 20 | False matches on poor texture | Tracking is lost too often on sparse floors |
| `maxMeanAbsResidual` | 18 | Lighting changes cause losses | False matches are accepted |
| `keyframeMaxTranslationRatio` | 0.35 | | Long straight flights drift (more keyframes, less extrapolation) |
| `mapKeyframes` | 12 | The flight covers a larger area and comes back | RAM is short (each keyframe ~11 KB) |
| `recoverySearchRatio` | 0.12 | Fast jerks lose tracking | Repetitive floors give false recoveries |
| `maxJumpRatio` / `maxJumpYawDeg` | 0.25 / 12 | Real motion is rejected (very fast flight) | False jumps get through |

The `host/synthetic_test` program reads some of these from environment variables
(`PVO_MAP`, `PVO_RECOVERY`, `PVO_GAIN`, `PVO_NUMERIC`, `PVO_FPS`, `PVO_DROP`, `PVO_HAND`,
`PVO_ROT`) for quick experiments, see [design.md](design.md#tests).
