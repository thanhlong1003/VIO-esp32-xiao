# Design

## The idea

SVO (semi-direct visual odometry) aligns small patches around corners of a keyframe to the new
image, directly on pixel intensities, coarse to fine on an image pyramid. Full SVO also needs a
depth filter that triangulates each patch over many frames, a 6-DoF pose and bundle adjustment,
all in `double`. That does not fit an ESP32-S3: 512 KB of SRAM, a 240 MHz core and a
**single-precision** FPU (doubles are emulated in software).

A drone over a floor does not need the depth filter. The floor plane is known:

- its normal comes from gravity (FC roll/pitch) plus the camera mount tilt;
- its distance is the rangefinder height.

So each keyframe pixel's 3D point is just a ray/plane intersection. What is left fits:

| SVO | `planar_vo` |
|---|---|
| FAST corners, one per grid cell | Shi-Tomasi corners, one per grid cell (10x8) |
| 3D points from a depth filter | Ray/floor intersection (gravity + tilt, rangefinder) |
| Sparse image alignment, 6-DoF, 4x4 patches, pyramid | Sparse image alignment, **x, y, heading** + exposure gain/offset; 4x4 patches with affine warp; 3 levels |
| Feature alignment + bundle adjustment | Not needed: the structure is known |
| Map of keyframes | Up to 12 keyframes; the start keyframe is never evicted |
| Scale unknown (mono) | **Metric**, from the rangefinder |

Per frame:

1. Bin the 320x240 grey frame to 160x120 and build a 3-level pyramid.
2. Predict the pose from the last velocity.
3. Gauss-Newton on 5 unknowns (x, y, heading, gain, offset) with Huber weights and analytic
   Jacobians (numeric for the fisheye model). The FC heading is a prior, gated at 8° of
   disagreement.
4. Accept only if enough patches are used, the residual is low, and the pose did not jump by more
   than 0.25 heights or 12° from the prediction.
5. If that fails, run a 3x3 grid search around the prediction; then try the other map keyframes.
6. When the view has moved far enough from the keyframe, re-use a map keyframe that sees it.
   Only if there is none, make a new keyframe.
7. If tracking fails for 3 frames, hold the pose (with decaying velocity), make a new keyframe
   there, and increase `reset_counter`.

Code: `components/planar_vo/src/planar_vo.cpp`. The library has no ESP-IDF dependency and is
built and tested on the laptop too.

## Fusing roll, pitch and yaw from the FC

The VO estimates only x, y and heading from the image. Roll and pitch come from the flight
controller, and the FC's yaw is fused with the image heading. The board asks the FC for `ATTITUDE`
at 50 Hz and uses the newest sample at each frame. A sample older than 100 ms counts as missing.
The board takes `ATTITUDE` from any MAVLink sender on the UART, so a separate IMU board that sends
`ATTITUDE` also works.

| | How it is used | Without it |
|---|---|---|
| **Roll, pitch** | Rotate each camera ray before it is intersected with the floor. This removes the image shift a tilt causes, so only real motion is left. The rangefinder reading is also corrected to vertical height (`d · cos roll · cos pitch`) | Assumed level. Each degree of tilt reads as ~1.7 cm of motion per metre of height. Fine on a bench, not for flight |
| **Yaw** | (1) The prediction for each frame uses the FC's heading change since the keyframe. (2) A prior in the Gauss-Newton step pulls the image heading towards it (`yawPriorRelWeight`). (3) If image and FC disagree by more than `maxYawDisagreementDeg` (8°), the FC wins and only x, y are re-aligned. (4) The recovery search does not need to try other headings. (5) The NED frame of `VISION_POSITION_ESTIMATE` is aligned to the FC's yaw at start | Heading from the image only. The recovery search also tries ±8°. Output is in a frame aligned with the board's own start heading |

The yaw prior uses the FC's yaw **change** relative to each keyframe, not its absolute value. A
compass with a fixed indoor offset therefore does no harm. A compass that swings while the drone
moves (near steel, or motor currents) does. If the VO heading drifts with the compass, lower
`yawPriorRelWeight` or set it to 0 so the image heading is used alone. Roll and pitch come from
the FC's gyro and accelerometer and need no tuning.

Why roll and pitch are not estimated from the image: with a narrow down-looking lens, a small tilt
and a small sideways move shift the image almost identically. Trying to estimate them did not help
at any setting, so the FC (or an IMU) has to provide them. Making the VO a full VIO, with the IMU
inside the estimator, would need IMU data at a much higher rate than 50 Hz and time-stamped with
the frames. It is a possible next step, but not needed while the FC's attitude is good.

Code: `PlanarVo::process()` and `PlanarVo::track()` in `components/planar_vo/src/planar_vo.cpp`.
The firmware side, `mavlinkRxTask()` and `voTask()`, is in `main/main.cpp`.

## What limits accuracy

**Height.** The VO turns pixel motion into metres by multiplying by the height. A height off by x %
gives distances off by x %. If the height changes without the VO knowing, keyframes made at
different heights are chained with different scales, and this drifts. Use the rangefinder.

**Tilt without attitude.** A narrow, down-looking camera cannot tell "tilted by 1°" from "moved
sideways by h·tan 1°". Without FC attitude, each degree of tilt reads as about 1.7 cm of motion per
metre of height. Estimating roll/pitch from the image was tried and did not help, so the FC's
attitude is required for flight (see [Fusing roll, pitch and yaw](#fusing-roll-pitch-and-yaw-from-the-fc)).

**Speed and blur.** The coarse-to-fine alignment converges if the floor moves less than about
12 pixels (of 160) between frames: about 1.2 m/s per metre of height at ~15 fps. Motion blur at low light hits earlier.

**Floor texture and scene.** Plain glossy tiles give few corners. Moving things (people, fans,
shadows of propellers) in view can pull the estimate. The plausibility gate and the strict
recovery threshold were added after a ceiling fan caused a false 36° jump.

**Camera mount angle.** In simulation with the 66° lens:

| Tilt below horizontal | Tracked |
|---|---|
| 0° (looking ahead) | 0 % |
| 15° | marginal |
| 30-90° | 100 % |

A wide lens helps a forward camera (110°: 84 %, 150°: 96 % at 0°), but straight down stays the
most accurate.

## Tests

`host/run_tests.sh` builds and runs everything with the system C++ compiler (no ESP-IDF):

- `synthetic_test` renders a textured floor and flies a mission: climb to 2 m, 2 m out, yaw 180°,
  back, descend. It adds roll/pitch wobble, rangefinder and attitude noise and gyro drift, and runs
  the frames through the same code as the firmware. It passes if the VO ends within 15 cm of the
  start and never strays more than 30 cm from the true path.
- `synthetic_test 90 66 nofc square` is the hand-held bench test without FC: 4 laps of a 0.6 m
  square with hand tilt and a fixed 1 m height.
- `mavlink_test` is a round-trip test. `mavlink_crosscheck.py` checks the encoder and parser
  against `pymavlink` in both directions.

Usage: `synthetic_test <tiltDeg> <fovDiagDeg> [fc|nofc] [mission|square]`. Environment knobs:
`PVO_MAP`, `PVO_RECOVERY`, `PVO_GAIN`, `PVO_NUMERIC`, `PVO_FPS`, `PVO_DROP` (frames lost every 2 s),
`PVO_HAND` (hand-tilt scale), `PVO_ROT` (camera rotation), `PVO_ROT_TRUE` (rotation used for
rendering, if different).

Results on the current code:

| Case | Tracked | Home error | Max error on path |
|---|---|---|---|
| Mission, down, 66° lens | 100 % | 0.2 cm | 5.1 cm |
| Mission, 45° tilt | 100 % | 2.4 cm | 5.9 cm |
| Mission, 100° lens | 100 % | 0.6 cm | 6.5 cm |
| Mission, camera rotated 90° | 100 % | 0.4 cm | 5.5 cm |
| Hand-held square, no FC (~10 m path) | 100 % | 4.4 cm | 13.5 cm |
| Mission, 3 frames lost every 2 s | 100 % | 0.9 cm | 5.2 cm |

Effect of the drift work (4 hand-held laps, about 10 m of path):

| Case | Before | After |
|---|---|---|
| No FC, normal hand tilt (~4°) | 17 cm at the start point | 4.4 cm |
| No FC, shaky hand (~12°) | 40 cm | 40 cm (tilt, needs attitude) |
| With FC attitude, shaky hand | 0.8 cm | 0.8 cm |
| Real XIAO held still for 72 s, ceiling fan in view | one 36° / 12 cm jump | 1 cm, 0.3° |

The synthetic floor does not model real floors, rolling shutter, motion blur or auto-exposure. The
numbers show the geometry and code are right, not how it will fly.

On hardware the VO takes 17-30 ms per frame (~17-25 fps with the viewer attached). It takes about
0.1 ms on a laptop.

## Known limits and next steps

1. **Lens calibration.** The model is an uncalibrated pinhole from a guessed 66° diagonal FOV.
   Calibrate it (see [hardware.md](hardware.md#lens)).
2. **Exposure.** Auto-exposure is on and the VO estimates gain and offset. If tracking drops when
   the light changes, lock exposure after start-up and shorten it against blur.
3. **Timing.** The capture time is taken after readout. Tune `VISO_DELAY_MS` / `EKF2_EV_DELAY` from
   logs (VO position vs. IMU).
4. **Not yet done on hardware:** a measured hand-held run over a floor, and anything with a real FC.
5. **Speed.** Most of the time is in alignment at level 0. Fewer iterations there, or the ESP32-S3
   SIMD instructions (`esp-dsp`), would raise the frame rate.
