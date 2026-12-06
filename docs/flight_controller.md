# Flight controller set-up

The board talks MAVLink 2 to the FC over one UART (921600 baud by default). Wiring:
[hardware.md](hardware.md).

## What goes over the wire

| Direction | Message | Rate | Used for |
|---|---|---|---|
| FC → board | `HEARTBEAT` | 1 Hz | Finds the FC's system id |
| FC → board | `ATTITUDE` | 50 Hz | Roll/pitch remove tilt from the image; yaw is a prior for heading |
| FC → board | `DISTANCE_SENSOR` (orientation 25 = down) | 20 Hz | Height above the floor = the metric scale |
| board → FC | `COMMAND_LONG` `SET_MESSAGE_INTERVAL` | until the streams arrive | Asks for the two streams above |
| board → FC | `VISION_POSITION_ESTIMATE` | every VO frame (~15-25 Hz) | The position estimate |
| board → FC | `HEARTBEAT` (`MAV_TYPE_ONBOARD_CONTROLLER`, component 197) | 1 Hz | |

How roll, pitch and yaw are fused: [design.md](design.md#fusing-roll-pitch-and-yaw-from-the-fc).

`VISION_POSITION_ESTIMATE` details:

- **Frame**: local NED. The axes are aligned with the FC's yaw at the moment the VO first got
  attitude, so with a working compass x is north and y is east. The origin is where the VO started
  (power-on, or the last reset from the viewer).
- **z** is minus the rangefinder height (the VO does not measure height itself). Leave the FC's
  height source on baro or rangefinder.
- Roll and pitch are the FC's own values echoed back; yaw is the VO's heading in NED.
- `reset_counter` goes up when the VO lost the floor for several frames and restarted from its
  last pose. The EKF then treats the next estimate as a jump, not a velocity.
- It is **only sent while tracking is good and attitude is fresh** (< 100 ms old). When the VO
  loses the floor, the messages stop and the EKF falls back to dead reckoning, then to its
  failsafe.
- `usec` is the board's capture time. Delay from capture to message is about 30-60 ms; set it on
  the FC (below).

## ArduPilot (4.1 or newer)

| Parameter | Value | Why |
|---|---|---|
| `SERIALx_PROTOCOL` | 2 | MAVLink 2 on the board's port |
| `SERIALx_BAUD` | 921 | Must match `VO_UART_BAUD` |
| `VISO_TYPE` | 1 | MAVLink visual odometry |
| `VISO_DELAY_MS` | 50 | Capture-to-message delay. Start here, tune from logs |
| `VISO_POS_X/Y/Z` | camera offset from the CG, m | Only if it is more than a few cm |
| `EK3_SRC1_POSXY` | 6 | ExternalNav |
| `EK3_SRC1_VELXY` | 0 (or 5 to keep optical flow) | |
| `EK3_SRC1_POSZ` | 1 (baro) or 2 (rangefinder) | |
| `EK3_SRC1_YAW` | 1 (compass) | The VO's frame is aligned to the compass yaw |
| `RNGFND1_TYPE` / `RNGFND1_ORIENT` | your sensor / 25 | The board only uses a down-facing `DISTANCE_SENSOR` |
| `FS_EKF_ACTION` | 1 (land) or 2 (AltHold) | What happens if the VO stops for too long |

Reboot after changing them. Then check:

1. **MAVLink Inspector** (Mission Planner: Ctrl+F) shows `VISION_POSITION_ESTIMATE` from
   component 197 at 15-25 Hz while the camera sees textured floor (no arming needed).
2. The messages tab says `EKF3 IMU0 is using external nav data`.
3. Carry the drone 1 m forward by hand: the local position (`LOCAL_POSITION_NED`) moves 1 m along
   the drone's heading.

With ExternalNav the FC can use LOITER, GUIDED and AUTO indoors. Keep ALT_HOLD on a switch as the
manual fallback.

## PX4 (v1.14 or newer, untested)

| Parameter | Value | Why |
|---|---|---|
| `MAV_1_CONFIG` | the port (e.g. TELEM 2) | |
| `MAV_1_MODE` | Onboard | |
| `SER_TEL2_BAUD` (for TELEM 2) | 921600 | Must match `VO_UART_BAUD` |
| `EKF2_EV_CTRL` | 1 | Fuse horizontal position only |
| `EKF2_EV_DELAY` | 50 ms | Tune from logs |
| `EKF2_EV_NOISE_MD` | 1 | Use the parameter noise (the message carries no covariance) |
| `EKF2_EVP_NOISE` | 0.05 m | |
| `EKF2_EV_POS_X/Y/Z` | camera offset from the CG, m | |
| `EKF2_HGT_REF` | Baro or Range sensor | |

PX4 also answers `SET_MESSAGE_INTERVAL` and sends `DISTANCE_SENSOR` with orientation 25 for a
down-facing rangefinder, so nothing else changes on the board.

## Staged test plan

Do not skip steps. Each one catches a different set-up mistake.

1. **Bench, no FC.** Hold the board level at `VO_DEFAULT_HEIGHT_CM` over a textured floor and slide
   it 1 m. The viewer's track should show about 1 m in the right direction. This checks the camera,
   rotation setting and texture.
2. **Hand-held with the FC connected, props off.** The board log should say `FC att ok dist ok`.
   Walk a 2 m square with the drone, holding it at different heights: the track should close within
   about 10 cm, and the FC's local position should match.
3. **Tethered or low hover in ALT_HOLD.** Watch the FC's position estimate while the pilot holds
   position. It should not wander or jump. Tune `VISO_DELAY_MS` / `EKF2_EV_DELAY` if it oscillates.
4. **LOITER at 1 m** with the pilot ready to switch to ALT_HOLD.
5. **GUIDED / mission.**
