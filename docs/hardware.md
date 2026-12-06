# Hardware

## Boards

| Board | `menuconfig` → Camera board | Status |
|---|---|---|
| Seeed XIAO ESP32-S3 Sense (OV2640 or OV3660) | Seeed XIAO ESP32-S3 Sense | Tested |
| Espressif ESP32-S3-EYE, Freenove ESP32-S3-WROOM CAM | ESP32-S3-EYE / Freenove | Builds; pins from the vendors' examples, not tried |
| Any other ESP32-S3 + DVP camera + **8 MB octal PSRAM** | Custom pins | Enter the 16 camera pins |

The board needs PSRAM, because the camera frame buffers live there. A board with quad PSRAM
instead of octal needs `CONFIG_SPIRAM_MODE_QUAD=y` in `sdkconfig.defaults`. A board with less than
8 MB of flash needs `CONFIG_ESPTOOLPY_FLASHSIZE_*` changed in the same file.

On a Freenove board, GPIO43/44 are wired to its USB-UART chip, so pick two other free GPIOs for the
FC UART.

## Wiring (XIAO ESP32-S3 Sense)

| XIAO pin | Flight controller (a free SERIALx / TELEMx port) |
|---|---|
| D6 = GPIO43 (TX) | RX |
| D7 = GPIO44 (RX) | TX |
| GND | GND |
| 5V | 5V (the board draws about 250-350 mA with the camera and Wi-Fi on) |

- 3.3 V logic. Every common FC UART is 3.3 V too.
- Logs and flashing stay on the USB-C port, so they never mix with MAVLink on the UART.
- On the bench, with USB-C plugged into the laptop, connect only TX, RX and GND to the FC. This
  avoids feeding 5 V into the board from two sources at once.
- Keep the wires short or twisted with GND. At 921600 baud a long, loose wire next to an ESC causes
  CRC errors (`idf.py monitor` shows them as missing FC messages).

## Mounting

**Point the camera straight down** (`Camera tilt` = 90, the default). This gives the most floor
pixels per metre, the simplest geometry, and no walls in view. Tilts of 30-60° also work (tested in
simulation) but are less accurate. Looking straight ahead does not work: the method tracks the
floor plane.

**Rotation.** At the default setting, the top edge of the image points to the drone's front.
If the board is mounted turned, set `Camera rotation` to the direction the image top points, seen
from above: right (90), back (180) or left (270). To check it, open the viewer and push the drone
forward by hand. With a correct setting, the floor texture moves **down** the image and the track
moves up (+x). If x and y come out swapped or mirrored, the rotation is wrong. A wrong
rotation is the most likely set-up mistake and the FC will fly away with it, so check it before
the first flight.

**Offset.** The VO reports the camera's position. If the camera is more than a few cm from the
centre of gravity, enter the offset on the FC: ArduPilot `VISO_POS_X/Y/Z`, PX4
`EKF2_EV_POS_X/Y/Z` (metres, body frame: x forward, y right, z down).

**Vibration.** The OV2640 is a rolling-shutter sensor, so vibration bends the image. Use a little
foam or a soft mount, and keep the frame rigid between the camera and the FC (the VO uses the FC's
attitude to undo tilt).

**Height.** Accuracy scales with height above the floor (see [design.md](design.md)). With the
stock lens, about 0.5-2 m is the useful range:

| Height | Floor per pixel | Max speed tracked (~15 fps) |
|---|---|---|
| 0.3 m | 2 mm | ~0.35 m/s |
| 0.5 m | 3 mm | ~0.6 m/s |
| 1 m | 6.5 mm | ~1.2 m/s |
| 2 m | 13 mm | ~2.3 m/s |

These are computed for a 66° lens, not measured. Below about 0.3 m the stock fixed-focus lens is
blurred and the view is tiny, so the VO is weakest during take-off and landing. Let the FC use its
baro or rangefinder there.

## Lens

The stock XIAO lens is assumed to have a 66° diagonal field of view (pinhole model). Until it is
calibrated, distances can be off by a few percent. A wider M12 or fisheye lens helps with fast
motion and low heights. Set its field of view and the `Fisheye` option. To calibrate (fx, fy, cx,
cy, plus k1..k4 for a fisheye), use OpenCV's chessboard calibration on the raw 160x120
frames the viewer saves (`s` key, `*_raw.png`), then put the values into `CameraModel` in `main/main.cpp`.
