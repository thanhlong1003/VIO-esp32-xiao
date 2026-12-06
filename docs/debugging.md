# Debugging

## Live viewer

`host/viewer.py` shows what the board sees:

- the VO image (4x zoom) with every keyframe patch;
- a top-down track from the start point;
- the numbers: position, height, yaw, patches, residual, VO time, and whether FC attitude and the
  rangefinder are arriving.

It works on macOS and Linux and needs Python 3 with `numpy` and `opencv-python`:

```bash
pip install -r host/requirements.txt
```

```bash
python3 host/viewer.py
```

By default it reads the **USB cable**, finding `/dev/cu.usbmodem*` or `/dev/ttyACM*` on its own.
Close `idf.py monitor` first: only one program can hold the port. Board log lines are printed in
the terminal.

| Option / key | What |
|---|---|
| `--port /dev/ttyACM0` | Pick the serial port |
| `--udp 192.168.4.1` | Read over the board's Wi-Fi access point instead (join `XIAO-VO` first) |
| `--record run.csv` | Log one row per frame |
| `--snapshot out.png --frames 30` | Headless: save one view and exit |
| `r` | Reset the VO on the board (new origin) |
| `c` | Clear the drawn track |
| `s` | Save a screenshot plus the raw 160x120 frame |
| `q` / Esc | Quit |

How to read it:

- **Boxes**: green = tracked in this frame, orange = projected outside the image, yellow = a new
  keyframe was made.
- **Track**: green where the VO measured the frame, red where it held the pose; `+` is the start.
- **Bottom bar**: lost frames, new keyframes, re-used map keyframes, recoveries, map size.

If ESP-IDF's `export.sh` is active, its Python may not have OpenCV. Run the viewer with the
system's `python3` (on macOS `/usr/bin/python3`) or from another terminal.

The board sends a snapshot whenever its sender task is free (about 20 fps over USB). The VO task
never waits for it. The packet format is described in `main/debug_link.h`.

## Serial log

`idf.py monitor` (or the viewer) prints a status line every 2 s:

```
xiao_vo: 17.2 fps, VO 22.2 ms, ok 100% | x -0.00 y -0.00 h 1.00 yaw -0.0 | patches 68 res 1.3 | FC att ok dist ok
```

| Field | Meaning | Healthy |
|---|---|---|
| fps | Camera frames processed per second | 15-25 |
| VO | Time for one VO update | < 35 ms |
| ok | Frames tracked | > 95 % in normal flight |
| patches | Keyframe patches used | > 40 |
| res | Mean photometric error (grey levels) | < 8; the gate is 18 |
| FC att / dist | Attitude and rangefinder from the FC within the last 100 / 300 ms | `ok ok` before flying |

## UDP CSV

With the debug Wi-Fi on, every frame is broadcast as CSV to UDP port 14600 on the access point:

```
time_ms,ok,x_m,y_m,height_m,yaw_deg,patches,mean_abs_residual,new_keyframe,vo_us
```

```bash
nc -ul 14600
```

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| Boot loop: `ESP_ERROR_CHECK failed` on `initCamera()` (often `0x105`) | Wrong board selected, or the camera ribbon is loose | Check `Camera board`, reseat the ribbon |
| Boot loop with PSRAM errors | Board has quad PSRAM or none | See [hardware.md](hardware.md#boards) |
| `ok` low, few patches | Floor has no texture, too dark, or out of focus | Add texture (tape, a mat), more light, raise the drone above ~0.3 m |
| Track goes the wrong way or sideways | Wrong `Camera rotation` | Re-check with the push-forward test in [hardware.md](hardware.md#mounting) |
| Distances too short or too long | Height wrong: no rangefinder, or `VO_DEFAULT_HEIGHT_CM` not the real height | Connect the rangefinder or set the real height |
| Track moves when the board only tilts | No FC attitude (`FC att --`) | Connect the FC UART; without attitude each degree of tilt reads as ~1.7 cm per metre of height |
| `FC att --` with the FC connected | TX/RX swapped, baud mismatch, or the port is not MAVLink 2 | Swap the wires, check `SERIALx_PROTOCOL`/`SERIALx_BAUD` |
| `FC dist --` | No down-facing rangefinder, or it reports out of range | `RNGFND1_ORIENT` = 25, check min/max distance |
| Sudden jumps | Moving things in view (people, fans, shadows), a repetitive floor | Keep the view clear; lower `recoverySearchRatio` |
| Viewer: `no /dev/cu.usbmodem*` | Port held by `idf.py monitor`, or a charge-only cable | Close the monitor, use a data cable |
| Viewer: `needs numpy + opencv` | IDF's Python is active | Use the system `python3` |
| `export.sh`: missing `ruamel.yaml` (Python 3.9) | Newer wheels name their metadata `ruamel_yaml` | In the IDF venv: `pip install ruamel.yaml==0.17.40 ruamel.yaml.clib==0.2.8` |
| `idf.py flash` cannot connect | Board busy or wrong port | Hold BOOT, tap RESET, release BOOT, then flash |
