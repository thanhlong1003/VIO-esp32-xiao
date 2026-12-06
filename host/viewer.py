#!/usr/bin/env python3
"""Live viewer for the XIAO VO board: camera image with tracked patches, top-down track, stats.

    python3 viewer.py                      # USB cable (auto-detects /dev/cu.usbmodem* or /dev/ttyACM*)
    python3 viewer.py --port /dev/cu.usbmodem1201
    python3 viewer.py --udp 192.168.4.1    # over the board's Wi-Fi AP "XIAO-VO"
    python3 viewer.py --record run.csv     # also log one CSV row per received frame

Keys: r = reset VO on the board, c = clear track, s = save screenshot + raw frame, q / Esc = quit.
Board log lines are printed to this terminal. Needs numpy and opencv-python (macOS system python
has both). Protocol: main/debug_link.h.
"""
import argparse
import glob
import math
import os
import select
import socket
import struct
import sys
import termios
import threading
import time
import tty
from collections import deque

try:
    import cv2
    import numpy as np
except ImportError:
    sys.exit("viewer needs numpy + opencv. If ESP-IDF's export.sh is active, run it with /usr/bin/python3 "
             "(the IDF Python has no OpenCV), or: pip install numpy opencv-python")

SYNC = b"\xA5\x5AXV"
SCALE = 4  # image zoom
TRACK_PX = 480
COLORS = {0: (60, 60, 200), 1: (80, 220, 80), 2: (0, 160, 255), 3: (0, 230, 255)}  # BGR
STATE_NAMES = {0: "lost", 1: "tracked", 2: "out", 3: "new kf"}


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        t = (b ^ (crc & 0xFF)) & 0xFF
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


class StreamParser:
    """Splits the USB byte stream into debug packets and log text."""

    def __init__(self, on_packet, on_log):
        self.buf = bytearray()
        self.on_packet = on_packet
        self.on_log = on_log
        self.text = bytearray()
        self.crc_errors = 0

    def feed(self, data: bytes):
        self.buf += data
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                keep = 3  # a sync word may straddle two reads
                self._log(self.buf[:-keep] if len(self.buf) > keep else b"")
                del self.buf[: max(0, len(self.buf) - keep)]
                return
            if i > 0:
                self._log(self.buf[:i])
                del self.buf[:i]
            if len(self.buf) < 7:
                return
            ptype = self.buf[4]
            plen = struct.unpack_from("<H", self.buf, 5)[0]
            if plen > 4096:
                del self.buf[:1]
                continue
            total = 7 + plen + 2
            if len(self.buf) < total:
                return
            pkt = bytes(self.buf[:total])
            if crc16(pkt[4 : 7 + plen]) == struct.unpack_from("<H", pkt, 7 + plen)[0]:
                self.on_packet(ptype, pkt[7 : 7 + plen])
                del self.buf[:total]
            else:
                self.crc_errors += 1
                del self.buf[:1]

    def feed_datagram(self, data: bytes):
        if len(data) >= 9 and data[:4] == SYNC:
            plen = struct.unpack_from("<H", data, 5)[0]
            if len(data) >= 9 + plen and crc16(data[4 : 7 + plen]) == struct.unpack_from("<H", data, 7 + plen)[0]:
                self.on_packet(data[4], data[7 : 7 + plen])
            else:
                self.crc_errors += 1

    def _log(self, data):
        self.text += data
        while b"\n" in self.text:
            line, _, rest = self.text.partition(b"\n")
            self.text = bytearray(rest)
            s = line.decode("utf-8", "replace").replace("\r", "")
            s = s.replace("\x1b[0;32m", "").replace("\x1b[0;33m", "").replace("\x1b[0;31m", "").replace("\x1b[0m", "")
            if s.strip():
                self.on_log(s)


class FrameAssembler:
    INFO = struct.Struct("<IIBBBBfffffIHHHH")

    def __init__(self):
        self.pending = {}
        self.lock = threading.Lock()
        self.latest = None
        self.frames = 0

    def on_packet(self, ptype, payload):
        if ptype == 1:
            v = self.INFO.unpack_from(payload, 0)
            info = dict(zip(
                ["frame", "time_ms", "ok", "new_kf", "reset", "flags", "x", "y", "h", "yaw", "res", "vo_us",
                 "patches", "w", "h_px", "n"], v))
            feats = []
            o = self.INFO.size
            for _ in range(info["n"]):
                u, vv, st = struct.unpack_from("<HHB", payload, o)
                feats.append((u / 8.0, vv / 8.0, st))
                o += 5
            info["feats"] = feats
            entry = self.pending.setdefault(info["frame"], {"img": None, "got": 0})
            entry["info"] = info
            if entry["img"] is None:
                entry["img"] = bytearray(info["w"] * info["h_px"])
            self._check(info["frame"])
        elif ptype == 2:
            frame, off = struct.unpack_from("<II", payload, 0)
            data = payload[8:]
            entry = self.pending.setdefault(frame, {"img": None, "got": 0, "chunks": []})
            if entry["img"] is None:
                entry.setdefault("chunks", []).append((off, data))
            else:
                entry["img"][off : off + len(data)] = data
            entry["got"] += len(data)
            self._check(frame)

    def _check(self, frame):
        e = self.pending.get(frame)
        if not e or "info" not in e:
            return
        for off, data in e.pop("chunks", []):
            e["img"][off : off + len(data)] = data
        info = e["info"]
        if e["got"] >= info["w"] * info["h_px"]:
            img = np.frombuffer(bytes(e["img"]), np.uint8).reshape(info["h_px"], info["w"])
            with self.lock:
                self.latest = (info, img)
                self.frames += 1
            for k in [k for k in self.pending if k <= frame]:
                del self.pending[k]
        elif len(self.pending) > 6:
            for k in sorted(self.pending)[:-3]:
                del self.pending[k]


class SerialLink:
    def __init__(self, port):
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        attrs = termios.tcgetattr(self.fd)
        attrs[2] |= termios.CLOCAL | termios.CREAD
        termios.tcsetattr(self.fd, termios.TCSANOW, attrs)
        self.name = port

    def read(self):
        r, _, _ = select.select([self.fd], [], [], 0.05)
        if not r:
            return b""
        try:
            return os.read(self.fd, 65536)
        except BlockingIOError:
            return b""

    def send(self, data):
        os.write(self.fd, data)

    def close(self):
        os.close(self.fd)


class UdpLink:
    def __init__(self, host):
        self.addr = (host, 14601)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind(("0.0.0.0", 0))
        self.sock.settimeout(0.05)
        self.last_sub = 0.0
        self.name = f"udp {host}"

    def read(self):
        now = time.time()
        if now - self.last_sub > 1.0:
            self.sock.sendto(b"XVSUB", self.addr)
            self.last_sub = now
        try:
            return self.sock.recv(4096)
        except socket.timeout:
            return b""

    def send(self, data):
        self.sock.sendto(data, self.addr)

    def close(self):
        self.sock.close()


class Track:
    def __init__(self):
        self.points = deque(maxlen=20000)  # (x, y, ok)
        self.keyframes = 0
        self.recovered = 0
        self.map_hits = 0

    def add(self, info):
        self.points.append((info["x"], info["y"], bool(info["ok"])))
        self.keyframes += info["new_kf"]
        self.recovered += bool(info["flags"] & 4)
        self.map_hits += bool(info["flags"] & 8)

    def render(self, info):
        img = np.full((TRACK_PX, TRACK_PX, 3), 24, np.uint8)
        pts = np.array([(p[0], p[1]) for p in self.points] or [(0.0, 0.0)])
        mid = (pts.max(0) + pts.min(0)) / 2
        scale = (TRACK_PX / 2 - 20) / max(1.0, float(np.max(pts.max(0) - pts.min(0))) / 2 + 0.5)

        def to_px(x, y):  # world x forward = up, y left = left
            return int(TRACK_PX / 2 - (y - mid[1]) * scale), int(TRACK_PX / 2 - (x - mid[0]) * scale)

        step = 0.5 if scale > 60 else 1.0
        lo = math.floor((mid.min() - TRACK_PX / scale) / step) * step
        for k in np.arange(lo, -lo + step, step):
            px = to_px(k, 0)[1]
            py = to_px(0, k)[0]
            col = (70, 70, 70) if abs(k) > 1e-6 else (110, 110, 110)
            if 0 <= px < TRACK_PX:
                cv2.line(img, (0, px), (TRACK_PX, px), col, 1)
            if 0 <= py < TRACK_PX:
                cv2.line(img, (py, 0), (py, TRACK_PX), col, 1)
        prev = None
        for x, y, ok in self.points:
            p = to_px(x, y)
            if prev is not None:
                cv2.line(img, prev, p, (80, 220, 80) if ok else (60, 60, 220), 2)
            prev = p
        home = to_px(0, 0)
        cv2.drawMarker(img, home, (255, 200, 0), cv2.MARKER_CROSS, 14, 2)
        p = to_px(info["x"], info["y"])
        yaw = info["yaw"]
        tip = to_px(info["x"] + 0.25 * math.cos(yaw), info["y"] + 0.25 * math.sin(yaw))
        cv2.arrowedLine(img, p, tip, (255, 255, 255), 2, tipLength=0.35)
        cv2.circle(img, p, 5, (255, 255, 255), -1)
        cv2.putText(img, f"grid {step:g} m   home +   x fwd(up) y left", (8, TRACK_PX - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (180, 180, 180), 1)
        return img


def compose(info, gray, track, link_name, view_fps, crc_errors):
    cam = cv2.cvtColor(cv2.resize(gray, None, fx=SCALE, fy=SCALE, interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)
    counts = {0: 0, 1: 0, 2: 0, 3: 0}
    for u, v, st in info["feats"]:
        counts[st] = counts.get(st, 0) + 1
        if st == 0:
            continue
        c = (int((u + 0.5) * SCALE), int((v + 0.5) * SCALE))
        half = 2 * SCALE
        cv2.rectangle(cam, (c[0] - half, c[1] - half), (c[0] + half, c[1] + half), COLORS[st], 1)
    cam = cv2.resize(cam, (cam.shape[1] * TRACK_PX // cam.shape[0], TRACK_PX)) if cam.shape[0] != TRACK_PX else cam
    canvas = np.hstack([cam, track.render(info)])
    bar = np.full((84, canvas.shape[1], 3), 16, np.uint8)
    ok = "OK" if info["ok"] else "LOST"
    flags = f"att {'ok' if info['flags'] & 1 else '--'}  rng {'ok' if info['flags'] & 2 else '--'}  map {info['flags'] >> 4}"
    lines = [
        f"{ok:4s}  x {info['x']:+.3f} m  y {info['y']:+.3f} m  h {info['h']:.2f} m  yaw {math.degrees(info['yaw']):+6.1f} deg"
        f"   lost {info['reset']}  new kf {track.keyframes}  re-used kf {track.map_hits}  recovered {track.recovered}",
        f"VO {info['vo_us'] / 1000:5.1f} ms   patches {info['patches']:3d}/{info['n']:3d}  residual {info['res']:4.1f}   "
        f"{flags}   frame {info['frame']}",
        f"{link_name}  view {view_fps:4.1f} fps  crc err {crc_errors}   "
        f"boxes: green tracked, orange off-image, yellow new keyframe   [r]eset [c]lear [s]ave [q]uit",
    ]
    for i, s in enumerate(lines):
        cv2.putText(bar, s, (10, 22 + 24 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (80, 220, 80) if (i == 0 and info["ok"]) else ((80, 80, 240) if i == 0 else (220, 220, 220)), 1)
    return np.vstack([canvas, bar])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port (default: first /dev/cu.usbmodem* or /dev/ttyACM*)")
    ap.add_argument("--udp", metavar="HOST", help="board IP on its Wi-Fi AP, e.g. 192.168.4.1")
    ap.add_argument("--record", metavar="CSV", help="append one row per frame to this CSV file")
    ap.add_argument("--snapshot", metavar="PNG", help="headless: save one composed view after --frames and exit")
    ap.add_argument("--frames", type=int, default=30, help="frames to wait for --snapshot")
    args = ap.parse_args()

    if args.udp:
        link = UdpLink(args.udp)
    else:
        port = args.port or next(iter(sorted(glob.glob("/dev/cu.usbmodem*")) + sorted(glob.glob("/dev/ttyACM*"))), None)
        if not port:
            sys.exit("no /dev/cu.usbmodem* or /dev/ttyACM* found: is the XIAO plugged in? (or use --udp)")
        link = SerialLink(port)
    print(f"viewer: reading {link.name}")

    asm = FrameAssembler()
    parser = StreamParser(asm.on_packet, lambda s: print("board|", s))
    running = True

    def reader():
        while running:
            data = link.read()
            if not data:
                continue
            if isinstance(link, UdpLink):
                parser.feed_datagram(data)
            else:
                parser.feed(data)

    th = threading.Thread(target=reader, daemon=True)
    th.start()

    rec = open(args.record, "a") if args.record else None
    if rec and rec.tell() == 0:
        rec.write("frame,time_ms,ok,x_m,y_m,h_m,yaw_deg,patches,residual,vo_ms,new_kf\n")

    track = Track()
    last_frame = -1
    fps_t, fps_n, view_fps = time.time(), 0, 0.0
    shown = 0
    win = "XIAO VO"
    try:
        while True:
            with asm.lock:
                latest = asm.latest
            if latest and latest[0]["frame"] != last_frame:
                info, gray = latest
                if info["frame"] < last_frame:  # board rebooted
                    track = Track()
                last_frame = info["frame"]
                track.add(info)
                fps_n += 1
                now = time.time()
                if now - fps_t > 1.0:
                    view_fps, fps_t, fps_n = fps_n / (now - fps_t), now, 0
                if rec:
                    rec.write(f"{info['frame']},{info['time_ms']},{info['ok']},{info['x']:.4f},{info['y']:.4f},"
                              f"{info['h']:.3f},{math.degrees(info['yaw']):.2f},{info['patches']},{info['res']:.2f},"
                              f"{info['vo_us'] / 1000:.2f},{info['new_kf']}\n")
                view = compose(info, gray, track, link.name, view_fps, parser.crc_errors)
                shown += 1
                if args.snapshot:
                    if shown >= args.frames:
                        cv2.imwrite(args.snapshot, view)
                        print(f"saved {args.snapshot} after {shown} frames ({view_fps:.1f} fps, crc errors {parser.crc_errors})")
                        break
                    continue
                cv2.imshow(win, view)
            elif args.snapshot:
                time.sleep(0.01)
                continue
            key = cv2.waitKey(10) & 0xFF
            if key in (ord("q"), 27):
                break
            if key == ord("r"):
                link.send(b"XVRST\n")
                track = Track()
            elif key == ord("c"):
                track = Track()
            elif key == ord("s") and latest:
                name = time.strftime("xiao_vo_%Y%m%d_%H%M%S.png")
                cv2.imwrite(name, compose(latest[0], latest[1], track, link.name, view_fps, parser.crc_errors))
                raw = name.replace(".png", "_raw.png")  # the VO's own 160x120 input, e.g. for lens calibration
                cv2.imwrite(raw, latest[1])
                print("saved", name, "and", raw)
            if shown and cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
                break  # window closed with the mouse
    except KeyboardInterrupt:
        pass
    finally:
        running = False
        th.join(timeout=1)
        link.close()
        if rec:
            rec.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
