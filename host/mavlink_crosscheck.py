#!/usr/bin/env python3
"""Cross-checks mavlink_lite against pymavlink (both directions).

    python mavlink_crosscheck.py            # needs pymavlink and host/build/mavlink_test
"""
import os
import subprocess
import sys

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import common as mavlink2  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
BIN = os.path.join(HERE, "build", "mavlink_test")


class Sink:
    def write(self, _):
        pass


def main() -> int:
    ok = True

    # 1) Our encoder -> pymavlink parser.
    data = subprocess.run([BIN, "encode"], check=True, capture_output=True).stdout
    mav = mavlink2.MAVLink(Sink())
    mav.robust_parsing = True
    msgs = mav.parse_buffer(data) or []
    names = [m.get_type() for m in msgs]
    print("pymavlink parsed:", names)
    vpe = [m for m in msgs if m.get_type() == "VISION_POSITION_ESTIMATE"]
    ok &= names == ["HEARTBEAT", "VISION_POSITION_ESTIMATE", "VISION_POSITION_ESTIMATE", "COMMAND_LONG"]
    ok &= bool(vpe) and abs(vpe[0].x - 1.25) < 1e-6 and abs(vpe[0].y + 0.5) < 1e-6 and vpe[0].reset_counter == 7
    ok &= bool(vpe) and vpe[0].usec == 123456789
    cmd = [m for m in msgs if m.get_type() == "COMMAND_LONG"]
    ok &= bool(cmd) and cmd[0].command == 511 and cmd[0].param1 == 30 and abs(cmd[0].param2 - 20000) < 1e-3

    # 2) pymavlink encoder (v1 and v2) -> our parser.
    out = bytearray()
    for v2 in (False, True):
        m = mavlink2.MAVLink(Sink(), srcSystem=1, srcComponent=1)
        if not v2:
            m.WIRE_PROTOCOL_VERSION = "1.0"
            m.mavlink20 = lambda: False  # force v1 framing
        out += mavlink2.MAVLink_attitude_message(1234, 0.1, -0.2, 2.5, 0, 0, 0).pack(m, force_mavlink1=not v2)
        out += mavlink2.MAVLink_distance_sensor_message(1240, 5, 800, 153, 0, 0, 25, 0).pack(m, force_mavlink1=not v2)
    out = b"\x00\x13garbage" + bytes(out)
    res = subprocess.run([BIN, "decode"], input=bytes(out), check=True, capture_output=True, text=False).stdout.decode()
    print(res.strip())
    lines = res.strip().splitlines()
    ok &= sum(l.startswith("ATTITUDE") and "roll=0.1000 pitch=-0.2000 yaw=2.5000" in l for l in lines) == 2
    ok &= sum(l.startswith("DISTANCE_SENSOR") and "cur=153" in l and "orient=25" in l for l in lines) == 2
    ok &= "crc_errors=0" in res

    print("cross-check:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
