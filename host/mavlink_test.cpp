// Host test for mavlink_lite.
//   mavlink_test            self-test (encode -> parse round trip)
//   mavlink_test encode     writes HEARTBEAT, VISION_POSITION_ESTIMATE, COMMAND_LONG frames to stdout
//   mavlink_test decode     parses stdin, prints ATTITUDE / DISTANCE_SENSOR lines
// mavlink_crosscheck.py runs the last two against pymavlink.
#include <cmath>
#include <cstdio>
#include <cstring>

#include "mavlink_lite/mavlink_lite.h"

using namespace mavlite;

static size_t encodeAll(uint8_t* buf) {
    uint8_t seq = 0;
    size_t n = 0;
    n += encodeHeartbeat(1, 197, seq, 18 /*MAV_TYPE_ONBOARD_CONTROLLER*/, buf + n);
    n += encodeVisionPositionEstimate(1, 197, seq, 123456789ull, 1.25f, -0.5f, -2.0f, 0.01f, -0.02f, 3.0f, 7, buf + n);
    n += encodeVisionPositionEstimate(1, 197, seq, 5ull, 0, 0, 0, 0, 0, 0, 0, buf + n);  // heavy truncation
    n += encodeSetMessageInterval(1, 197, seq, 1, 1, MSG_ATTITUDE, 50.f, buf + n);
    return n;
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "encode") == 0) {
        uint8_t buf[1024];
        const size_t n = encodeAll(buf);
        fwrite(buf, 1, n, stdout);
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "decode") == 0) {
        Parser parser;
        Frame f;
        int c;
        while ((c = getchar()) != EOF) {
            if (!parser.push(static_cast<uint8_t>(c), f)) continue;
            Attitude a;
            DistanceSensor d;
            if (decodeAttitude(f, a))
                std::printf("ATTITUDE sys=%u t=%u roll=%.4f pitch=%.4f yaw=%.4f\n", f.sysId, a.timeBootMs, a.roll, a.pitch, a.yaw);
            else if (decodeDistanceSensor(f, d))
                std::printf("DISTANCE_SENSOR sys=%u t=%u cur=%u min=%u max=%u orient=%u\n", f.sysId, d.timeBootMs, d.currentCm,
                            d.minCm, d.maxCm, d.orientation);
            else
                std::printf("MSG %u\n", f.msgId);
        }
        std::printf("crc_errors=%u\n", parser.crcErrors());
        return 0;
    }

    // Self-test: everything we encode must parse back with the same payload values.
    uint8_t buf[1024];
    const size_t n = encodeAll(buf);
    Parser parser;
    Frame f;
    int frames = 0;
    bool vpeOk = false;
    for (size_t i = 0; i < n; ++i) {
        if (!parser.push(buf[i], f)) continue;
        ++frames;
        if (f.msgId == MSG_VISION_POSITION_ESTIMATE && !vpeOk) {
            float x, y;
            std::memcpy(&x, f.payload + 8, 4);
            std::memcpy(&y, f.payload + 12, 4);
            vpeOk = std::fabs(x - 1.25f) < 1e-6f && std::fabs(y + 0.5f) < 1e-6f && f.payload[116] == 7;
        }
    }
    const bool ok = frames == 4 && vpeOk && parser.crcErrors() == 0;
    std::printf("mavlink_lite self-test: %d frames, vpe %s, crc errors %u -> %s\n", frames, vpeOk ? "ok" : "BAD",
                parser.crcErrors(), ok ? "PASS" : "FAIL");
    return ok ? 0 : 1;
}
