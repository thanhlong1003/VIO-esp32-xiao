#include "mavlink_lite/mavlink_lite.h"

#include <cstring>

namespace mavlite {

namespace {

void crcAccumulate(uint8_t b, uint16_t& crc) {
    uint8_t tmp = b ^ static_cast<uint8_t>(crc & 0xff);
    tmp ^= static_cast<uint8_t>(tmp << 4);
    crc = static_cast<uint16_t>((crc >> 8) ^ (static_cast<uint16_t>(tmp) << 8) ^ (static_cast<uint16_t>(tmp) << 3) ^ (tmp >> 4));
}

uint16_t crcOf(const uint8_t* p, size_t n, uint16_t crc = 0xffff) {
    for (size_t i = 0; i < n; ++i) crcAccumulate(p[i], crc);
    return crc;
}

template <typename T>
void put(uint8_t* p, size_t& off, T v) {
    std::memcpy(p + off, &v, sizeof(T));  // MAVLink is little-endian, like Xtensa / ARM / x86
    off += sizeof(T);
}

template <typename T>
T get(const uint8_t* p, size_t off) {
    T v;
    std::memcpy(&v, p + off, sizeof(T));
    return v;
}

/** Wraps `payload` in a MAVLink 2 frame (trailing zero bytes truncated, as the spec requires). */
size_t finish(uint8_t sys, uint8_t comp, uint8_t& seq, uint32_t msgId, const uint8_t* payload, size_t len, uint8_t* out) {
    while (len > 1 && payload[len - 1] == 0) --len;
    out[0] = 0xFD;
    out[1] = static_cast<uint8_t>(len);
    out[2] = 0;  // incompat flags
    out[3] = 0;  // compat flags
    out[4] = seq++;
    out[5] = sys;
    out[6] = comp;
    out[7] = static_cast<uint8_t>(msgId & 0xff);
    out[8] = static_cast<uint8_t>((msgId >> 8) & 0xff);
    out[9] = static_cast<uint8_t>((msgId >> 16) & 0xff);
    std::memcpy(out + 10, payload, len);
    uint16_t crc = crcOf(out + 1, 9 + len);
    crcAccumulate(static_cast<uint8_t>(crcExtra(msgId)), crc);
    out[10 + len] = static_cast<uint8_t>(crc & 0xff);
    out[11 + len] = static_cast<uint8_t>(crc >> 8);
    return 12 + len;
}

}  // namespace

int crcExtra(uint32_t msgId) {
    switch (msgId) {
        case MSG_HEARTBEAT: return 50;
        case MSG_ATTITUDE: return 39;
        case MSG_COMMAND_LONG: return 152;
        case MSG_VISION_POSITION_ESTIMATE: return 158;
        case MSG_DISTANCE_SENSOR: return 85;
        default: return -1;
    }
}

bool Parser::push(uint8_t b, Frame& frame) {
    switch (st_) {
        case St::Idle:
            if (b == 0xFD || b == 0xFE) {
                v2_ = b == 0xFD;
                hdrLen_ = 0;
                hdrNeed_ = v2_ ? 9 : 5;  // bytes after the magic, up to and including the msg id
                st_ = St::Header;
            }
            return false;
        case St::Header:
            hdr_[hdrLen_++] = b;
            if (hdrLen_ == hdrNeed_) {
                len_ = hdr_[0];
                got_ = 0;
                st_ = len_ ? St::Payload : St::Crc;
            }
            return false;
        case St::Payload:
            buf_[got_++] = b;
            if (got_ == len_) {
                got_ = 0;
                st_ = St::Crc;
            }
            return false;
        case St::Crc: {
            crc_[got_++] = b;
            if (got_ < 2) return false;
            st_ = St::Idle;
            const bool isSigned = v2_ && (hdr_[1] & 0x01);
            if (isSigned) {  // the 13-byte signature follows; report the frame after it
                sigLeft_ = 13;
                st_ = St::Signature;
                pendingOk_ = false;
            }
            const uint32_t msgId = v2_ ? (hdr_[6] | (hdr_[7] << 8) | (static_cast<uint32_t>(hdr_[8]) << 16)) : hdr_[4];
            const int extra = crcExtra(msgId);
            if (extra < 0) return false;  // not one of ours: drop silently
            uint16_t crc = crcOf(hdr_, hdrNeed_);
            crc = crcOf(buf_, len_, crc);
            crcAccumulate(static_cast<uint8_t>(extra), crc);
            if (crc != (crc_[0] | (crc_[1] << 8))) {
                ++crcErrors_;
                return false;
            }
            Frame& dst = isSigned ? pending_ : frame;
            std::memset(dst.payload, 0, sizeof(dst.payload));
            std::memcpy(dst.payload, buf_, len_);
            dst.len = len_;
            dst.msgId = msgId;
            dst.sysId = v2_ ? hdr_[4] : hdr_[2];
            dst.compId = v2_ ? hdr_[5] : hdr_[3];
            if (isSigned) {
                pendingOk_ = true;
                return false;
            }
            return true;
        }
        case St::Signature:
            if (--sigLeft_ == 0) {
                st_ = St::Idle;
                if (pendingOk_) {
                    frame = pending_;
                    pendingOk_ = false;
                    return true;
                }
            }
            return false;
    }
    return false;
}

bool decodeAttitude(const Frame& f, Attitude& o) {
    if (f.msgId != MSG_ATTITUDE) return false;
    const uint8_t* p = f.payload;
    o.timeBootMs = get<uint32_t>(p, 0);
    o.roll = get<float>(p, 4);
    o.pitch = get<float>(p, 8);
    o.yaw = get<float>(p, 12);
    o.rollSpeed = get<float>(p, 16);
    o.pitchSpeed = get<float>(p, 20);
    o.yawSpeed = get<float>(p, 24);
    return true;
}

bool decodeDistanceSensor(const Frame& f, DistanceSensor& o) {
    if (f.msgId != MSG_DISTANCE_SENSOR) return false;
    const uint8_t* p = f.payload;
    o.timeBootMs = get<uint32_t>(p, 0);
    o.minCm = get<uint16_t>(p, 4);
    o.maxCm = get<uint16_t>(p, 6);
    o.currentCm = get<uint16_t>(p, 8);
    o.type = p[10];
    o.id = p[11];
    o.orientation = p[12];
    o.covariance = p[13];
    return true;
}

size_t encodeHeartbeat(uint8_t sys, uint8_t comp, uint8_t& seq, uint8_t type, uint8_t* out) {
    uint8_t p[9];
    size_t o = 0;
    put<uint32_t>(p, o, 0);  // custom_mode
    put<uint8_t>(p, o, type);
    put<uint8_t>(p, o, 8);  // MAV_AUTOPILOT_INVALID
    put<uint8_t>(p, o, 0);  // base_mode
    put<uint8_t>(p, o, 4);  // MAV_STATE_ACTIVE
    put<uint8_t>(p, o, 3);  // mavlink_version
    return finish(sys, comp, seq, MSG_HEARTBEAT, p, o, out);
}

size_t encodeVisionPositionEstimate(uint8_t sys, uint8_t comp, uint8_t& seq, uint64_t usec, float x, float y, float z,
                                    float roll, float pitch, float yaw, uint8_t resetCounter, uint8_t* out) {
    uint8_t p[117] = {};
    size_t o = 0;
    put<uint64_t>(p, o, usec);
    put<float>(p, o, x);
    put<float>(p, o, y);
    put<float>(p, o, z);
    put<float>(p, o, roll);
    put<float>(p, o, pitch);
    put<float>(p, o, yaw);
    o += 21 * sizeof(float);  // covariance[21]: zeros ("unknown" for ArduPilot; NaN would be stricter)
    put<uint8_t>(p, o, resetCounter);
    return finish(sys, comp, seq, MSG_VISION_POSITION_ESTIMATE, p, o, out);
}

size_t encodeCommandLong(uint8_t sys, uint8_t comp, uint8_t& seq, uint8_t targetSys, uint8_t targetComp, uint16_t command,
                         const float params[7], uint8_t* out) {
    uint8_t p[33];
    size_t o = 0;
    for (int i = 0; i < 7; ++i) put<float>(p, o, params[i]);
    put<uint16_t>(p, o, command);
    put<uint8_t>(p, o, targetSys);
    put<uint8_t>(p, o, targetComp);
    put<uint8_t>(p, o, 0);  // confirmation
    return finish(sys, comp, seq, MSG_COMMAND_LONG, p, o, out);
}

size_t encodeSetMessageInterval(uint8_t sys, uint8_t comp, uint8_t& seq, uint8_t targetSys, uint8_t targetComp,
                                uint32_t msgId, float hz, uint8_t* out) {
    const float params[7] = {static_cast<float>(msgId), hz > 0 ? 1e6f / hz : -1.f, 0, 0, 0, 0, 0};
    return encodeCommandLong(sys, comp, seq, targetSys, targetComp, MAV_CMD_SET_MESSAGE_INTERVAL, params, out);
}

}  // namespace mavlite
