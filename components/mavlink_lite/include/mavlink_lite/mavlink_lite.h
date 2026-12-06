// Minimal MAVLink v1/v2 parser and v2 encoder for the handful of messages the VO sensor needs.
// Portable C++ (no ESP-IDF dependency) so it is unit-tested on the host.
#pragma once

#include <cstddef>
#include <cstdint>

namespace mavlite {

constexpr uint32_t MSG_HEARTBEAT = 0;
constexpr uint32_t MSG_ATTITUDE = 30;
constexpr uint32_t MSG_COMMAND_LONG = 76;
constexpr uint32_t MSG_VISION_POSITION_ESTIMATE = 102;
constexpr uint32_t MSG_DISTANCE_SENSOR = 132;

constexpr uint16_t MAV_CMD_SET_MESSAGE_INTERVAL = 511;

/** CRC_EXTRA of a supported message, -1 when unknown (the frame is then skipped). */
int crcExtra(uint32_t msgId);

struct Frame {
    uint8_t sysId = 0, compId = 0;
    uint32_t msgId = 0;
    uint8_t len = 0;
    uint8_t payload[255] = {};  // zero-filled past `len` (MAVLink 2 trailing-zero truncation)
};

/** Byte-at-a-time parser. push() returns true when `frame` holds a CRC-checked message. */
class Parser {
public:
    bool push(uint8_t b, Frame& frame);
    uint32_t crcErrors() const { return crcErrors_; }

private:
    enum class St { Idle, Header, Payload, Crc, Signature };
    St st_ = St::Idle;
    bool v2_ = false;
    uint8_t hdr_[9] = {};
    int hdrLen_ = 0, hdrNeed_ = 0;
    uint8_t len_ = 0;
    int got_ = 0;
    uint8_t buf_[255] = {};
    uint8_t crc_[2] = {};
    int sigLeft_ = 0;
    uint32_t crcErrors_ = 0;
    Frame pending_;
    bool pendingOk_ = false;
};

// ------------------------------------------------------------------ decoded messages

struct Attitude {
    uint32_t timeBootMs;
    float roll, pitch, yaw;
    float rollSpeed, pitchSpeed, yawSpeed;
};
bool decodeAttitude(const Frame& f, Attitude& out);

struct DistanceSensor {
    uint32_t timeBootMs;
    uint16_t minCm, maxCm, currentCm;
    uint8_t type, id, orientation, covariance;
};
bool decodeDistanceSensor(const Frame& f, DistanceSensor& out);

// ------------------------------------------------------------------ encoders (MAVLink 2)
// Each returns the frame length written to `out` (needs up to 280 bytes).

size_t encodeHeartbeat(uint8_t sys, uint8_t comp, uint8_t& seq, uint8_t type, uint8_t* out);

/** Position in a local NED frame (m) and attitude (rad); covariance omitted (NaN-free zeros). */
size_t encodeVisionPositionEstimate(uint8_t sys, uint8_t comp, uint8_t& seq, uint64_t usec, float x, float y, float z,
                                    float roll, float pitch, float yaw, uint8_t resetCounter, uint8_t* out);

size_t encodeCommandLong(uint8_t sys, uint8_t comp, uint8_t& seq, uint8_t targetSys, uint8_t targetComp, uint16_t command,
                         const float params[7], uint8_t* out);

/** COMMAND_LONG MAV_CMD_SET_MESSAGE_INTERVAL for `msgId` at `hz`. */
size_t encodeSetMessageInterval(uint8_t sys, uint8_t comp, uint8_t& seq, uint8_t targetSys, uint8_t targetComp,
                                uint32_t msgId, float hz, uint8_t* out);

}  // namespace mavlite
