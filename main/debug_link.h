// Live debug stream for the laptop viewer (host/viewer.py): VO image, tracked patches and pose.
//
// Transport: the USB-C cable (same port as the logs; binary packets carry a sync word + CRC so the
// viewer separates them from log text) and, when Wi-Fi debug is on, UDP to whichever laptop sent
// "XVSUB" to 192.168.4.1:14601 in the last 5 s. Unicast, because broadcast on a Wi-Fi AP is sent
// at the 1 Mb/s basic rate.
//
// The VO task never waits: it fills the snapshot only when the sender (core 0) is idle, so the
// viewer gets as many frames as the link can carry and the VO rate is unaffected.
//
// Packet: A5 5A 'X' 'V' | type u8 | len u16 | payload | crc16 (MAVLink X.25 over type..payload)
//   type 1 FRAME: frame u32, time_ms u32, ok u8, new_kf u8, reset_counter u8, flags u8
//                 (bit0 attitude, bit1 rangefinder, bit2 recovered, bit3 map keyframe re-used,
//                 bits4-7 keyframes in the map), x f32, y f32, h f32, yaw_rad f32,
//                 residual f32, vo_us u32, patches u16, w u16, h u16, n u16,
//                 n x { u u16 (px*8), v u16 (px*8), state u8 }
//   type 2 IMAGE: frame u32, offset u32, bytes...  (w*h 8-bit gray, row-major)
// Commands to the board (USB or UDP, ASCII): "XVRST" resets the VO, "XVSUB" subscribes over UDP.
#pragma once

#include <cstdint>

#include "planar_vo/planar_vo.h"

namespace dbglink {

constexpr int kMaxFeatures = 128;
constexpr int kMaxImage = 160 * 120;

struct Snapshot {
    uint32_t frame = 0, timeMs = 0;
    pvo::Result r;
    bool attValid = false, distValid = false;
    uint32_t voUs = 0;
    uint16_t w = 0, h = 0;
    int nFeat = 0;
    pvo::DebugFeature feats[kMaxFeatures];
    uint8_t img[kMaxImage];
};

/** Installs the USB driver and starts the sender task (core 0). Call after Wi-Fi is up. */
void start(bool udp);

/** Snapshot to fill, or nullptr while the previous one is still being sent. */
Snapshot* acquire();
/** Hands the filled snapshot to the sender. */
void commit();

/** True once after the viewer asked for a VO reset. */
bool takeResetRequest();

}  // namespace dbglink
