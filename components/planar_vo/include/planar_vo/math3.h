// Small float 3-vector / 3x3 matrix helpers (the ESP32-S3 FPU is single precision only).
#pragma once

#include <cmath>

namespace pvo {

struct Vec3 {
    float x = 0, y = 0, z = 0;
};

inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(float s, Vec3 a) { return {s * a.x, s * a.y, s * a.z}; }

/** Row-major 3x3 matrix. */
struct Mat3 {
    float m[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
};

inline Mat3 mul(const Mat3& a, const Mat3& b) {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.m[i * 3 + j] = a.m[i * 3] * b.m[j] + a.m[i * 3 + 1] * b.m[3 + j] + a.m[i * 3 + 2] * b.m[6 + j];
    return r;
}

inline Mat3 transpose(const Mat3& a) {
    Mat3 r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r.m[i * 3 + j] = a.m[j * 3 + i];
    return r;
}

inline Vec3 mul(const Mat3& a, Vec3 v) {
    return {a.m[0] * v.x + a.m[1] * v.y + a.m[2] * v.z,
            a.m[3] * v.x + a.m[4] * v.y + a.m[5] * v.z,
            a.m[6] * v.x + a.m[7] * v.y + a.m[8] * v.z};
}

/** Rotation about world +z (up) by `a` radians, counter-clockwise. */
inline Mat3 rotZ(float a) {
    const float c = std::cos(a), s = std::sin(a);
    Mat3 r;
    r.m[0] = c; r.m[1] = -s; r.m[2] = 0;
    r.m[3] = s; r.m[4] = c;  r.m[5] = 0;
    r.m[6] = 0; r.m[7] = 0;  r.m[8] = 1;
    return r;
}

constexpr float kPi = 3.14159265358979f;

inline float wrapPi(float a) {
    while (a > kPi) a -= 2 * kPi;
    while (a < -kPi) a += 2 * kPi;
    return a;
}

inline float deg2rad(float d) { return d * kPi / 180.f; }
inline float rad2deg(float r) { return r * 180.f / kPi; }

/**
 * Camera-to-world rotation (columns = camera x/y/z axes in world) for a camera rigidly mounted on
 * the drone, pitched down by `tiltRad` relative to the body, when the drone has MAVLink NED roll and
 * pitch and mission heading `headingRad` (CCW-positive). World: x forward (start heading), y left,
 * z up. Camera axes: OpenCV (x right, y down, z optical axis).
 *
 * `imageRotRad` turns the camera about its optical axis. At 0 the top of the image points to the
 * drone's front (for a down-looking camera) and image right is the drone's right. Looking down from
 * above, +90 deg = image top points to the drone's right, 180 = to its back, 270 = to its left.
 *
 * Property used by the optimiser: cameraToWorld(r, p, h, t, q) == rotZ(h) * cameraToWorld(r, p, 0, t, q).
 */
inline Mat3 cameraToWorld(float rollRad, float pitchRad, float headingRad, float tiltRad, float imageRotRad = 0.f) {
    const float cr = std::cos(rollRad), sr = std::sin(rollRad);
    const float cp = std::cos(pitchRad), sp = std::sin(pitchRad);
    const float y = -headingRad;  // NED yaw is CW-positive.
    const float cy = std::cos(y), sy = std::sin(y);
    Mat3 rWb;  // body FRD -> world FLU
    const float w[9] = {
        cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
        -(sy * cp), -(sy * sp * sr + cy * cr), -(sy * sp * cr - cy * sr),
        sp, -(cp * sr), -(cp * cr),
    };
    for (int i = 0; i < 9; ++i) rWb.m[i] = w[i];
    const float ct = std::cos(tiltRad), st = std::sin(tiltRad);
    Mat3 rBc;  // camera RDF -> body FRD
    const float b[9] = {0, -st, ct, 1, 0, 0, 0, ct, st};
    for (int i = 0; i < 9; ++i) rBc.m[i] = b[i];
    // Rotation about the camera's own z axis: new x = cos q x + sin q y, new y = -sin q x + cos q y.
    if (imageRotRad != 0.f) rBc = mul(rBc, rotZ(imageRotRad));
    return mul(rWb, rBc);
}

}  // namespace pvo
