// Pinhole / Kannala-Brandt fisheye camera model .
#pragma once

#include "planar_vo/math3.h"

namespace pvo {

struct CameraModel {
    int width = 160;
    int height = 120;
    float fx = 150, fy = 150, cx = 79.5f, cy = 59.5f;
    /** Kannala-Brandt (OpenCV cv::fisheye) model when true, pinhole otherwise. */
    bool fisheye = false;
    float k[4] = {0, 0, 0, 0};

    /** Pixel -> normalised ray (x/z, y/z). False if the ray is at or beyond ~85 deg off-axis. */
    bool unproject(float u, float v, float& nx, float& ny) const;

    /** Camera-frame point -> pixel. False when behind the camera / outside the model's range. */
    bool project(Vec3 pc, float& u, float& v) const;

    /** Uncalibrated model from a field of view (diagonal FOV when `fovIsDiagonal`). */
    static CameraModel fromFov(int width, int height, float fovDeg, bool fovIsDiagonal, bool fisheye);

    /** Same lens at an image scaled by `s` (e.g. 0.5 after 2x2 binning). */
    CameraModel scaled(float s) const;
};

}  // namespace pvo
