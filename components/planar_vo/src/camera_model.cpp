#include "planar_vo/camera_model.h"

#include <cmath>

namespace pvo {

namespace {
constexpr float kMaxTheta = 85.f * kPi / 180.f;
}

bool CameraModel::unproject(float u, float v, float& nx, float& ny) const {
    const float mx = (u - cx) / fx, my = (v - cy) / fy;
    if (!fisheye) {
        nx = mx;
        ny = my;
        return true;
    }
    const float thetaD = std::sqrt(mx * mx + my * my);
    if (thetaD < 1e-9f) {
        nx = ny = 0;
        return true;
    }
    float theta = thetaD;  // Newton on thetaD(theta)
    for (int i = 0; i < 10; ++i) {
        const float t2 = theta * theta;
        const float f = theta * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))) - thetaD;
        const float df = 1 + t2 * (3 * k[0] + t2 * (5 * k[1] + t2 * (7 * k[2] + t2 * 9 * k[3])));
        if (std::fabs(df) < 1e-9f) return false;
        const float step = f / df;
        theta -= step;
        if (std::fabs(step) < 1e-7f) break;
    }
    if (theta <= 0 || theta >= kMaxTheta) return false;
    const float s = std::tan(theta) / thetaD;
    nx = mx * s;
    ny = my * s;
    return true;
}

bool CameraModel::project(Vec3 pc, float& u, float& v) const {
    if (!fisheye) {
        if (pc.z < 1e-4f) return false;
        u = fx * pc.x / pc.z + cx;
        v = fy * pc.y / pc.z + cy;
        return true;
    }
    const float r = std::sqrt(pc.x * pc.x + pc.y * pc.y);
    const float theta = std::atan2(r, pc.z);
    if (theta >= kMaxTheta) return false;
    if (r < 1e-9f) {
        u = cx;
        v = cy;
        return true;
    }
    const float t2 = theta * theta;
    const float d = theta * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3])))) / r;
    u = fx * pc.x * d + cx;
    v = fy * pc.y * d + cy;
    return true;
}

CameraModel CameraModel::fromFov(int width, int height, float fovDeg, bool fovIsDiagonal, bool fisheye) {
    CameraModel c;
    c.width = width;
    c.height = height;
    c.fisheye = fisheye;
    const float halfExtent = fovIsDiagonal ? std::sqrt(float(width * width + height * height)) / 2 : width / 2.f;
    const float half = deg2rad(fovDeg / 2);
    const float f = fisheye ? halfExtent / half : halfExtent / std::tan(half);
    c.fx = c.fy = f;
    c.cx = (width - 1) / 2.f;
    c.cy = (height - 1) / 2.f;
    return c;
}

CameraModel CameraModel::scaled(float s) const {
    CameraModel c = *this;
    c.width = static_cast<int>(width * s);
    c.height = static_cast<int>(height * s);
    c.fx = fx * s;
    c.fy = fy * s;
    c.cx = (cx + 0.5f) * s - 0.5f;
    c.cy = (cy + 0.5f) * s - 0.5f;
    return c;
}

}  // namespace pvo
