// Host-side synthetic benchmark for planar_vo (no ESP-IDF needed).
//
// Renders a procedurally textured floor seen by the XIAO camera, flies the turn-and-shoot mission
// (out 2 m, yaw 180 deg, back 2 m) with attitude wobble and sensor noise, feeds the frames through
// PlanarVo exactly like the firmware (QVGA capture -> 2x2 binning -> 160x120) and reports the
// error at home. Exit code != 0 when the home error is above the limit.
//
//   ./build_host.sh && ./build/synthetic_test [tiltDeg] [fovDiagDeg]
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "planar_vo/planar_vo.h"

using namespace pvo;

namespace {

// ------------------------------------------------------------------ floor texture (value noise)

uint32_t hash2(int x, int y, uint32_t seed) {
    uint32_t h = static_cast<uint32_t>(x) * 374761393u + static_cast<uint32_t>(y) * 668265263u + seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return h ^ (h >> 16);
}

float valueNoise(float x, float y, uint32_t seed) {
    const int xi = static_cast<int>(std::floor(x)), yi = static_cast<int>(std::floor(y));
    float fx = x - xi, fy = y - yi;
    fx = fx * fx * (3 - 2 * fx);
    fy = fy * fy * (3 - 2 * fy);
    auto v = [&](int a, int b) { return (hash2(a, b, seed) & 0xffff) / 65535.f; };
    const float top = v(xi, yi) + fx * (v(xi + 1, yi) - v(xi, yi));
    const float bot = v(xi, yi + 1) + fx * (v(xi + 1, yi + 1) - v(xi, yi + 1));
    return top + fy * (bot - top);
}

/** Floor brightness at world (x, y) metres: carpet-like multi-scale texture. */
float floorTexture(float x, float y) {
    float v = 0, amp = 0.5f, f = 3.f;
    for (int o = 0; o < 4; ++o) {
        v += amp * valueNoise(x * f, y * f, 17u + o);
        amp *= 0.55f;
        f *= 2.3f;
    }
    return 40.f + 180.f * std::min(1.f, std::max(0.f, v));
}

// ------------------------------------------------------------------ renderer

struct Pose {
    float x, y, z, heading;  // world FLU, mission heading CCW
    float roll, pitch;       // NED, radians
};

void render(const CameraModel& cam, float tiltRad, float rotRad, const Pose& p, float noise, std::mt19937& rng, std::vector<uint8_t>& out) {
    const Mat3 rWc = mul(rotZ(p.heading), cameraToWorld(p.roll, p.pitch, 0, tiltRad, rotRad));
    std::normal_distribution<float> n(0.f, noise);
    out.resize(static_cast<size_t>(cam.width) * cam.height);
    for (int v = 0; v < cam.height; ++v) {
        for (int u = 0; u < cam.width; ++u) {
            float acc = 0;
            // 2x2 supersampling against aliasing.
            for (int s = 0; s < 4; ++s) {
                const float su = u - 0.25f + 0.5f * (s & 1), sv = v - 0.25f + 0.5f * (s >> 1);
                float nx, ny;
                float val = 128.f;  // wall / sky
                if (cam.unproject(su, sv, nx, ny)) {
                    const Vec3 ray = mul(rWc, Vec3{nx, ny, 1.f});
                    if (ray.z < -1e-4f) {
                        const float l = -p.z / ray.z;
                        val = floorTexture(p.x + l * ray.x, p.y + l * ray.y);
                    }
                }
                acc += val;
            }
            const float g = acc / 4.f + n(rng);
            out[static_cast<size_t>(v) * cam.width + u] = static_cast<uint8_t>(std::min(255.f, std::max(0.f, g)));
        }
    }
}

// ------------------------------------------------------------------ mission trajectory

std::vector<Pose> missionTrajectory(float fps) {
    std::vector<Pose> traj;
    Pose p{0, 0, 1.0f, 0, 0, 0};
    const float dt = 1.f / fps;
    auto add = [&](int n) {
        for (int i = 0; i < n; ++i) traj.push_back(p);
    };
    add(static_cast<int>(fps));  // hover at 1 m
    // Climb to 2 m.
    for (float t = 0; t < 2.f; t += dt) { p.z += 0.5f * dt; traj.push_back(p); }
    // Fly out 2 m at 0.5 m/s, pitching nose-down a bit (accelerating drone).
    for (float t = 0; t < 4.f; t += dt) {
        p.x += 0.5f * dt * std::cos(p.heading);
        p.y += 0.5f * dt * std::sin(p.heading);
        p.pitch = deg2rad(-4.f) * std::sin(kPi * t / 4.f);
        traj.push_back(p);
    }
    p.pitch = 0;
    // Yaw 180 deg at 45 deg/s.
    for (float t = 0; t < 4.f; t += dt) { p.heading += deg2rad(45.f) * dt; traj.push_back(p); }
    add(static_cast<int>(fps));  // photo
    // Fly back (forward, now facing home).
    for (float t = 0; t < 4.f; t += dt) {
        p.x += 0.5f * dt * std::cos(p.heading);
        p.y += 0.5f * dt * std::sin(p.heading);
        p.pitch = deg2rad(-4.f) * std::sin(kPi * t / 4.f);
        traj.push_back(p);
    }
    p.pitch = 0;
    // Descend to 0.5 m.
    for (float t = 0; t < 3.f; t += dt) { p.z -= 0.5f * dt; traj.push_back(p); }
    // Add roll/pitch wobble (hover oscillation).
    for (size_t i = 0; i < traj.size(); ++i) {
        traj[i].roll += deg2rad(2.f) * std::sin(i * 0.31f);
        traj[i].pitch += deg2rad(1.5f) * std::sin(i * 0.23f + 1.f);
    }
    return traj;
}

/**
 * Hand-held bench test: 4 laps of a 0.6 m square at ~1 m (+-5 cm), 0.3 m/s, with hand tilt
 * (up to ~4 deg) and heading wiggle. Each lap ends at the start point.
 */
std::vector<Pose> squareTrajectory(float fps) {
    std::vector<Pose> traj;
    const float dt = 1.f / fps, side = 0.6f, speed = 0.3f;
    const float cx[5] = {0, side, side, 0, 0}, cy[5] = {0, 0, side, side, 0};
    float t = 0;
    for (int i = 0; i < static_cast<int>(fps); ++i, t += dt) traj.push_back({0, 0, 1.f, 0, 0, 0});
    for (int lap = 0; lap < 4; ++lap) {
        for (int k = 0; k < 4; ++k) {
            const int n = static_cast<int>(side / speed * fps);
            for (int i = 0; i < n; ++i, t += dt) {
                const float a = float(i + 1) / n;
                Pose p;
                p.x = cx[k] + a * (cx[k + 1] - cx[k]);
                p.y = cy[k] + a * (cy[k + 1] - cy[k]);
                traj.push_back(p);
            }
        }
    }
    // PVO_HAND=k scales hand tilt amplitude and speed (k=2: ~8 deg at twice the rate).
    const float hand = std::getenv("PVO_HAND") ? std::atof(std::getenv("PVO_HAND")) : 1.f;
    for (size_t i = 0; i < traj.size(); ++i) {
        const float tt = i / fps * hand;
        Pose& p = traj[i];
        p.z = 1.f + 0.05f * std::sin(0.7f * tt) + 0.02f * std::sin(2.3f * tt);
        p.heading = deg2rad(20.f) * std::sin(0.4f * tt);
        p.roll = hand * (deg2rad(3.f) * std::sin(1.1f * tt) + deg2rad(1.f) * std::sin(3.7f * tt));
        p.pitch = hand * (deg2rad(3.f) * std::sin(0.8f * tt + 1.f) + deg2rad(1.f) * std::sin(4.1f * tt));
    }
    return traj;
}

}  // namespace

int main(int argc, char** argv) {
    const float tiltDeg = argc > 1 ? std::atof(argv[1]) : 90.f;
    const float fovDiag = argc > 2 ? std::atof(argv[2]) : 66.f;
    // Optional: argv[3] = fc | nofc (no attitude, fixed 1 m height: the bench without an FC),
    //           argv[4] = mission | square (hand-held laps).
    const bool useFc = !(argc > 3 && std::string(argv[3]) == "nofc");
    const bool square = argc > 4 && std::string(argv[4]) == "square";
    float fps = 20.f;

    // The firmware captures QVGA and bins it 2x2 to 160x120.
    const CameraModel capture = CameraModel::fromFov(320, 240, fovDiag, true, false);
    const CameraModel voCam = capture.scaled(0.5f);
    Config cfg;
    cfg.cameraTiltDeg = tiltDeg;
    cfg.floorRoiTopFrac = tiltDeg < 70 ? 0.15f : 0.f;
    // Ablation knobs for experiments (environment variables).
    if (const char* e = std::getenv("PVO_MAP")) cfg.mapKeyframes = std::atoi(e);
    if (const char* e = std::getenv("PVO_RECOVERY")) cfg.recoverySearchRatio = std::atof(e);
    if (const char* e = std::getenv("PVO_GAIN")) cfg.estimateGain = std::atoi(e) != 0;
    if (const char* e = std::getenv("PVO_NUMERIC")) cfg.numericJacobian = std::atoi(e) != 0;
    if (const char* e = std::getenv("PVO_FPS")) fps = std::atof(e);
    // PVO_ROT=deg: camera turned about its optical axis on the drone (both the renderer and the VO).
    // PVO_ROT_TRUE=deg: what the renderer uses, if different (checks that a wrong setting is caught).
    const float rotDeg = std::getenv("PVO_ROT") ? std::atof(std::getenv("PVO_ROT")) : 0.f;
    const float rotTrueDeg = std::getenv("PVO_ROT_TRUE") ? std::atof(std::getenv("PVO_ROT_TRUE")) : rotDeg;
    cfg.cameraRotationDeg = rotDeg;
    if (rotDeg != 0.f) cfg.floorRoiTopFrac = 0.f;
    PlanarVo vo(voCam, cfg);

    std::mt19937 rng(42);
    std::normal_distribution<float> heightNoise(0.f, 0.01f), angNoise(0.f, deg2rad(0.3f));
    const auto traj = square ? squareTrajectory(fps) : missionTrajectory(fps);
    const float yawNed0 = deg2rad(30.f);  // arbitrary compass heading at start

    std::vector<uint8_t> frame;
    Image binned;
    int okFrames = 0, keyframes = 0;
    double totalMs = 0, maxMs = 0;
    float maxErr = 0;
    Result r;
    // PVO_DROP=n: every 2 s, n frames are lost (blur / USB hiccup): the VO sees a jump.
    const int drop = std::getenv("PVO_DROP") ? std::atoi(std::getenv("PVO_DROP")) : 0;
    int fed = 0;
    for (size_t i = 0; i < traj.size(); ++i) {
        const Pose& p = traj[i];
        if (drop > 0 && i > 40 && (i % 40) < static_cast<size_t>(drop)) continue;
        ++fed;
        render(capture, deg2rad(tiltDeg), deg2rad(rotTrueDeg), p, 3.f, rng, frame);
        downsample2x(frame.data(), capture.width, capture.height, capture.width, binned);

        Attitude att;
        att.valid = useFc;
        att.rollRad = p.roll + angNoise(rng);
        att.pitchRad = p.pitch + angNoise(rng);
        att.yawRad = wrapPi(yawNed0 - p.heading + angNoise(rng) + deg2rad(0.003f) * i);  // + slow gyro drift
        // Rangefinder along body down, attitude-compensated like the firmware.
        const float height = useFc ? p.z + heightNoise(rng) : -1.f;

        const auto t0 = std::chrono::steady_clock::now();
        r = vo.process(binned.px.data(), binned.w, height, att);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        totalMs += ms;
        maxMs = std::max(maxMs, ms);
        okFrames += r.ok;
        keyframes += r.newKeyframe;
        const float err = std::hypot(r.xM - p.x, r.yM - p.y);
        maxErr = std::max(maxErr, err);
        const bool lapEnd = square && i > 20 && (i - 20) % static_cast<size_t>(4 * 0.6f / 0.3f * fps) == 0;
        if (lapEnd) std::printf("  lap end: error %.3f m\n", err);
        if (!square && (i % 30 == 0 || i + 1 == traj.size())) {
            std::printf("f%4zu true(%5.2f,%5.2f,h%4.2f,%6.1f) est(%5.2f,%5.2f,%6.1f) err %.3f m patches %3d res %5.1f %s\n", i, p.x,
                        p.y, p.z, rad2deg(wrapPi(p.heading)), r.xM, r.yM, rad2deg(r.yawRad), err, r.patches, r.meanAbsResidual,
                        r.ok ? "" : "LOST");
        }
    }
    const Pose& last = traj.back();
    const float homeErr = std::hypot(r.xM - last.x, r.yM - last.y);
    std::printf("\n%s, %s: ", useFc ? "with FC" : "NO FC", square ? "hand-held square" : "mission");
    std::printf("tilt %.0f deg, FOV %.0f deg diag, %zu frames: tracked %.1f %%, keyframes %d\n", tiltDeg, fovDiag, traj.size(),
                100.0 * okFrames / fed, keyframes);
    std::printf("home error %.3f m (max along path %.3f m), yaw error %.2f deg\n", homeErr, maxErr,
                rad2deg(wrapPi(r.yawRad - last.heading)));
    std::printf("host time per frame: mean %.2f ms, max %.2f ms\n", totalMs / traj.size(), maxMs);
    // Pass: back home within 15 cm and never more than 30 cm off along the way.
    const bool pass = homeErr < 0.15f && maxErr < 0.30f;
    std::printf("%s\n", pass ? "PASS" : "FAIL");
    return pass ? 0 : 1;
}
