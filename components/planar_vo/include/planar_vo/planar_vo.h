// Semi-direct planar visual odometry ("SVO on a floor") for microcontrollers.
//
// SVO's front end is sparse model-based image alignment: small patches around corners of a
// keyframe, whose 3D points are known, are re-projected into the new image and the camera pose is
// found by minimising the photometric error, coarse to fine on an image pyramid. Full SVO gets
// those 3D points from a probabilistic depth filter. A drone over a floor does not need one: the
// floor normal (gravity + camera mount tilt) and the distance to the floor (rangefinder) are known,
// so every keyframe pixel's 3D point is a ray/plane intersection. What is left fits an ESP32-S3:
//
//   * a small map of keyframes (re-used when the drone comes back, which removes drift), no
//     bundle adjustment;
//   * 3 unknowns per frame (x, y, heading) + exposure gain and offset; roll/pitch come from the
//     FC, height from the rangefinder (without attitude, tilting the camera reads as motion: a
//     narrow down-looking camera cannot tell tilt from sideways motion);
//   * when tracking fails, a coarse search around the prediction, then the other map keyframes;
//   * float only, ~100 patches of 4x4 pixels, 160x120 input, a few ms per frame.
//
// World frame: origin at the start position on the floor, x forward along the starting heading,
// y left, z up. Single-threaded, no heap allocation after the first keyframe.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "planar_vo/camera_model.h"
#include "planar_vo/image.h"
#include "planar_vo/math3.h"

namespace pvo {

/** Flight-controller attitude (MAVLink ATTITUDE, NED, radians). */
struct Attitude {
    bool valid = false;
    float rollRad = 0;   // positive = right wing down
    float pitchRad = 0;  // positive = nose up
    float yawRad = 0;    // NED, clockwise-positive
};

struct Config {
    /** Camera pitch below the body's horizontal, degrees. 90 = looking straight down. */
    float cameraTiltDeg = 90.f;
    /**
     * Camera turned about its optical axis, degrees. 0 = image top towards the drone's front (for a
     * down-looking camera); seen from above, 90 = top towards the right, 180 = back, 270 = left.
     */
    float cameraRotationDeg = 0.f;
    /** Height used until a rangefinder value is supplied, metres. */
    float initialHeightM = 1.0f;
    int pyramidLevels = 3;

    // Keyframe features (SVO-style: best corner per grid cell).
    int gridCols = 10;
    int gridRows = 8;
    /** Minimum Shi-Tomasi score (smallest structure-tensor eigenvalue over a 3x3 window). */
    float minCornerScore = 3.f;
    /** Ignore the top of the image when detecting (walls / horizon), fraction of the height. */
    float floorRoiTopFrac = 0.f;
    /** Only use floor within this many camera heights horizontally (far floor is tiny and noisy). */
    float maxFloorRangeRatio = 3.f;

    // Alignment.
    int maxIterationsPerLevel = 12;
    float huberK = 10.f;
    /** Strength of the FC yaw prior relative to the image's own yaw information (0 = VO only). */
    float yawPriorRelWeight = 3.f;
    /** If VO yaw and FC yaw disagree by more than this, trust the FC and re-align x/y only. */
    float maxYawDisagreementDeg = 8.f;

    // Quality gates.
    int minPatches = 20;
    float maxMeanAbsResidual = 18.f;
    /** Consecutive failed frames before the keyframe is replaced at the held pose. */
    int maxFailuresBeforeNewKeyframe = 3;

    // Keyframe replacement.
    float keyframeVisibleRatio = 0.6f;
    float keyframeMaxTranslationRatio = 0.35f;
    float keyframeMaxYawDeg = 20.f;

    // Drift control.
    /**
     * Keyframes kept in the map (the first one, at the start point, is never evicted). Before a new
     * keyframe is made, the map is searched for one that sees the current view; re-using it pulls
     * the pose back onto the old map instead of chaining a new keyframe onto a drifted one.
     */
    int mapKeyframes = 12;
    /**
     * When alignment fails, search around the prediction (+-this many camera heights, 3x3 grid, and
     * +-8 deg yaw without FC attitude) before giving up on the frame.
     */
    float recoverySearchRatio = 0.12f;
    /** A recovered pose must match this much better than the normal gate (fraction of maxMeanAbsResidual). */
    float recoveryResidualFrac = 0.7f;
    /**
     * Plausibility gate against the motion prediction: larger jumps in one frame are rejected as
     * false matches (repetitive floors, moving objects in view).
     */
    float maxJumpRatio = 0.25f;  // camera heights
    float maxJumpYawDeg = 12.f;
    /** Estimate an exposure gain as well as an offset (auto-exposure changes contrast too). */
    bool estimateGain = true;
    /** Use numeric Jacobians even for the pinhole model (slower; for testing). */
    bool numericJacobian = false;
};

/** A keyframe patch as last seen, for visualisation. */
struct DebugFeature {
    enum State : uint8_t { Lost = 0, Tracked = 1, Rejected = 2, New = 3 };
    float u = 0, v = 0;  // level-0 pixel in the current frame (keyframe pixel for New)
    State state = Lost;
};

struct Result {
    /** False when this frame could not be measured (the position was held). */
    bool ok = false;
    float xM = 0, yM = 0;
    float heightM = 0;
    /** Heading relative to the start, radians, CCW-positive (left turn). */
    float yawRad = 0;
    int patches = 0;
    float meanAbsResidual = 0;
    bool newKeyframe = false;
    /** Increments every time the pose jumps without being measured (MAVLink reset_counter). */
    uint8_t resetCounter = 0;
    /** This frame needed the recovery search / was matched against an older keyframe of the map. */
    bool recovered = false;
    bool mapHit = false;
    int mapSize = 0;
};

class PlanarVo {
public:
    explicit PlanarVo(const CameraModel& camera, const Config& config = Config());

    void reset(float heightM);
    void reset() { reset(cfg_.initialHeightM); }

    /**
     * @param gray     8-bit frame of the camera model's size.
     * @param stride   bytes per row.
     * @param heightM  attitude-compensated camera height above the floor, <= 0 when unknown.
     * @param att      FC attitude; without it roll = pitch = 0 is assumed (bench use only).
     */
    Result process(const uint8_t* gray, int stride, float heightM, const Attitude& att);

    const CameraModel& camera() const { return cam_; }
    const Config& config() const { return cfg_; }

    /**
     * Where the keyframe patches landed in the last frame (Tracked: used in the final alignment,
     * Rejected: projected but outside the image, Lost: not projectable, New: keyframe created on
     * this frame). Returns how many were written.
     */
    int debugFeatures(DebugFeature* out, int max) const;

    /** NED yaw (radians) the mission frame's +x axis had at the start; 0 without FC attitude. */
    float startYawNed() const { return yawNed0_; }

private:
    struct State {
        float x = 0, y = 0, psi = 0, gain = 0, bias = 0;
    };
    struct Patch {
        Vec3 p, pdx, pdy;      // floor points of the keyframe pixel and its +u / +v neighbours
        float u0 = 0, v0 = 0;  // keyframe pixel (level 0)
        float a[4] = {1, 0, 0, 1};  // keyframe->current affine (level independent)
        uint8_t levelMask = 0;
        DebugFeature dbg;
        uint8_t ref[kMaxLevels][16];
    };
    struct Keyframe {
        std::vector<Patch> patches;
        float x = 0, y = 0, psi = 0, h = 1;
        bool fcValid = false;
        float fcHeading = 0;
        uint32_t stamp = 0;
    };
    struct AlignStats {
        int patches = 0;
        int pixels = 0;
        float meanAbsResidual = 0;
        float meanCost = 0;
    };
    struct Frame {  // per-frame inputs shared by the helpers
        Mat3 r0;  // camera-to-world without heading: full rotation = rotZ(psi) * r0
        bool fc = false;
        float fcHeading = 0;
    };

    int createKeyframe(const Frame& f);
    bool align(Keyframe& kf, State& s, const Frame& f, bool lockYaw, bool usePrior, float psiPrior, AlignStats& out,
               int lastLevel = 0, int maxIterations = -1);
    /** align() + FC yaw gate + quality gate. */
    bool track(Keyframe& kf, State& s, const Frame& f, AlignStats& out);
    /** Coarse multi-hypothesis search around `s`, then track(). */
    bool recover(Keyframe& kf, State& s, const Frame& f, AlignStats& out);
    bool plausible(const State& s, const State& ref) const {
        return std::hypot(s.x - ref.x, s.y - ref.y) <= cfg_.maxJumpRatio * h_ &&
               std::fabs(wrapPi(s.psi - ref.psi)) <= deg2rad(cfg_.maxJumpYawDeg);
    }
    /** Map keyframe (not `exclude`) that sees most of the view from `s`, or -1. */
    int findMapKeyframe(const State& s, const Frame& f, int exclude) const;
    float psiPrior(const Keyframe& kf, const Frame& f) const {
        return wrapPi(kf.psi + wrapPi(f.fcHeading - kf.fcHeading));
    }
    bool hasPrior(const Keyframe& kf, const Frame& f) const { return f.fc && kf.fcValid; }
    bool projectWorld(const Mat3& rCw, Vec3 c, Vec3 p, float& u, float& v) const;
    float fcHeading(const Attitude& att) const { return wrapPi(-(att.yawRad - yawNed0_)); }

    CameraModel cam_;
    Config cfg_;
    Pyramid pyr_;
    std::vector<Keyframe> map_;
    int cur_ = -1;
    uint32_t stamp_ = 0;

    State st_;
    float h_ = 1.f;
    float vx_ = 0, vy_ = 0;
    int failures_ = 0;
    uint8_t resetCounter_ = 0;

    bool yawNed0Set_ = false;
    float yawNed0_ = 0;
};

}  // namespace pvo
