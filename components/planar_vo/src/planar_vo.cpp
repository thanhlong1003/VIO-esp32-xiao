#include "planar_vo/planar_vo.h"

#include <algorithm>
#include <cmath>

namespace pvo {

namespace {

// 4x4 patch offsets (pixels at the patch's own pyramid level), symmetric around the centre.
constexpr float kOff[4] = {-1.5f, -0.5f, 0.5f, 1.5f};
// Bilinear sample at +-1 px for the gradient plus the patch half-size (with an affine warp).
constexpr float kBorder = 4.f;

inline float toLevel(float x0, float scale) { return (x0 + 0.5f) * scale - 0.5f; }

/** Solves the NxN system H d = -b (Gaussian elimination, partial pivoting). */
template <int N>
bool solveN(const float h[N][N], const float b[N], float d[N]) {
    float a[N][N + 1];
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < N; ++j) a[i][j] = h[i][j];
        a[i][N] = -b[i];
    }
    for (int c = 0; c < N; ++c) {
        int p = c;
        for (int r = c + 1; r < N; ++r)
            if (std::fabs(a[r][c]) > std::fabs(a[p][c])) p = r;
        if (std::fabs(a[p][c]) < 1e-12f) return false;
        if (p != c)
            for (int j = 0; j <= N; ++j) std::swap(a[p][j], a[c][j]);
        for (int r = c + 1; r < N; ++r) {
            const float f = a[r][c] / a[c][c];
            for (int j = c; j <= N; ++j) a[r][j] -= f * a[c][j];
        }
    }
    for (int i = N - 1; i >= 0; --i) {
        float s = a[i][N];
        for (int j = i + 1; j < N; ++j) s -= a[i][j] * d[j];
        d[i] = s / a[i][i];
    }
    return true;
}

/** Shi-Tomasi score: smallest eigenvalue of the 3x3-window structure tensor (per pixel). */
float cornerScore(const Image& im, int x, int y) {
    float sxx = 0, syy = 0, sxy = 0;
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            const float gx = 0.5f * (im.at(x + dx + 1, y + dy) - im.at(x + dx - 1, y + dy));
            const float gy = 0.5f * (im.at(x + dx, y + dy + 1) - im.at(x + dx, y + dy - 1));
            sxx += gx * gx;
            syy += gy * gy;
            sxy += gx * gy;
        }
    }
    const float m = 0.5f * (sxx + syy);
    const float d = std::sqrt(0.25f * (sxx - syy) * (sxx - syy) + sxy * sxy);
    return (m - d) / 9.f;
}

}  // namespace

PlanarVo::PlanarVo(const CameraModel& camera, const Config& config) : cam_(camera), cfg_(config) {
    cfg_.pyramidLevels = std::max(1, std::min(cfg_.pyramidLevels, kMaxLevels));
    cfg_.mapKeyframes = std::max(1, cfg_.mapKeyframes);
    map_.reserve(static_cast<size_t>(cfg_.mapKeyframes));
    reset(cfg_.initialHeightM);
}

void PlanarVo::reset(float heightM) {
    map_.clear();
    cur_ = -1;
    st_ = State();
    h_ = heightM > 0 ? heightM : cfg_.initialHeightM;
    vx_ = vy_ = 0;
    failures_ = 0;
    yawNed0Set_ = false;
    yawNed0_ = 0;
}

bool PlanarVo::projectWorld(const Mat3& rCw, Vec3 c, Vec3 p, float& u, float& v) const {
    return cam_.project(mul(rCw, p - c), u, v);
}

Result PlanarVo::process(const uint8_t* gray, int stride, float heightM, const Attitude& att) {
    pyr_.build(gray, cam_.width, cam_.height, stride, cfg_.pyramidLevels);
    if (heightM > 0) h_ = heightM;
    if (att.valid && !yawNed0Set_) {
        yawNed0_ = att.yawRad;
        yawNed0Set_ = true;
    }
    Frame f;
    const float tilt = deg2rad(cfg_.cameraTiltDeg);
    // Camera-to-world rotation without heading; full rotation = rotZ(psi) * r0.
    const float rot = deg2rad(cfg_.cameraRotationDeg);
    f.r0 = att.valid ? cameraToWorld(att.rollRad, att.pitchRad, 0, tilt, rot) : cameraToWorld(0, 0, 0, tilt, rot);
    f.fc = att.valid && yawNed0Set_;
    f.fcHeading = f.fc ? fcHeading(att) : 0;

    Result res;
    if (cur_ < 0) {
        if (f.fc) st_.psi = f.fcHeading;
        const int n = createKeyframe(f);
        res.ok = n >= cfg_.minPatches;
        if (!res.ok) map_.clear(), cur_ = -1;  // too little texture: try again next frame
        res.newKeyframe = true;
        res.patches = n;
    } else {
        const State prev = st_;
        State pred = st_;
        pred.x += vx_;
        pred.y += vy_;
        if (hasPrior(map_[cur_], f)) pred.psi = psiPrior(map_[cur_], f);

        AlignStats stats;
        State s = pred;
        bool ok = track(map_[cur_], s, f, stats) && plausible(s, pred);
        if (!ok) {
            s = pred;
            ok = recover(map_[cur_], s, f, stats) && plausible(s, pred);
            res.recovered = ok;
        }
        if (!ok) {
            // The current keyframe is out of reach: an older keyframe may still see this place.
            const int j = findMapKeyframe(pred, f, cur_);
            if (j >= 0) {
                s = pred;
                if (hasPrior(map_[j], f)) s.psi = psiPrior(map_[j], f);
                ok = track(map_[j], s, f, stats) || recover(map_[j], (s = pred), f, stats);
                ok = ok && plausible(s, pred);
                if (ok) {
                    cur_ = j;
                    res.mapHit = res.recovered = true;
                }
            }
        }

        res.patches = stats.patches;
        res.meanAbsResidual = stats.meanAbsResidual;
        if (ok) {
            st_ = s;
            st_.psi = wrapPi(st_.psi);
            vx_ = 0.5f * vx_ + 0.5f * (st_.x - prev.x);
            vy_ = 0.5f * vy_ + 0.5f * (st_.y - prev.y);
            failures_ = 0;
            const Keyframe& kf = map_[cur_];
            const float moved = std::hypot(st_.x - kf.x, st_.y - kf.y) / std::max(kf.h, 0.05f);
            if (stats.patches < cfg_.keyframeVisibleRatio * kf.patches.size() || moved > cfg_.keyframeMaxTranslationRatio ||
                std::fabs(wrapPi(st_.psi - kf.psi)) > deg2rad(cfg_.keyframeMaxYawDeg)) {
                // Prefer an existing map keyframe over chaining a new one.
                const int j = findMapKeyframe(st_, f, cur_);
                State s2 = st_;
                AlignStats st2;
                if (j >= 0) {
                    if (hasPrior(map_[j], f)) s2.psi = psiPrior(map_[j], f);
                }
                if (j >= 0 && track(map_[j], s2, f, st2) && plausible(s2, st_)) {
                    cur_ = j;
                    st_ = s2;
                    st_.psi = wrapPi(st_.psi);
                    res.mapHit = true;
                } else {
                    createKeyframe(f);
                    res.newKeyframe = true;
                }
            }
        } else {
            // Unmeasured frame: dead-reckon on the decaying velocity, follow the FC heading, and
            // restart from a new keyframe if this keeps failing.
            st_.x += vx_;
            st_.y += vy_;
            vx_ *= 0.6f;
            vy_ *= 0.6f;
            if (hasPrior(map_[cur_], f)) st_.psi = psiPrior(map_[cur_], f);
            if (++failures_ >= cfg_.maxFailuresBeforeNewKeyframe) {
                createKeyframe(f);
                res.newKeyframe = true;
                ++resetCounter_;
                failures_ = 0;
                vx_ = vy_ = 0;
            }
        }
        res.ok = ok;
    }
    res.xM = st_.x;
    res.yM = st_.y;
    res.heightM = h_;
    res.yawRad = st_.psi;
    res.resetCounter = resetCounter_;
    res.mapSize = static_cast<int>(map_.size());
    return res;
}

bool PlanarVo::track(Keyframe& kf, State& s, const Frame& f, AlignStats& stats) {
    const bool prior = hasPrior(kf, f);
    const float psiFc = prior ? psiPrior(kf, f) : s.psi;
    const State start = s;
    bool ok = align(kf, s, f, false, prior && cfg_.yawPriorRelWeight > 0, psiFc, stats);
    if (ok && prior && std::fabs(wrapPi(s.psi - psiFc)) > deg2rad(cfg_.maxYawDisagreementDeg)) {
        s = start;
        s.psi = psiFc;
        ok = align(kf, s, f, true, false, psiFc, stats);
    }
    return ok && stats.patches >= cfg_.minPatches && stats.meanAbsResidual <= cfg_.maxMeanAbsResidual;
}

bool PlanarVo::recover(Keyframe& kf, State& s, const Frame& f, AlignStats& stats) {
    const bool prior = hasPrior(kf, f);
    const float r = cfg_.recoverySearchRatio * h_;
    const float yawSteps[3] = {0.f, deg2rad(8.f), -deg2rad(8.f)};
    const int nYaw = prior ? 1 : 3;
    const int coarse = pyr_.levels - 1;
    State best = s;
    float bestCost = 1e30f;
    int bestPatches = 0;
    for (int iy = 0; iy < nYaw; ++iy) {
        for (int gy = -1; gy <= 1; ++gy) {
            for (int gx = -1; gx <= 1; ++gx) {
                State h = s;
                h.x += gx * r;
                h.y += gy * r;
                h.psi += yawSteps[iy];
                AlignStats st;
                if (!align(kf, h, f, prior, false, h.psi, st, coarse, 6)) continue;
                // Mean cost favours hypotheses that see few patches; require a fair share of them.
                if (st.patches < cfg_.minPatches / 2 || st.patches * 2 < bestPatches) continue;
                if (st.meanCost < bestCost) {
                    bestCost = st.meanCost;
                    best = h;
                    bestPatches = std::max(bestPatches, st.patches);
                }
            }
        }
    }
    if (bestCost >= 1e30f) return false;
    s = best;
    return track(kf, s, f, stats) && stats.meanAbsResidual <= cfg_.recoveryResidualFrac * cfg_.maxMeanAbsResidual;
}

int PlanarVo::findMapKeyframe(const State& s, const Frame& f, int exclude) const {
    const Mat3 rCw = transpose(mul(rotZ(s.psi), f.r0));
    const Vec3 c{s.x, s.y, h_};
    const float m = kBorder * 4;  // must fit at the coarse levels too
    int best = -1, bestVisible = 0;
    for (int k = 0; k < static_cast<int>(map_.size()); ++k) {
        if (k == exclude) continue;
        const Keyframe& kf = map_[k];
        if (std::hypot(kf.x - s.x, kf.y - s.y) > 0.8f * std::max(kf.h, h_)) continue;
        int visible = 0;
        for (const Patch& p : kf.patches) {
            float u, v;
            if (projectWorld(rCw, c, p.p, u, v) && u > m && v > m && u < cam_.width - 1 - m && v < cam_.height - 1 - m)
                ++visible;
        }
        if (visible >= cfg_.minPatches && visible >= cfg_.keyframeVisibleRatio * kf.patches.size() && visible > bestVisible) {
            bestVisible = visible;
            best = k;
        }
    }
    return best;
}

int PlanarVo::createKeyframe(const Frame& f) {
    const Image& im = pyr_.img[0];
    const int w = im.w, h = im.h;
    const Mat3 rWc = mul(rotZ(st_.psi), f.r0);
    const Vec3 c{st_.x, st_.y, h_};

    // Slot: append, or evict the oldest keyframe except the first (start point).
    int slot;
    if (static_cast<int>(map_.size()) < cfg_.mapKeyframes) {
        map_.emplace_back();
        slot = static_cast<int>(map_.size()) - 1;
    } else {
        slot = map_.size() > 1 ? 1 : 0;
        for (int k = 1; k < static_cast<int>(map_.size()); ++k)
            if (map_[k].stamp < map_[slot].stamp) slot = k;
    }
    Keyframe& kf = map_[slot];
    kf.patches.clear();
    kf.x = st_.x;
    kf.y = st_.y;
    kf.psi = st_.psi;
    kf.h = h_;
    kf.fcValid = f.fc;
    kf.fcHeading = f.fcHeading;
    kf.stamp = ++stamp_;
    cur_ = slot;

    const int top = static_cast<int>(cfg_.floorRoiTopFrac * h);
    const int margin = static_cast<int>(kBorder) + 1;
    for (int gr = 0; gr < cfg_.gridRows; ++gr) {
        for (int gc = 0; gc < cfg_.gridCols; ++gc) {
            const int x0 = std::max(margin, gc * w / cfg_.gridCols), x1 = std::min(w - margin, (gc + 1) * w / cfg_.gridCols);
            const int y0 = std::max({margin, top, gr * h / cfg_.gridRows}), y1 = std::min(h - margin, (gr + 1) * h / cfg_.gridRows);
            float best = cfg_.minCornerScore;
            int bx = -1, by = -1;
            for (int y = y0; y < y1; ++y)
                for (int x = x0; x < x1; ++x) {
                    const float s = cornerScore(im, x, y);
                    if (s > best) {
                        best = s;
                        bx = x;
                        by = y;
                    }
                }
            if (bx < 0) continue;

            // Floor points of the corner and its +u / +v neighbours (for the affine patch warp).
            Vec3 pts[3];
            bool good = true;
            const float du[3] = {0, 1, 0}, dv[3] = {0, 0, 1};
            for (int k = 0; k < 3 && good; ++k) {
                float nx, ny;
                if (!cam_.unproject(bx + du[k], by + dv[k], nx, ny)) {
                    good = false;
                    break;
                }
                const Vec3 ray = mul(rWc, Vec3{nx, ny, 1.f});
                if (ray.z > -1e-3f) {
                    good = false;
                    break;
                }
                const float lambda = -h_ / ray.z;
                pts[k] = c + lambda * ray;
                if (k == 0 && std::hypot(pts[0].x - c.x, pts[0].y - c.y) > cfg_.maxFloorRangeRatio * h_) good = false;
            }
            if (!good) continue;

            Patch p;
            p.p = pts[0];
            p.pdx = pts[1];
            p.pdy = pts[2];
            p.u0 = static_cast<float>(bx);
            p.v0 = static_cast<float>(by);
            for (int l = 0; l < pyr_.levels; ++l) {
                const Image& li = pyr_.img[l];
                const float scale = 1.f / static_cast<float>(1 << l);
                const float cu = toLevel(p.u0, scale), cv = toLevel(p.v0, scale);
                if (cu < kBorder || cv < kBorder || cu > li.w - 1 - kBorder || cv > li.h - 1 - kBorder) continue;
                for (int j = 0; j < 4; ++j)
                    for (int i = 0; i < 4; ++i) p.ref[l][j * 4 + i] = static_cast<uint8_t>(li.sample(cu + kOff[i], cv + kOff[j]) + 0.5f);
                p.levelMask |= static_cast<uint8_t>(1u << l);
            }
            p.dbg.u = p.u0;
            p.dbg.v = p.v0;
            p.dbg.state = DebugFeature::New;
            if (p.levelMask & 1u) kf.patches.push_back(p);
        }
    }
    return static_cast<int>(kf.patches.size());
}

bool PlanarVo::align(Keyframe& kf, State& s, const Frame& f, bool lockYaw, bool usePrior, float psiPrior, AlignStats& out,
                     int lastLevel, int maxIterations) {
    constexpr int N = 5;  // x, y, psi, gain, bias
    const Mat3& r0 = f.r0;
    out = AlignStats();
    const int iters = maxIterations > 0 ? maxIterations : cfg_.maxIterationsPerLevel;
    const bool analytic = !cam_.fisheye && !cfg_.numericJacobian;
    const float epsT = 1e-3f, epsR = 1e-3f;
    if (lastLevel == 0)
        for (Patch& p : kf.patches) p.dbg.state = DebugFeature::Lost;
    bool any = false;
    for (int l = pyr_.levels - 1; l >= lastLevel; --l) {
        const Image& im = pyr_.img[l];
        const float scale = 1.f / static_cast<float>(1 << l);
        const uint8_t bit = static_cast<uint8_t>(1u << l);
        State prev = s;
        float prevCost = 1e30f;
        for (int iter = 0; iter < iters; ++iter) {
            const Mat3 rCw = transpose(mul(rotZ(s.psi), r0));
            const Vec3 c{s.x, s.y, h_};
            const Mat3 rCwP = transpose(mul(rotZ(s.psi + epsR), r0));
            const Mat3 rCwM = transpose(mul(rotZ(s.psi - epsR), r0));
            const float gainF = 1.f + s.gain;

            float H[N][N] = {};
            float b[N] = {};
            float cost = 0, absSum = 0;
            int pixels = 0, used = 0;
            for (Patch& p : kf.patches) {
                if (!(p.levelMask & bit)) continue;
                const Vec3 d = p.p - c;
                const Vec3 pc = mul(rCw, d);
                float u, v;
                if (!cam_.project(pc, u, v)) continue;
                if (iter == 0) {
                    float ux, vx, uy, vy;
                    if (!projectWorld(rCw, c, p.pdx, ux, vx) || !projectWorld(rCw, c, p.pdy, uy, vy)) continue;
                    p.a[0] = ux - u;
                    p.a[1] = uy - u;
                    p.a[2] = vx - v;
                    p.a[3] = vy - v;
                }
                // d(pixel)/d(x, y, psi).
                float J[2][3];
                if (analytic) {
                    // pc = Rcw (P - C): dpc/dx = -Rcw e_x, dpc/dy = -Rcw e_y, dpc/dpsi = Rcw (d.y, -d.x, 0).
                    const float iz = 1.f / pc.z;
                    const float du[3] = {cam_.fx * iz, 0, -cam_.fx * pc.x * iz * iz};
                    const float dv[3] = {0, cam_.fy * iz, -cam_.fy * pc.y * iz * iz};
                    const float* m = rCw.m;
                    const Vec3 dpx{-m[0], -m[3], -m[6]};
                    const Vec3 dpy{-m[1], -m[4], -m[7]};
                    const Vec3 dps = mul(rCw, Vec3{d.y, -d.x, 0});
                    const Vec3 cols[3] = {dpx, dpy, dps};
                    for (int k = 0; k < 3; ++k) {
                        J[0][k] = du[0] * cols[k].x + du[1] * cols[k].y + du[2] * cols[k].z;
                        J[1][k] = dv[0] * cols[k].x + dv[1] * cols[k].y + dv[2] * cols[k].z;
                    }
                } else {
                    float up, vp, um, vm;
                    const Vec3 dxp{s.x + epsT, s.y, h_}, dxm{s.x - epsT, s.y, h_};
                    const Vec3 dyp{s.x, s.y + epsT, h_}, dym{s.x, s.y - epsT, h_};
                    if (!projectWorld(rCw, dxp, p.p, up, vp) || !projectWorld(rCw, dxm, p.p, um, vm)) continue;
                    J[0][0] = (up - um) / (2 * epsT);
                    J[1][0] = (vp - vm) / (2 * epsT);
                    if (!projectWorld(rCw, dyp, p.p, up, vp) || !projectWorld(rCw, dym, p.p, um, vm)) continue;
                    J[0][1] = (up - um) / (2 * epsT);
                    J[1][1] = (vp - vm) / (2 * epsT);
                    if (!projectWorld(rCwP, c, p.p, up, vp) || !projectWorld(rCwM, c, p.p, um, vm)) continue;
                    J[0][2] = (up - um) / (2 * epsR);
                    J[1][2] = (vp - vm) / (2 * epsR);
                }
                const float cu = toLevel(u, scale), cv = toLevel(v, scale);
                if (l == 0) {
                    p.dbg.u = u;
                    p.dbg.v = v;
                    p.dbg.state = DebugFeature::Rejected;
                }
                const float reach = kBorder - 1.f;  // max |A * offset| we accept
                if (cu < reach + 1 || cv < reach + 1 || cu > im.w - 2 - reach || cv > im.h - 2 - reach) continue;
                int patchPixels = 0;
                for (int j = 0; j < 4; ++j) {
                    for (int i = 0; i < 4; ++i) {
                        const float px = cu + p.a[0] * kOff[i] + p.a[1] * kOff[j];
                        const float py = cv + p.a[2] * kOff[i] + p.a[3] * kOff[j];
                        if (px < 1 || py < 1 || px > im.w - 3 || py > im.h - 3) continue;
                        const float ic = im.sample(px, py);
                        const float gx = 0.5f * gainF * (im.sample(px + 1, py) - im.sample(px - 1, py));
                        const float gy = 0.5f * gainF * (im.sample(px, py + 1) - im.sample(px, py - 1));
                        const float r = gainF * ic + s.bias - p.ref[l][j * 4 + i];
                        const float ar = std::fabs(r);
                        const float wgt = ar <= cfg_.huberK ? 1.f : cfg_.huberK / ar;
                        float jr[N];
                        for (int k = 0; k < 3; ++k) jr[k] = scale * (gx * J[0][k] + gy * J[1][k]);
                        jr[3] = cfg_.estimateGain ? ic : 0.f;
                        jr[4] = 1.f;
                        for (int a = 0; a < N; ++a) {
                            b[a] += wgt * jr[a] * r;
                            for (int bb = a; bb < N; ++bb) H[a][bb] += wgt * jr[a] * jr[bb];
                        }
                        cost += ar <= cfg_.huberK ? 0.5f * r * r : cfg_.huberK * (ar - 0.5f * cfg_.huberK);
                        absSum += ar;
                        ++pixels;
                        ++patchPixels;
                    }
                }
                if (patchPixels > 0) ++used;
                if (l == 0 && patchPixels > 0) p.dbg.state = DebugFeature::Tracked;
            }
            if (pixels < 4 * 6) return false;
            for (int a = 0; a < N; ++a)
                for (int bb = 0; bb < a; ++bb) H[a][bb] = H[bb][a];

            const float meanCost = cost / pixels;
            if (meanCost > prevCost) {
                s = prev;  // the last step made things worse: keep the previous estimate
                break;
            }
            prev = s;
            prevCost = meanCost;
            any = true;
            if (l == lastLevel) {
                out.patches = used;
                out.pixels = pixels;
                out.meanAbsResidual = absSum / pixels;
                out.meanCost = meanCost;
            }

            if (lockYaw) {
                for (int k = 0; k < N; ++k) H[2][k] = H[k][2] = 0;
                H[2][2] = 1;
                b[2] = 0;
            } else if (usePrior) {
                const float wp = cfg_.yawPriorRelWeight * H[2][2];
                H[2][2] += wp;
                b[2] += wp * wrapPi(s.psi - psiPrior);
            }
            auto lock = [&](int i) {
                for (int k = 0; k < N; ++k) H[i][k] = H[k][i] = 0;
                H[i][i] = 1;
                b[i] = 0;
            };
            if (!cfg_.estimateGain) lock(3);
            for (int k = 0; k < N; ++k) H[k][k] *= 1.0001f;  // tiny LM damping
            float d[N];
            if (!solveN<N>(H, b, d)) return false;
            s.x += d[0];
            s.y += d[1];
            s.psi += d[2];
            s.gain = std::max(-0.5f, std::min(0.5f, s.gain + d[3]));
            s.bias += d[4];
            if (std::fabs(d[0]) < 1e-4f && std::fabs(d[1]) < 1e-4f && std::fabs(d[2]) < 1e-4f) break;
        }
    }
    return any && out.pixels > 0;
}

int PlanarVo::debugFeatures(DebugFeature* out, int max) const {
    if (cur_ < 0) return 0;
    int n = 0;
    for (const Patch& p : map_[cur_].patches) {
        if (n >= max) break;
        out[n++] = p.dbg;
    }
    return n;
}

}  // namespace pvo
