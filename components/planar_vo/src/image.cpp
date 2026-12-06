#include "planar_vo/image.h"

#include <cstring>

namespace pvo {

void downsample2x(const uint8_t* src, int w, int h, int stride, Image& dst) {
    const int dw = w / 2, dh = h / 2;
    dst.resize(dw, dh);
    for (int y = 0; y < dh; ++y) {
        const uint8_t* r0 = src + static_cast<size_t>(2 * y) * stride;
        const uint8_t* r1 = r0 + stride;
        uint8_t* out = &dst.px[static_cast<size_t>(y) * dw];
        for (int x = 0; x < dw; ++x) {
            out[x] = static_cast<uint8_t>((r0[2 * x] + r0[2 * x + 1] + r1[2 * x] + r1[2 * x + 1] + 2) >> 2);
        }
    }
}

void Pyramid::build(const uint8_t* gray, int w, int h, int stride, int nLevels) {
    levels = nLevels < 1 ? 1 : (nLevels > kMaxLevels ? kMaxLevels : nLevels);
    img[0].resize(w, h);
    for (int y = 0; y < h; ++y) std::memcpy(&img[0].px[static_cast<size_t>(y) * w], gray + static_cast<size_t>(y) * stride, w);
    for (int l = 1; l < levels; ++l) {
        const Image& s = img[l - 1];
        downsample2x(s.px.data(), s.w, s.h, s.w, img[l]);
    }
}

}  // namespace pvo
