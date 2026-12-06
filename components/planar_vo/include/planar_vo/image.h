// 8-bit grayscale images and a 2x2 box image pyramid.
#pragma once

#include <cstdint>
#include <vector>

namespace pvo {

struct Image {
    int w = 0, h = 0;
    std::vector<uint8_t> px;

    void resize(int width, int height) {
        w = width;
        h = height;
        px.resize(static_cast<size_t>(width) * height);
    }
    uint8_t at(int x, int y) const { return px[static_cast<size_t>(y) * w + x]; }

    /** Bilinear sample; caller keeps (x, y) inside [0, w-1) x [0, h-1). */
    float sample(float x, float y) const {
        const int x0 = static_cast<int>(x), y0 = static_cast<int>(y);
        const float ax = x - x0, ay = y - y0;
        const uint8_t* p = &px[static_cast<size_t>(y0) * w + x0];
        const float top = p[0] + ax * (p[1] - p[0]);
        const float bot = p[w] + ax * (p[w + 1] - p[w]);
        return top + ay * (bot - top);
    }
};

/** dst = 2x2 box average of src (odd last row/column dropped). Pixel centres: x_dst = (x_src + 0.5)/2 - 0.5. */
void downsample2x(const uint8_t* src, int w, int h, int stride, Image& dst);

constexpr int kMaxLevels = 4;

struct Pyramid {
    int levels = 0;
    Image img[kMaxLevels];
    /** Level 0 is a copy of the input (must be the camera model's size). */
    void build(const uint8_t* gray, int w, int h, int stride, int nLevels);
};

}  // namespace pvo
