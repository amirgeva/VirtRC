#include "render/Textures.h"

#include "sim/Noise.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace vrc {

namespace {

// Periodic value noise with smooth (quintic) interpolation.
class PeriodicNoise {
public:
    PeriodicNoise(int period, uint64_t seed) : p_(period), v_(static_cast<size_t>(period * period)) {
        Rng rng(seed);
        for (auto& x : v_) x = static_cast<float>(rng.uniform());
    }
    float at(float x, float y) const {
        float fx = std::floor(x), fy = std::floor(y);
        int ix = static_cast<int>(fx), iy = static_cast<int>(fy);
        float tx = x - fx, ty = y - fy;
        tx = tx * tx * tx * (tx * (tx * 6 - 15) + 10);
        ty = ty * ty * ty * (ty * (ty * 6 - 15) + 10);
        auto g = [&](int a, int b) {
            a = ((a % p_) + p_) % p_;
            b = ((b % p_) + p_) % p_;
            return v_[static_cast<size_t>(b * p_ + a)];
        };
        float a = g(ix, iy) + (g(ix + 1, iy) - g(ix, iy)) * tx;
        float b = g(ix, iy + 1) + (g(ix + 1, iy + 1) - g(ix, iy + 1)) * tx;
        return a + (b - a) * ty;
    }

private:
    int p_;
    std::vector<float> v_;
};

}  // namespace

GLuint createNoiseTexture(int size) {
    const int baseFreq[4] = {4, 6, 8, 16};
    std::vector<float> ch[4];
    for (int c = 0; c < 4; ++c) {
        ch[c].resize(static_cast<size_t>(size * size));
        std::vector<PeriodicNoise> oct;
        for (int o = 0; o < 5; ++o) oct.emplace_back(baseFreq[c] << o, 1000 + c * 31 + o * 7);
        for (int y = 0; y < size; ++y)
            for (int x = 0; x < size; ++x) {
                float sum = 0, amp = 1, norm = 0;
                for (int o = 0; o < 5; ++o) {
                    float f = static_cast<float>(baseFreq[c] << o) / size;
                    sum += amp * oct[static_cast<size_t>(o)].at(x * f, y * f);
                    norm += amp;
                    amp *= 0.5f;
                }
                ch[c][static_cast<size_t>(y * size + x)] = sum / norm;
            }
        // stretch to the full 0..1 range
        auto mm = std::minmax_element(ch[c].begin(), ch[c].end());
        float lo = *mm.first, hi = *mm.second;
        for (auto& v : ch[c]) v = (v - lo) / std::max(hi - lo, 1e-6f);
    }
    std::vector<unsigned char> px(static_cast<size_t>(size * size * 4));
    for (size_t i = 0; i < static_cast<size_t>(size * size); ++i)
        for (int c = 0; c < 4; ++c) px[i * 4 + c] = static_cast<unsigned char>(std::lround(ch[c][i] * 255.0f));

    GLuint tex = 0;
    glGenTextures(1, &tex);
    glBindTexture(GL_TEXTURE_2D, tex);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, size, size, 0, GL_RGBA, GL_UNSIGNED_BYTE, px.data());
    glGenerateMipmap(GL_TEXTURE_2D);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    GLfloat maxAniso = 1.0f;
    glGetFloatv(GL_MAX_TEXTURE_MAX_ANISOTROPY, &maxAniso);
    if (glGetError() == GL_NO_ERROR && maxAniso > 1.0f)
        glTexParameterf(GL_TEXTURE_2D, GL_TEXTURE_MAX_ANISOTROPY, std::min(maxAniso, 8.0f));
    while (glGetError() != GL_NO_ERROR) {
    }
    return tex;
}

}  // namespace vrc
