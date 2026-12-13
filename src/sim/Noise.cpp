#include "sim/Noise.h"

#include <cmath>
#include <numeric>

namespace vrc {

Noise::Noise(uint32_t seed) {
    std::array<uint8_t, 256> p{};
    std::iota(p.begin(), p.end(), 0);
    Rng rng(seed * 2654435761ull + 1);
    for (int i = 255; i > 0; --i) {
        int j = static_cast<int>(rng.next() % static_cast<uint64_t>(i + 1));
        std::swap(p[i], p[j]);
    }
    for (int i = 0; i < 512; ++i) perm_[i] = p[i & 255];
}

static inline double fade(double t) { return t * t * t * (t * (t * 6 - 15) + 10); }
static inline double lerpd(double a, double b, double t) { return a + t * (b - a); }
static inline double grad(int hash, double x, double y, double z) {
    int h = hash & 15;
    double u = h < 8 ? x : y;
    double v = h < 4 ? y : (h == 12 || h == 14 ? x : z);
    return ((h & 1) ? -u : u) + ((h & 2) ? -v : v);
}

double Noise::perlin(double x, double y, double z) const {
    double fx = std::floor(x), fy = std::floor(y), fz = std::floor(z);
    int X = static_cast<int>(fx) & 255;
    int Y = static_cast<int>(fy) & 255;
    int Z = static_cast<int>(fz) & 255;
    x -= fx;
    y -= fy;
    z -= fz;
    double u = fade(x), v = fade(y), w = fade(z);
    int A = perm_[X] + Y, AA = perm_[A] + Z, AB = perm_[A + 1] + Z;
    int B = perm_[X + 1] + Y, BA = perm_[B] + Z, BB = perm_[B + 1] + Z;
    double r = lerpd(
        lerpd(lerpd(grad(perm_[AA], x, y, z), grad(perm_[BA], x - 1, y, z), u),
              lerpd(grad(perm_[AB], x, y - 1, z), grad(perm_[BB], x - 1, y - 1, z), u), v),
        lerpd(lerpd(grad(perm_[AA + 1], x, y, z - 1), grad(perm_[BA + 1], x - 1, y, z - 1), u),
              lerpd(grad(perm_[AB + 1], x, y - 1, z - 1), grad(perm_[BB + 1], x - 1, y - 1, z - 1),
                    u),
              v),
        w);
    return r;
}

double Noise::fbm(double x, double y, int octaves, double lacunarity, double gain) const {
    return fbm(x, y, 0.37, octaves, lacunarity, gain);
}

double Noise::fbm(double x, double y, double z, int octaves, double lacunarity,
                  double gain) const {
    double sum = 0, amp = 1, norm = 0;
    for (int i = 0; i < octaves; ++i) {
        sum += amp * perlin(x, y, z);
        norm += amp;
        amp *= gain;
        x *= lacunarity;
        y *= lacunarity;
        z *= lacunarity;
    }
    return sum / norm;
}

}  // namespace vrc
