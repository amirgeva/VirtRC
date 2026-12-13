// Deterministic gradient noise used for terrain shape and atmospheric turbulence.
#pragma once

#include <array>
#include <cstdint>

namespace vrc {

class Noise {
public:
    explicit Noise(uint32_t seed = 1337);

    // Improved Perlin noise, roughly in [-1, 1].
    double perlin(double x, double y, double z) const;
    double perlin(double x, double y) const { return perlin(x, y, 0.37); }

    // Fractional Brownian motion: sum of octaves, normalised to about [-1, 1].
    double fbm(double x, double y, int octaves, double lacunarity = 2.0, double gain = 0.5) const;
    double fbm(double x, double y, double z, int octaves, double lacunarity = 2.0,
               double gain = 0.5) const;

private:
    std::array<uint8_t, 512> perm_{};
};

// Small fast PRNG (xorshift-based) for reproducible scenery placement.
class Rng {
public:
    explicit Rng(uint64_t seed) : s_(seed ? seed : 0x9E3779B97F4A7C15ull) {}
    uint64_t next() {
        s_ ^= s_ >> 12;
        s_ ^= s_ << 25;
        s_ ^= s_ >> 27;
        return s_ * 2685821657736338717ull;
    }
    double uniform() { return (next() >> 11) * (1.0 / 9007199254740992.0); }
    double uniform(double lo, double hi) { return lo + (hi - lo) * uniform(); }
    int range(int lo, int hiInclusive) {
        return lo + static_cast<int>(uniform() * (hiInclusive - lo + 1)) % (hiInclusive - lo + 1);
    }

private:
    uint64_t s_;
};

}  // namespace vrc
