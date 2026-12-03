#pragma once

#include <cmath>
#include <cstdint>

namespace truck_model {

// xoshiro256** seeded through splitmix64, with its own uniform and Gaussian
// conversions. The standard <random> distributions are implementation-defined,
// so the same seed gives different swarms and different simulated sensor noise
// under MSVC and GCC; this generator keeps PSO runs and synthetic data
// bit-identical across toolchains.
class DeterministicRandom {
public:
    explicit DeterministicRandom(std::uint64_t seed) {
        std::uint64_t mixer = seed;
        for (auto& word : state_) {
            word = splitMix(mixer);
        }
    }

    [[nodiscard]] std::uint64_t nextU64() noexcept {
        const std::uint64_t result = rotateLeft(state_[1] * 5u, 7) * 9u;
        const std::uint64_t shifted = state_[1] << 17;
        state_[2] ^= state_[0];
        state_[3] ^= state_[1];
        state_[1] ^= state_[2];
        state_[0] ^= state_[3];
        state_[2] ^= shifted;
        state_[3] = rotateLeft(state_[3], 45);
        return result;
    }

    // Uniform on [0, 1) with 53 random bits.
    [[nodiscard]] double uniform() noexcept {
        return static_cast<double>(nextU64() >> 11) * 0x1.0p-53;
    }

    [[nodiscard]] double uniform(double lower, double upper) noexcept {
        return lower + (upper - lower) * uniform();
    }

    // Standard normal by the Box-Muller transform; the second variate of each
    // pair is cached.
    [[nodiscard]] double normal() noexcept {
        if (hasSpare_) {
            hasSpare_ = false;
            return spare_;
        }
        double u1 = uniform();
        while (u1 <= 0.0) {
            u1 = uniform();
        }
        const double u2 = uniform();
        const double radius = std::sqrt(-2.0 * std::log(u1));
        const double angle = 6.283185307179586 * u2;
        spare_ = radius * std::sin(angle);
        hasSpare_ = true;
        return radius * std::cos(angle);
    }

private:
    [[nodiscard]] static std::uint64_t rotateLeft(
        std::uint64_t value,
        int shift) noexcept {
        return (value << shift) | (value >> (64 - shift));
    }

    [[nodiscard]] static std::uint64_t splitMix(std::uint64_t& state) noexcept {
        state += 0x9e3779b97f4a7c15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }

    std::uint64_t state_[4]{};
    double spare_{};
    bool hasSpare_{};
};

}  // namespace truck_model
