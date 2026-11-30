#include "interceptor/common/rng.hpp"

#include <array>
#include <cmath>
#include <numbers>

namespace interceptor::common {

namespace {

inline constexpr double kInv2Pow53 = 0x1.0p-53;

std::mt19937_64 seed_mt19937_64(std::uint64_t a, std::uint64_t b) {
    const std::uint64_t hi = splitmix64(a);
    const std::uint64_t lo = splitmix64(b);
    std::array<std::uint32_t, 4> words{
        static_cast<std::uint32_t>(hi & 0xffffffffULL),
        static_cast<std::uint32_t>(hi >> 32),
        static_cast<std::uint32_t>(lo & 0xffffffffULL),
        static_cast<std::uint32_t>(lo >> 32),
    };
    std::seed_seq seq(words.begin(), words.end());
    return std::mt19937_64(seq);
}

}  // namespace

std::mt19937_64 RngFactory::derive_stream(std::string_view name) const {
    const std::uint64_t name_hash = fnv1a_64(name);
    return seed_mt19937_64(seed_, splitmix64(name_hash ^ seed_));
}

std::mt19937_64& RngFactory::stream(std::string_view name) & {
    if (const auto it = streams_.find(name); it != streams_.end()) {
        return it->second;
    }
    auto [it, inserted] = streams_.emplace(std::string(name), derive_stream(name));
    (void)inserted;
    return it->second;
}

std::mt19937_64 make_rng(std::uint64_t seed) {
    return seed_mt19937_64(seed, 0x243f6a8885a308d3ULL);
}

double uniform_01(std::mt19937_64& rng) noexcept {
    return static_cast<double>(rng() >> 11) * kInv2Pow53;
}

double uniform_real(std::mt19937_64& rng, double low, double high) noexcept {
    if (high <= low) {
        return low;
    }
    return low + (high - low) * uniform_01(rng);
}

double normal01(std::mt19937_64& rng) noexcept {
    // Shift by +0.5 ULPs so u1 lies strictly inside (0, 1) and std::log(u1) is always finite.
    const double u1 = (static_cast<double>(rng() >> 11) + 0.5) * kInv2Pow53;
    const double u2 = static_cast<double>(rng() >> 11) * kInv2Pow53;
    constexpr double kTwoPi = 2.0 * std::numbers::pi;
    return std::sqrt(-2.0 * std::log(u1)) * std::cos(kTwoPi * u2);
}

double normal(std::mt19937_64& rng, double mean, double std_dev) noexcept {
    if (std_dev <= 0.0) {
        return mean;
    }
    return mean + std_dev * normal01(rng);
}

bool bernoulli(std::mt19937_64& rng, double prob) noexcept {
    if (prob <= 0.0) {
        return false;
    }
    if (prob >= 1.0) {
        return true;
    }
    return uniform_01(rng) < prob;
}

std::size_t weighted_index(std::mt19937_64& rng, std::span<const double> weights) noexcept {
    if (weights.empty()) {
        return 0U;
    }
    double total = 0.0;
    for (const double w : weights) {
        if (w > 0.0) {
            total += w;
        }
    }
    if (total <= 0.0) {
        return 0U;
    }
    const double target = uniform_01(rng) * total;
    double cumulative = 0.0;
    for (std::size_t i = 0; i + 1U < weights.size(); ++i) {
        if (weights[i] > 0.0) {
            cumulative += weights[i];
            if (target < cumulative) {
                return i;
            }
        }
    }
    return weights.size() - 1U;
}

}  // namespace interceptor::common
