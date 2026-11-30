#pragma once

/// Centralized, seeded RNG factory for deterministic, reproducible runs.
///
/// Matches the design of `src/interceptor/common/rng.py` (ENGINEERING_STANDARDS.md ->
/// Determinism and reproducibility): no global RNG state is used; each stochastic
/// component receives an independent named `std::mt19937_64` stream whose seed
/// depends only on `(root_seed, stream_name)`, never on initialization/call order.

#include <cstddef>
#include <cstdint>
#include <functional>
#include <random>
#include <span>
#include <string>
#include <string_view>
#include <unordered_map>

namespace interceptor::common {

/// Deterministic 64-bit FNV-1a hash for stream-name derivation.
[[nodiscard]] constexpr std::uint64_t fnv1a_64(std::string_view text) noexcept {
    std::uint64_t hash = 14695981039346656037ULL;
    for (const char ch : text) {
        hash ^= static_cast<std::uint8_t>(ch);
        hash *= 1099511628211ULL;
    }
    return hash;
}

/// SplitMix64 mixing function for spreading seed entropy across 64 bits.
[[nodiscard]] constexpr std::uint64_t splitmix64(std::uint64_t x) noexcept {
    x += 0x9e3779b97f4a7c15ULL;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
    return x ^ (x >> 31);
}

/// Hands out named, independent, reproducible `std::mt19937_64` streams from one root seed.
class RngFactory {
public:
    explicit RngFactory(std::uint64_t seed) noexcept : seed_(seed) {}

    [[nodiscard]] std::uint64_t seed() const noexcept { return seed_; }

    /// Return a freshly initialized, owned generator for `name` (order-independent).
    [[nodiscard]] std::mt19937_64 derive_stream(std::string_view name) const;

    /// Return the independent generator for `name`, creating it on first use.
    /// Stream identity depends solely on `(seed, name)` and is order-independent.
    /// Lvalue-qualified so callers cannot bind a dangling reference to a temporary `RngFactory`.
    [[nodiscard]] std::mt19937_64& stream(std::string_view name) &;
    std::mt19937_64& stream(std::string_view name) && = delete;

private:
    struct StringHash {
        using is_transparent = void;
        [[nodiscard]] std::size_t operator()(std::string_view sv) const noexcept {
            return std::hash<std::string_view>{}(sv);
        }
    };

    std::uint64_t seed_;
    std::unordered_map<std::string, std::mt19937_64, StringHash, std::equal_to<>> streams_;
};

/// Convenience: a single deterministic generator for simple one-stream callers/tests.
[[nodiscard]] std::mt19937_64 make_rng(std::uint64_t seed);

/// Portable IEEE-754 uniform double in `[0.0, 1.0)` using the top 53 bits of `mt19937_64`.
[[nodiscard]] double uniform_01(std::mt19937_64& rng) noexcept;

/// Portable uniform double in `[low, high)` (returns `low` when `high <= low`).
[[nodiscard]] double uniform_real(std::mt19937_64& rng, double low, double high) noexcept;

/// Portable stateless Box-Muller standard normal `N(0, 1)` transform (2 draws per sample).
/// Replaces implementation-defined `std::normal_distribution` for cross-platform determinism.
[[nodiscard]] double normal01(std::mt19937_64& rng) noexcept;

/// Portable normal `N(mean, std_dev^2)` draw; returns `mean` without advancing `rng` if `std_dev <= 0`.
[[nodiscard]] double normal(std::mt19937_64& rng, double mean, double std_dev) noexcept;

/// Portable Bernoulli draw returning true with probability `prob` in `[0, 1]`.
[[nodiscard]] bool bernoulli(std::mt19937_64& rng, double prob) noexcept;

/// Portable inverse-CDF discrete index draw from non-negative `weights`.
[[nodiscard]] std::size_t weighted_index(
    std::mt19937_64& rng, std::span<const double> weights
) noexcept;

}  // namespace interceptor::common
