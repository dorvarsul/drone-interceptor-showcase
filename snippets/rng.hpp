#pragma once

/// Centralized, seeded RNG factory for deterministic, reproducible runs.
///
/// No global RNG state is used; each stochastic component receives an independent
/// named `std::mt19937_64` stream whose seed depends only on `(root_seed, stream_name)`,
/// never on initialization/call order.

#include <cstdint>
#include <functional>
#include <random>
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

}  // namespace interceptor::common
