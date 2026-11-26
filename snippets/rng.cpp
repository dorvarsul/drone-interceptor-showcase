#include "interceptor/common/rng.hpp"

#include <array>

namespace interceptor::common {

namespace {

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

std::mt19937_64& RngFactory::stream(std::string_view name) & {
    if (const auto it = streams_.find(name); it != streams_.end()) {
        return it->second;
    }
    const std::uint64_t name_hash = fnv1a_64(name);
    auto [it, inserted] = streams_.emplace(
        std::string(name),
        seed_mt19937_64(seed_, splitmix64(name_hash ^ seed_))
    );
    (void)inserted;
    return it->second;
}

std::mt19937_64 make_rng(std::uint64_t seed) {
    return seed_mt19937_64(seed, 0x243f6a8885a308d3ULL);
}

}  // namespace interceptor::common
