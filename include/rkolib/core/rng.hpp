#pragma once

#include <array>
#include <bit>
#include <concepts>
#include <cstdint>
#include <limits>
#include <random>

namespace rkolib::core {

/**
 * @brief High-performance xoshiro256++ PRNG (Blackman & Vigna, 2021),
 * seeded via SplitMix64. Satisfies std::uniform_random_bit_generator and fits
 * within a single 64-byte cache line when wrapped in alignas(64) PaddedRng.
 */
class Xoshiro256pp {
public:
  using result_type = uint64_t;

  constexpr Xoshiro256pp() noexcept { seed(1ULL); }
  explicit constexpr Xoshiro256pp(uint64_t seed_val) noexcept {
    seed(seed_val);
  }

  static constexpr result_type min() noexcept { return 0ULL; }
  static constexpr result_type max() noexcept {
    return std::numeric_limits<result_type>::max();
  }

  constexpr void seed(uint64_t seed_val) noexcept {
    uint64_t z = seed_val;
    for (uint64_t &word : state_) {
      z += 0x9e3779b97f4a7c15ULL;
      uint64_t x = z;
      x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
      x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
      word = x ^ (x >> 31);
    }
  }

  [[nodiscard]] constexpr result_type operator()() noexcept {
    const uint64_t result = std::rotl(state_[0] + state_[3], 23) + state_[0];
    const uint64_t t = state_[1] << 17;

    state_[2] ^= state_[0];
    state_[3] ^= state_[1];
    state_[1] ^= state_[2];
    state_[0] ^= state_[3];

    state_[2] ^= t;
    state_[3] = std::rotl(state_[3], 45);
    return result;
  }

  // Uniform real in [0, 1) using 53 high bits of one 64-bit draw (Doc v3b Sec. 3.1)
  [[nodiscard]] constexpr double nextUnit() noexcept {
    return static_cast<double>(operator()() >> 11) * 0x1.0p-53;
  }

  // Uniform real in [low, high)
  [[nodiscard]] constexpr double nextDouble(double low, double high) noexcept {
    return low + (high - low) * nextUnit();
  }

  // Uniform integer in [a, b] via 32-bit multiply-shift (Doc v3b Sec. 3.1)
  [[nodiscard]] constexpr int nextInt(int a, int b) noexcept {
    if (a >= b) {
      return a;
    }
    const uint64_t span =
        static_cast<uint64_t>(static_cast<int64_t>(b) -
                              static_cast<int64_t>(a)) +
        1ULL;
    const uint32_t x = static_cast<uint32_t>(operator()() >> 32);
    return a + static_cast<int>((static_cast<uint64_t>(x) * span) >> 32);
  }

private:
  std::array<uint64_t, 4> state_{};
};

static_assert(std::uniform_random_bit_generator<Xoshiro256pp>);

} // namespace rkolib::core

