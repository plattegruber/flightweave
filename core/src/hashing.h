// Internal. The only source of "randomness": pure functions of (seed, ids, channel).
//
// There is no random stream and nothing to persist: the same seed and ids give the same
// value on every tick, after every save and restore, and whatever the membership is.
// splitmix64 is public domain (Sebastiano Vigna); the constants are its published ones.
#pragma once

#include <cstdint>

#include "flightweave/math.h"
#include "flightweave/types.h"
#include "model.h"

namespace flightweave::detail {

// What a hashed value is for. Fixed numbers: changing one changes every replay.
namespace channel {
inline constexpr std::uint64_t order_digest = 0;  // hash(span<Guidance>): per-order digest
inline constexpr std::uint64_t lateral_axis = 1;  // AgentMemory::lateral_axis
inline constexpr std::uint64_t speed = 2;         // Traits::speed_factor
inline constexpr std::uint64_t response = 3;      // Traits::response_factor
inline constexpr std::uint64_t spacing = 4;       // Traits::spacing_factor
inline constexpr std::uint64_t detour = 5;        // Traits::detour_factor
inline constexpr std::uint64_t lane = 6;          // size of Traits::lane_offset
inline constexpr std::uint64_t pair_side = 7;     // head-on tie-break between two bodies
inline constexpr std::uint64_t detour_side = 8;   // which way round an obstacle dead ahead
inline constexpr std::uint64_t separation = 9;    // direction to part coincident centres
inline constexpr std::uint64_t bearing = 10;      // escort bearing when the offset is zero
inline constexpr std::uint64_t give_way = 11;     // which side of a track to stand off on
}  // namespace channel

// splitmix64 finaliser over seed, a, b and channel combined in that order. `a` and `b` are
// ids; pass no_id for an unused one. Order matters: mix(s, 1, 2, c) != mix(s, 2, 1, c).
std::uint64_t mix(std::uint64_t seed, std::uint64_t a, std::uint64_t b, std::uint64_t channel);

// Top 53 bits as a double in [0, 1), and the same mapped to [-1, 1).
double unit_interval(std::uint64_t bits);
double signed_unit(std::uint64_t bits);

// A unit vector, uniform over the sphere: hashed triples in the cube are rejected until one
// falls inside the unit ball and outside radius 0.1, then normalised. No trigonometry.
// The k-th attempt uses channel + (k << 32); its three coordinates are the splitmix64
// outputs that follow mix(seed, a, b, channel + (k << 32)), so the word itself stays free
// for an independent scalar on the same channel.
Vec3 hashed_unit_vector(std::uint64_t seed, std::uint64_t a, std::uint64_t b,
                        std::uint64_t channel);

// The unit vector perpendicular to `axis` that is nearest to `preferred`: the normalised
// rejection of `preferred` from `axis`. Zero if `axis` is zero or the rejection is shorter
// than 1e-6 of |preferred| (parallel, or no preference).
Vec3 perpendicular_unit(Vec3 axis, Vec3 preferred);

// A unit vector perpendicular to a non-zero `axis`, from hashed_unit_vector; attempts whose
// rejection is too short are skipped the same way. Never zero.
Vec3 hashed_perpendicular(Vec3 axis, std::uint64_t seed, std::uint64_t a, std::uint64_t b,
                          std::uint64_t channel);

// The persistent traits of one agent at full strength (no berth fade yet), for
// Style::variation = `variation`:
//   speed_factor    = 1 - 0.06 * variation * u,  u in [0, 1)    (never above cruise)
//   response_factor = 1 + 0.20 * variation * s,  s in [-1, 1)
//   spacing_factor  = 1 + 0.15 * variation * s
//   detour_factor   = 1 + 0.25 * variation * u
//   lane_offset     = variation * u * (unit vector, channel lane), to be scaled by
//                     spacing / 4 and made perpendicular to the heading by the caller
Traits base_traits(std::uint64_t seed, Id id, double variation);

// The same traits scaled toward neutral by `fade` in [0, 1] (0 at the berth).
Traits fade_traits(const Traits& traits, double fade);

// FNV-1a over 64-bit words, the accumulator behind hash(Memory) and hash(span<Guidance>).
// Each word is fed as its eight bytes, least significant first (independent of the machine's
// byte order), so every bit of a word, sign bits included, reaches the whole state.
// Doubles are added by bit pattern with -0.0 folded into +0.0. The result depends on the
// order of the add() calls; `state` is the hash so far.
struct Hasher {
    std::uint64_t state = 0xCBF2'9CE4'8422'2325ULL;

    void add(std::uint64_t word);
    void add(double value);
    void add(Vec3 value);
    void add(const Quat& value);
};

}  // namespace flightweave::detail
