// Module "hashing": the seeded, stateless source of variation and the canonical hasher.
// Everything here is a pure function of its arguments; see hashing.h for the contracts.
#include "hashing.h"

#include <bit>
#include <cmath>

namespace flightweave::detail {

namespace {

// splitmix64 (S. Vigna, public domain): the stream is finalise(state += increment).
constexpr std::uint64_t increment = 0x9E37'79B9'7F4A'7C15ULL;

constexpr std::uint64_t finalise(std::uint64_t z) {
    z = (z ^ (z >> 30)) * 0xBF58'476D'1CE4'E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D0'49BB'1331'11EBULL;
    return z ^ (z >> 31);
}

// Absorbs one word: a full splitmix64 step on (state xor word). Because the finaliser is a
// bijection applied between words, absorbing a then b differs from absorbing b then a.
constexpr std::uint64_t absorb(std::uint64_t state, std::uint64_t word) {
    return finalise((state ^ word) + increment);
}

// Rejection sampling is bounded so that no input can loop for ever. One attempt succeeds
// with probability pi/6 * (1 - 0.1^3) = 0.523, so 64 attempts all fail with probability
// 2^-68; the fallbacks below exist for totality, not because they are expected to be used.
constexpr std::uint64_t max_attempts = 64;

// The k-th candidate direction of (seed, a, b, channel): a point of the cube [-1, 1)^3 taken
// from the three splitmix64 outputs that FOLLOW the word mix(seed, a, b, channel + (k << 32)).
// The word itself is not used for a coordinate, so unit_interval(mix(..., channel)) stays
// independent of the direction drawn on the same channel (base_traits relies on this for
// the size and the direction of the lane offset).
// Returns false if the point is outside the unit ball or within 0.1 of the centre; inside
// that shell the direction is uniform and the division below is well conditioned.
bool attempt(std::uint64_t seed, std::uint64_t a, std::uint64_t b, std::uint64_t channel,
             std::uint64_t k, Vec3& out) {
    const std::uint64_t word = mix(seed, a, b, channel + (k << 32));
    const Vec3 p{signed_unit(finalise(word + increment)),
                 signed_unit(finalise(word + 2 * increment)),
                 signed_unit(finalise(word + 3 * increment))};
    const double r2 = length_squared(p);
    if (!(r2 <= 1.0) || !(r2 >= 0.01)) return false;
    out = p * (1.0 / std::sqrt(r2));
    return true;
}

// A unit vector perpendicular to a non-zero finite `axis` without any hashing: the cross
// product with the world axis along which `axis` is smallest, which is never parallel to it.
Vec3 any_perpendicular(Vec3 axis) {
    const double ax = axis.x < 0 ? -axis.x : axis.x;
    const double ay = axis.y < 0 ? -axis.y : axis.y;
    const double az = axis.z < 0 ? -axis.z : axis.z;
    Vec3 world{1, 0, 0};
    if (ay < ax && ay <= az) world = {0, 1, 0};
    if (az < ax && az < ay) world = {0, 0, 1};
    // Scale first so that the cross product of a huge or tiny axis neither overflows nor
    // vanishes.
    const double largest = ax > ay ? (ax > az ? ax : az) : (ay > az ? ay : az);
    if (!(largest > 0) || !is_finite(largest)) return world;
    return normalized(cross(axis * (1.0 / largest), world));
}

}  // namespace

std::uint64_t mix(std::uint64_t seed, std::uint64_t a, std::uint64_t b, std::uint64_t channel) {
    std::uint64_t state = finalise(seed + increment);
    state = absorb(state, a);
    state = absorb(state, b);
    return absorb(state, channel);
}

double unit_interval(std::uint64_t bits) {
    // 53 bits fit a double exactly, and the scale is a power of two: no rounding, result
    // in [0, 1 - 2^-53].
    return static_cast<double>(bits >> 11) * 0x1.0p-53;
}

double signed_unit(std::uint64_t bits) {
    // 2u - 1 with u a multiple of 2^-53 in [0, 1): exact, a multiple of 2^-52 in
    // [-1, 1 - 2^-52].
    return 2.0 * unit_interval(bits) - 1.0;
}

Vec3 hashed_unit_vector(std::uint64_t seed, std::uint64_t a, std::uint64_t b,
                        std::uint64_t channel) {
    Vec3 out{};
    for (std::uint64_t k = 0; k < max_attempts; ++k) {
        if (attempt(seed, a, b, channel, k, out)) return out;
    }
    return {1, 0, 0};  // unreachable in practice, see max_attempts
}

Vec3 perpendicular_unit(Vec3 axis, Vec3 preferred) {
    const double a2 = length_squared(axis);
    const double p2 = length_squared(preferred);
    if (!(a2 > 0) || !is_finite(a2) || !(p2 > 0) || !is_finite(p2)) return {};
    // Rejection: preferred minus its projection on the axis.
    const Vec3 r = preferred - axis * (dot(preferred, axis) / a2);
    const double r2 = length_squared(r);
    // |r| < 1e-6 |preferred|, compared squared. Below that the direction of r is mostly
    // rounding error of the subtraction above.
    if (!(r2 >= 1e-12 * p2)) return {};
    return normalized(r);
}

Vec3 hashed_perpendicular(Vec3 axis, std::uint64_t seed, std::uint64_t a, std::uint64_t b,
                          std::uint64_t channel) {
    Vec3 candidate{};
    for (std::uint64_t k = 0; k < max_attempts; ++k) {
        if (!attempt(seed, a, b, channel, k, candidate)) continue;
        const Vec3 r = perpendicular_unit(axis, candidate);
        if (length_squared(r) > 0) return r;
    }
    // Only reachable for an axis that is zero or not finite (a broken precondition), or with
    // probability below 2^-68. Still a unit vector, still deterministic.
    const Vec3 fallback = any_perpendicular(axis);
    return length_squared(fallback) > 0 ? fallback : Vec3{1, 0, 0};
}

Traits base_traits(std::uint64_t seed, Id id, double variation) {
    const double u_speed = unit_interval(mix(seed, id, no_id, channel::speed));
    const double s_response = signed_unit(mix(seed, id, no_id, channel::response));
    const double s_spacing = signed_unit(mix(seed, id, no_id, channel::spacing));
    const double u_detour = unit_interval(mix(seed, id, no_id, channel::detour));
    const double u_lane = unit_interval(mix(seed, id, no_id, channel::lane));

    Traits traits;
    traits.speed_factor = 1.0 - 0.06 * variation * u_speed;
    traits.response_factor = 1.0 + 0.20 * variation * s_response;
    traits.spacing_factor = 1.0 + 0.15 * variation * s_spacing;
    traits.detour_factor = 1.0 + 0.25 * variation * u_detour;
    traits.lane_offset =
        hashed_unit_vector(seed, id, no_id, channel::lane) * (variation * u_lane);
    return traits;
}

Traits fade_traits(const Traits& traits, double fade) {
    // Convex combination with the neutral value 1, written so that fade == 1 returns the
    // traits bit for bit and fade == 0 returns exactly neutral.
    const double keep = 1.0 - fade;
    Traits out;
    out.speed_factor = traits.speed_factor * fade + keep;
    out.response_factor = traits.response_factor * fade + keep;
    out.spacing_factor = traits.spacing_factor * fade + keep;
    out.detour_factor = traits.detour_factor * fade + keep;
    out.lane_offset = traits.lane_offset * fade;
    return out;
}

void Hasher::add(std::uint64_t word) {
    // FNV-1a, one word at a time, fed as its eight bytes from the least significant (a
    // property of the value, not of the machine's byte order). Feeding bytes rather than
    // xoring the whole word matters: a whole-word xor leaves a flipped top bit (the sign of
    // a double) in the top bit of the state, where two such flips would cancel.
    constexpr std::uint64_t prime = 0x0000'0100'0000'01B3ULL;
    for (unsigned shift = 0; shift < 64; shift += 8) {
        state ^= (word >> shift) & 0xFFU;
        state *= prime;
    }
}

void Hasher::add(double value) {
    // -0.0 == 0.0 is true, and operator== on Memory treats them as equal, so both must hash
    // alike. Every other value hashes by bit pattern.
    add(value == 0.0 ? std::uint64_t{0} : std::bit_cast<std::uint64_t>(value));
}

void Hasher::add(Vec3 value) {
    add(value.x);
    add(value.y);
    add(value.z);
}

void Hasher::add(const Quat& value) {
    add(value.w);
    add(value.x);
    add(value.y);
    add(value.z);
}

}  // namespace flightweave::detail
