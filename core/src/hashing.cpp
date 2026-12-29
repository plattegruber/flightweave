// STUB. Module "hashing". The signatures are final and documented in hashing.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "hashing.h"

namespace flightweave::detail {

std::uint64_t mix(std::uint64_t seed, std::uint64_t a, std::uint64_t b, std::uint64_t channel) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(seed);
    static_cast<void>(a);
    static_cast<void>(b);
    static_cast<void>(channel);
    return 0;
}

double unit_interval(std::uint64_t bits) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(bits);
    return 0.0;
}

double signed_unit(std::uint64_t bits) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(bits);
    return 0.0;
}

Vec3 hashed_unit_vector(std::uint64_t seed,
        std::uint64_t a,
        std::uint64_t b,
        std::uint64_t channel) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(seed);
    static_cast<void>(a);
    static_cast<void>(b);
    static_cast<void>(channel);
    return {};
}

Vec3 perpendicular_unit(Vec3 axis, Vec3 preferred) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(axis);
    static_cast<void>(preferred);
    return {};
}

Vec3 hashed_perpendicular(Vec3 axis,
        std::uint64_t seed,
        std::uint64_t a,
        std::uint64_t b,
        std::uint64_t channel) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(axis);
    static_cast<void>(seed);
    static_cast<void>(a);
    static_cast<void>(b);
    static_cast<void>(channel);
    return {};
}

Traits base_traits(std::uint64_t seed, Id id, double variation) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(seed);
    static_cast<void>(id);
    static_cast<void>(variation);
    return {};
}

Traits fade_traits(const Traits& traits, double fade) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(traits);
    static_cast<void>(fade);
    return {};
}

void Hasher::add(std::uint64_t word) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(word);
}

void Hasher::add(double value) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(value);
}

void Hasher::add(Vec3 value) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(value);
}

void Hasher::add(const Quat& value) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(value);
}

}  // namespace flightweave::detail
