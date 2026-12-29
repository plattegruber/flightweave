// STUB. Module "candidates". The signatures are final and documented in candidates.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "candidates.h"

namespace flightweave::detail {

Basis candidate_basis(Vec3 preferred_velocity,
        Vec3 velocity,
        Vec3 rest_velocity,
        Vec3 lateral_axis,
        std::uint64_t seed,
        Id id) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(preferred_velocity);
    static_cast<void>(velocity);
    static_cast<void>(rest_velocity);
    static_cast<void>(lateral_axis);
    static_cast<void>(seed);
    static_cast<void>(id);
    return {};
}

Vec3 preferred_acceleration(const Preference& preference, Vec3 velocity, bool coasting) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(preference);
    static_cast<void>(velocity);
    static_cast<void>(coasting);
    return {};
}

Vec3 tangent_velocity(Vec3 position,
        Vec3 preferred_velocity,
        Vec3 other_position,
        Vec3 other_velocity,
        double distance,
        Vec3 side) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(position);
    static_cast<void>(preferred_velocity);
    static_cast<void>(other_position);
    static_cast<void>(other_velocity);
    static_cast<void>(distance);
    static_cast<void>(side);
    return {};
}

std::uint32_t generate_candidates(const World& world,
        std::uint32_t agent,
        const Preference& preference,
        Vec3 rest_velocity,
        std::span<const TangentLimiter> limiters,
        std::array<Candidate, max_candidates>& out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(preference);
    static_cast<void>(rest_velocity);
    static_cast<void>(limiters);
    static_cast<void>(out);
    return 0;
}

}  // namespace flightweave::detail
