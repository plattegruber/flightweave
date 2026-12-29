// STUB. Module "detour". The signatures are final and documented in detour.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "detour.h"

namespace flightweave::detail {

bool segment_blocked(Vec3 from, Vec3 to, Vec3 center, double radius) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(from);
    static_cast<void>(to);
    static_cast<void>(center);
    static_cast<void>(radius);
    return false;
}

Vec3 tangent_direction(Vec3 to_center, double radius, Vec3 plane_normal) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(to_center);
    static_cast<void>(radius);
    static_cast<void>(plane_normal);
    return {};
}

DetourResult apply_detour(const World& world,
        std::uint32_t agent,
        Vec3 aim,
        Vec3 preferred,
        double cruise,
        const Traits& traits,
        const RouteAim* corridor,
        AgentMemory& memory) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(aim);
    static_cast<void>(preferred);
    static_cast<void>(cruise);
    static_cast<void>(traits);
    static_cast<void>(corridor);
    static_cast<void>(memory);
    return {};
}

}  // namespace flightweave::detail
