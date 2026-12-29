// STUB. Module "preferred". The signatures are final and documented in preferred.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "preferred.h"

namespace flightweave::detail {

double cruise_speed(const World& world,
        std::uint32_t agent,
        const Traits& traits,
        double route_speed_cap) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(traits);
    static_cast<void>(route_speed_cap);
    return 0.0;
}

Preference preferred_velocity(const World& world, std::uint32_t agent, AgentMemory& memory) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(memory);
    return {};
}

}  // namespace flightweave::detail
