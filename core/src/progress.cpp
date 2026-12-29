// STUB. Module "progress". The signatures are final and documented in progress.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "progress.h"

namespace flightweave::detail {

std::uint8_t update_stall(const AgentView& agent,
        AgentMemory& memory,
        const Config& config,
        Tick tick,
        double dt) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(memory);
    static_cast<void>(config);
    static_cast<void>(tick);
    static_cast<void>(dt);
    return 0;
}

Vec3 stall_sidestep(const World& world,
        std::uint32_t agent,
        const AgentMemory& memory,
        Vec3 aim_direction,
        double cruise) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(memory);
    static_cast<void>(aim_direction);
    static_cast<void>(cruise);
    return {};
}

void update_arrival(const AgentView& agent,
        const ArrivalPolicy& policy,
        bool chose_hold,
        AgentMemory& memory,
        Tick tick,
        double dt) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(policy);
    static_cast<void>(chose_hold);
    static_cast<void>(memory);
    static_cast<void>(tick);
    static_cast<void>(dt);
}

}  // namespace flightweave::detail
