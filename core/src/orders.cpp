// STUB. Module "orders". The signatures are final and documented in orders.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "orders.h"

namespace flightweave::detail {

Guidance no_control_order(const AgentView& agent, Tick tick) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(tick);
    return {};
}

Guidance make_order(const World& world,
        std::uint32_t agent,
        const Preference& preference,
        const Decision& decision,
        const AgentMemory& memory,
        bool derated) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(preference);
    static_cast<void>(decision);
    static_cast<void>(memory);
    static_cast<void>(derated);
    return {};
}

void commit_plan(const World& world,
        std::uint32_t agent,
        const Decision& decision,
        const Guidance& order,
        AgentMemory& memory) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(decision);
    static_cast<void>(order);
    static_cast<void>(memory);
}

void clear_plan(AgentMemory& memory) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
}

}  // namespace flightweave::detail
