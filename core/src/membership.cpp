// STUB. Module "membership". The signatures are final and documented in membership.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "membership.h"

namespace flightweave::detail {

AgentMemory fresh_agent_memory(Id id, std::uint64_t seed) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(id);
    static_cast<void>(seed);
    return {};
}

void begin_leg(AgentMemory& memory) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
}

std::uint32_t reconcile_agents(const Memory& previous,
        std::span<const AgentView> agents,
        std::span<const GroupView> groups,
        std::uint64_t seed,
        std::span<AgentMemory> out,
        std::span<Event> events) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(previous);
    static_cast<void>(agents);
    static_cast<void>(groups);
    static_cast<void>(seed);
    static_cast<void>(out);
    static_cast<void>(events);
    return 0;
}

std::uint32_t reconcile_groups(const Memory& previous,
        std::span<const GroupView> groups,
        std::span<GroupMemory> out,
        std::span<Event> events,
        std::uint32_t event_count) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(previous);
    static_cast<void>(groups);
    static_cast<void>(out);
    static_cast<void>(events);
    static_cast<void>(event_count);
    return 0;
}

}  // namespace flightweave::detail
