// STUB. Module "diagnostics". The signatures are final and documented in diagnostics.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "diagnostics.h"

namespace flightweave::detail {

void fill_group_reports(const World& world,
        std::span<const Preference> preferences,
        std::span<const Guidance> orders,
        std::span<GroupMemory> group_memory,
        std::span<GroupReport> reports) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(preferences);
    static_cast<void>(orders);
    static_cast<void>(group_memory);
    static_cast<void>(reports);
}

void tally(std::span<const Guidance> orders, Result& result) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(orders);
    static_cast<void>(result);
}

AgentDebug make_debug(const World& world,
        std::uint32_t agent,
        const Preference& preference,
        const Decision& decision,
        const Guidance& order,
        const AgentMemory& previous,
        const AgentMemory& memory) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(preference);
    static_cast<void>(decision);
    static_cast<void>(order);
    static_cast<void>(previous);
    static_cast<void>(memory);
    return {};
}

}  // namespace flightweave::detail
