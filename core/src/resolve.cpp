// STUB. Module "resolve". The signatures are final and documented in resolve.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "resolve.h"

namespace flightweave::detail {

void resolve_contacts(const Snapshot& world,
        std::span<const std::uint32_t> order,
        std::span<ContactView> out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(order);
    static_cast<void>(out);
}

void resolve_agents(const Snapshot& world,
        std::span<const std::uint32_t> order,
        std::span<AgentView> out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(order);
    static_cast<void>(out);
}

void resolve_groups(const Snapshot& world,
        const Config& config,
        std::span<const std::uint32_t> order,
        std::span<const AgentView> agents,
        std::span<const ContactView> contacts,
        std::span<GroupView> out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(config);
    static_cast<void>(order);
    static_cast<void>(agents);
    static_cast<void>(contacts);
    static_cast<void>(out);
}

void link_groups(std::span<AgentView> agents, std::span<GroupView> groups) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agents);
    static_cast<void>(groups);
}

Target resolve_target(const AgentView& agent,
        const GroupView* group,
        AgentMemory& memory,
        std::uint64_t seed) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(group);
    static_cast<void>(memory);
    static_cast<void>(seed);
    return {};
}

}  // namespace flightweave::detail
