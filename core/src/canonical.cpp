// STUB. Module "canonical". The signatures are final and documented in canonical.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "canonical.h"

namespace flightweave::detail {

void order_by_id(std::span<const Agent> agents, std::span<std::uint32_t> order) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agents);
    static_cast<void>(order);
}

void order_by_id(std::span<const Group> groups, std::span<std::uint32_t> order) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(groups);
    static_cast<void>(order);
}

void order_by_id(std::span<const Contact> contacts, std::span<std::uint32_t> order) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(contacts);
    static_cast<void>(order);
}

std::uint32_t first_duplicate(std::span<const Agent> agents, std::span<const std::uint32_t> order) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agents);
    static_cast<void>(order);
    return npos;
}

std::uint32_t first_duplicate(std::span<const Group> groups, std::span<const std::uint32_t> order) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(groups);
    static_cast<void>(order);
    return npos;
}

std::uint32_t first_duplicate(std::span<const Contact> contacts,
        std::span<const std::uint32_t> order) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(contacts);
    static_cast<void>(order);
    return npos;
}

std::uint32_t find_agent(std::span<const AgentView> agents, Id id) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agents);
    static_cast<void>(id);
    return npos;
}

std::uint32_t find_group(std::span<const GroupView> groups, Id id) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(groups);
    static_cast<void>(id);
    return npos;
}

std::uint32_t find_contact(std::span<const ContactView> contacts, Id id) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(contacts);
    static_cast<void>(id);
    return npos;
}

std::uint32_t find_agent_memory(const Memory& memory, Id id) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
    static_cast<void>(id);
    return npos;
}

std::uint32_t find_group_memory(const Memory& memory, Id id) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
    static_cast<void>(id);
    return npos;
}

std::uint32_t decision_order(std::span<const AgentView> agents, std::span<std::uint32_t> out) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agents);
    static_cast<void>(out);
    return 0;
}

}  // namespace flightweave::detail
