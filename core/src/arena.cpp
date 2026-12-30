// Module "arena": Workspace::bind and the layout of its storage.
//
// The storage is carved once, at bind(), for the limits the workspace is bound for. Every
// array has a fixed place from then on, so the group reports and events of the last committed
// step can never be overwritten by the scratch arrays of a later step that ends up rejected.
// layout() only hands out prefixes of those arrays.
#include "arena.h"

#include <cstddef>
#include <cstdint>
#include <new>

namespace flightweave {
namespace {

// The fixed part of the budget pays for the padding in front of each array.
inline constexpr std::size_t arena_arrays = 21;
inline constexpr std::size_t arena_alignment = 16;
static_assert(arena_arrays * arena_alignment <= workspace_bytes_fixed);

// Takes `count` objects of T from the front of [cursor, end), aligned for T and
// default-constructed. Returns an empty span, leaving `ok` false, if they do not fit; the
// published budgets make that impossible for a block of workspace_bytes(limits).
template <typename T>
std::span<T> take(std::byte*& cursor, std::byte* end, std::size_t count, bool& ok) {
    static_assert(alignof(T) <= arena_alignment);
    const std::size_t misalignment = reinterpret_cast<std::uintptr_t>(cursor) % alignof(T);
    const std::size_t padding = misalignment == 0 ? 0 : alignof(T) - misalignment;
    const std::size_t room = static_cast<std::size_t>(end - cursor);
    if (padding > room || count > (room - padding) / sizeof(T)) {
        ok = false;
        return {};
    }
    std::byte* const at = cursor + padding;
    T* first = nullptr;
    for (std::size_t k = 0; k < count; ++k) {
        T* const made = ::new (static_cast<void*>(at + k * sizeof(T))) T{};
        if (k == 0) {
            first = made;
        }
    }
    cursor = at + count * sizeof(T);
    return {first, count};
}

// The whole arena for `limits`, in a fixed order. With `construct` false nothing is written:
// the arrays were constructed by an earlier call over the same storage and limits, and only
// their addresses are recomputed.
template <typename T>
std::span<T> place(std::byte*& cursor, std::byte* end, std::size_t count, bool construct,
                   bool& ok) {
    if (construct) {
        return take<T>(cursor, end, count, ok);
    }
    const std::size_t misalignment = reinterpret_cast<std::uintptr_t>(cursor) % alignof(T);
    const std::size_t padding = misalignment == 0 ? 0 : alignof(T) - misalignment;
    std::byte* const at = cursor + padding;
    cursor = at + count * sizeof(T);
    static_cast<void>(end);
    static_cast<void>(ok);
    return {count == 0 ? nullptr : std::launder(reinterpret_cast<T*>(at)), count};
}

bool carve(std::byte* storage, std::size_t size, const Limits& limits, bool construct,
           detail::Arena& arena) {
    const std::size_t agents = limits.agents;
    const std::size_t groups = limits.groups;
    const std::size_t contacts = limits.contacts;
    std::byte* cursor = storage;
    std::byte* const end = storage + size;
    bool ok = true;
    // Report storage first: its place does not depend on anything a step writes.
    arena.reports = place<GroupReport>(cursor, end, groups, construct, ok);
    arena.events = place<Event>(cursor, end, detail::events_per_agent * agents + groups,
                                construct, ok);
    arena.agent_order = place<std::uint32_t>(cursor, end, agents, construct, ok);
    arena.group_order = place<std::uint32_t>(cursor, end, groups, construct, ok);
    arena.contact_order = place<std::uint32_t>(cursor, end, contacts, construct, ok);
    arena.decision_order = place<std::uint32_t>(cursor, end, agents, construct, ok);
    arena.agents = place<detail::AgentView>(cursor, end, agents, construct, ok);
    arena.groups = place<detail::GroupView>(cursor, end, groups, construct, ok);
    arena.contacts = place<detail::ContactView>(cursor, end, contacts, construct, ok);
    arena.contingency = place<detail::Path>(cursor, end, agents, construct, ok);
    arena.intent = place<detail::Path>(cursor, end, agents, construct, ok);
    arena.contingency_bounds = place<detail::PathBounds>(cursor, end, agents, construct, ok);
    arena.intent_bounds = place<detail::PathBounds>(cursor, end, agents, construct, ok);
    arena.decided = place<std::uint8_t>(cursor, end, agents, construct, ok);
    arena.preferences = place<detail::Preference>(cursor, end, agents, construct, ok);
    arena.decisions = place<detail::Decision>(cursor, end, agents, construct, ok);
    arena.bodies = place<detail::ActiveBody>(cursor, end, agents + contacts, construct, ok);
    arena.spheres = place<detail::SphereAt>(
            cursor, end, detail::spheres_per_proxy_sphere * std::size_t{limits.proxy_spheres},
            construct, ok);
    arena.socket_order = place<std::uint32_t>(cursor, end, limits.sockets, construct, ok);
    arena.sockets = place<detail::SocketView>(cursor, end, limits.sockets, construct, ok);
    arena.docks = place<detail::DockView>(cursor, end, limits.docking, construct, ok);
    return ok;
}

}  // namespace

bool Workspace::bind(std::span<std::byte> storage, const Limits& limits) {
    storage_ = nullptr;
    size_ = 0;
    limits_ = Limits{};
    reports_ = nullptr;
    report_count_ = 0;
    events_ = nullptr;
    event_count_ = 0;
    debug_count_ = 0;
    debug_dropped_ = 0;
    if (storage.data() == nullptr || limits.agents > max_agents || limits.groups > max_groups ||
        limits.docking > max_agents ||
        storage.size() < workspace_bytes(limits)) {
        return false;
    }
    detail::Arena arena;
    if (!carve(storage.data(), storage.size(), limits, true, arena)) {
        return false;
    }
    storage_ = storage.data();
    size_ = storage.size();
    limits_ = limits;
    reports_ = arena.reports.data();
    events_ = arena.events.data();
    return true;
}

}  // namespace flightweave

namespace flightweave::detail {

bool WorkspaceAccess::layout(Workspace& workspace, const Limits& counts, Arena& arena) {
    const Limits& bound = workspace.limits_;
    if (workspace.storage_ == nullptr || counts.agents > bound.agents ||
        counts.groups > bound.groups || counts.contacts > bound.contacts ||
        counts.proxy_spheres > bound.proxy_spheres || counts.sockets > bound.sockets ||
        counts.docking > bound.docking) {
        return false;
    }
    Arena whole;
    carve(workspace.storage_, workspace.size_, bound, false, whole);
    const std::size_t agents = counts.agents;
    const std::size_t groups = counts.groups;
    const std::size_t contacts = counts.contacts;
    arena.agent_order = whole.agent_order.first(agents);
    arena.group_order = whole.group_order.first(groups);
    arena.contact_order = whole.contact_order.first(contacts);
    arena.decision_order = whole.decision_order.first(agents);
    arena.agents = whole.agents.first(agents);
    arena.groups = whole.groups.first(groups);
    arena.contacts = whole.contacts.first(contacts);
    arena.contingency = whole.contingency.first(agents);
    arena.intent = whole.intent.first(agents);
    arena.contingency_bounds = whole.contingency_bounds.first(agents);
    arena.intent_bounds = whole.intent_bounds.first(agents);
    arena.decided = whole.decided.first(agents);
    arena.preferences = whole.preferences.first(agents);
    arena.decisions = whole.decisions.first(agents);
    arena.bodies = whole.bodies.first(agents + contacts);
    arena.spheres = whole.spheres.first(spheres_per_proxy_sphere *
                                        std::size_t{counts.proxy_spheres});
    arena.socket_order = whole.socket_order.first(counts.sockets);
    arena.sockets = whole.sockets.first(counts.sockets);
    arena.docks = whole.docks.first(counts.docking);
    arena.reports = whole.reports.first(groups);
    arena.events = whole.events.first(events_per_agent * agents + groups);
    return true;
}

void WorkspaceAccess::publish(Workspace& workspace, const Arena& arena, std::uint32_t reports,
                              std::uint32_t events) {
    workspace.reports_ = arena.reports.data();
    workspace.events_ = arena.events.data();
    workspace.report_count_ =
            reports < arena.reports.size() ? reports
                                           : static_cast<std::uint32_t>(arena.reports.size());
    workspace.event_count_ =
            events < arena.events.size() ? events
                                         : static_cast<std::uint32_t>(arena.events.size());
}

std::span<AgentDebug> WorkspaceAccess::debug_sink(const Workspace& workspace) {
    return {workspace.debug_, workspace.debug_capacity_};
}

Id WorkspaceAccess::debug_only(const Workspace& workspace) { return workspace.debug_only_; }

void WorkspaceAccess::set_debug_counts(Workspace& workspace, std::uint32_t written,
                                       std::uint32_t dropped) {
    workspace.debug_count_ = written;
    workspace.debug_dropped_ = dropped;
}

}  // namespace flightweave::detail
