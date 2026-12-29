// STUB. Module "arena": Workspace::bind and the layout of its storage. The signatures are
// final and documented in arena.h and flightweave/workspace.h; every body below marked
// FLIGHTWEAVE_STUB is a placeholder so the library links.
#include "arena.h"

namespace flightweave {

bool Workspace::bind(std::span<std::byte> storage, const Limits& limits) {
    // FLIGHTWEAVE_STUB: not implemented yet. Must check the size against
    // workspace_bytes(limits) and the limits against max_agents / max_groups, then record the
    // storage and clear the report counts.
    static_cast<void>(storage);
    static_cast<void>(limits);
    return false;
}

}  // namespace flightweave

namespace flightweave::detail {

bool WorkspaceAccess::layout(Workspace& workspace, const Limits& counts, Arena& arena) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(workspace);
    static_cast<void>(counts);
    static_cast<void>(arena);
    return false;
}

void WorkspaceAccess::publish(Workspace& workspace, const Arena& arena, std::uint32_t reports,
                              std::uint32_t events) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(workspace);
    static_cast<void>(arena);
    static_cast<void>(reports);
    static_cast<void>(events);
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
