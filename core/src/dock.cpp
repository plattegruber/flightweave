// Module "dock", release B. Contracts are in dock.h.
//
// FLIGHTWEAVE_STUB. Nothing in this file works yet. Every function gives the answer that lets
// nobody near a socket, and nothing calls it: step() refuses a snapshot that uses sockets
// (validate.cpp, refuse_docking) and assign() says NotImplemented.
#include "dock.h"

namespace flightweave::detail {

// FLIGHTWEAVE_STUB
bool in_corridor(const DockMemory&) { return false; }

// FLIGHTWEAVE_STUB
void resolve_sockets(const Snapshot&, std::span<const std::uint32_t>, std::span<const AgentView>,
                     std::span<const ContactView>, std::span<SocketView>) {}

// FLIGHTWEAVE_STUB
std::uint32_t resolve_docks(const World&, const Memory&, std::span<AgentView>,
                            std::span<ContactView>, std::span<DockView>, std::span<DockMemory>) {
    return 0;
}

// FLIGHTWEAVE_STUB
void measure_owners(const World&, std::span<ContactView>, std::span<DockView>,
                    std::span<DockMemory>) {}

// FLIGHTWEAVE_STUB
void look_at_owner(std::span<ContactView>, const DockView&) {}

// FLIGHTWEAVE_STUB
void look_away_from_owner(std::span<ContactView>, const DockView&) {}

// FLIGHTWEAVE_STUB
void ask_for_room(const World&, std::span<ContactView>) {}

// FLIGHTWEAVE_STUB
GiveWay make_room(const World&, std::uint32_t) { return {}; }

// FLIGHTWEAVE_STUB
void grant_corridors(const World&) {}

// FLIGHTWEAVE_STUB
void dock_targets(const World&, std::span<AgentView>) {}

// FLIGHTWEAVE_STUB
void finish_docks(const World&) {}

// FLIGHTWEAVE_STUB
void dock_order(const World&, const DockView&, const DockMemory&, Guidance&) {}

// FLIGHTWEAVE_STUB
std::uint32_t keep_docks(const World&, std::span<DockMemory>) { return 0; }

}  // namespace flightweave::detail
