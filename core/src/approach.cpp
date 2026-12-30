// Module "approach", release B. Contracts are in approach.h.
//
// FLIGHTWEAVE_STUB. Nothing in this file works yet. Every function gives the answer that lets
// nobody near a socket, and nothing calls it: step() refuses a snapshot that uses sockets
// (validate.cpp, refuse_docking) and assign() says NotImplemented.
#include "approach.h"

namespace flightweave::detail {

// FLIGHTWEAVE_STUB
ApproachHead approach_head(const World&, const DockView&) { return {}; }

// FLIGHTWEAVE_STUB
Vec3 approach_law(const World&, const DockView&, const DockMemory&, const AgentView&,
                  const ApproachHead&, double) {
    return {};
}

// FLIGHTWEAVE_STUB
double corridor_forecast(const World&, const DockView&, double) { return 0; }

// FLIGHTWEAVE_STUB
bool entry_test(const World&, DockView&, DockMemory&) { return false; }

// FLIGHTWEAVE_STUB
bool select_dock(const World&, std::uint32_t, AgentMemory&, std::span<ActiveBody>, Decision&) {
    return false;
}

// FLIGHTWEAVE_STUB
Retreat approach_remainder(const World&, const DockView&, const DockMemory&, const AgentMemory&) {
    return {};
}

// FLIGHTWEAVE_STUB
Path approach_intent(const World&, const DockView&) { return {}; }

// FLIGHTWEAVE_STUB
void approach_order(const World&, const DockView&, const DockMemory&, const Decision&, Guidance&) {}

// FLIGHTWEAVE_STUB
Path first_way_out(const World&, const DockView&) { return {}; }

// FLIGHTWEAVE_STUB
void grant_releases(const World&, std::span<ActiveBody>, std::span<Guidance>) {}

}  // namespace flightweave::detail
