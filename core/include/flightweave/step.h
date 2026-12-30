// The entry point: one coordinated decision for every agent of every group.
#pragma once

#include <span>

#include "flightweave/guidance.h"
#include "flightweave/memory.h"
#include "flightweave/report.h"
#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "flightweave/workspace.h"

namespace flightweave {

// Reads one snapshot and writes one order per agent.
//
//   world     every agent, group and contact of the interaction region, sampled together
//   config    solver policy; may change between ticks
//   previous  the Memory the last committed step produced, or Memory{}
//   next      receives the new Memory. Must not be the same object as `previous`.
//   scratch   a Workspace bound for at least this snapshot's counts, and for at least as
//             many agents as `previous` holds (each one that left is reported as an event);
//             Result::required says what is needed
//   output    at least world.agents.size() slots
//
// COMMITTED (Result::committed): output[0, guidance_count) holds one Guidance per agent in
// the snapshot, in ascending id whatever the order of world.agents, including agents that get
// OrderKind::None. `next` holds the new state; the Workspace holds the group reports, events
// and optional debug records.
//
// REJECTED: nothing is written to `output`, `next` is assigned `previous`, and the
// Workspace's reports stay as they were. The last committed orders remain in force and
// expire into their certified Stop by themselves. See Problem for the complete list of
// causes; everything else is handled per agent inside a committed tick.
//
// The function is pure: same arguments, same results, bit for bit on the same build. It
// keeps no state outside `next` and `scratch`, allocates nothing, throws nothing, and is
// safe to call concurrently for different worlds (different next, scratch and output).
// Results do not depend on the order of the input arrays.
FLIGHTWEAVE_API Result step(const Snapshot& world, const Config& config, const Memory& previous,
                            Memory& next, Workspace& scratch, std::span<Guidance> output);

// Release B adds assign() in its own header (assign.h) and sockets to the snapshot (docking.h).
// This build has the interface of both and implements neither. Release C is a separate target
// that links jetselect and is not part of this library yet.

}  // namespace flightweave
