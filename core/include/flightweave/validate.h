// Explains why a snapshot would be rejected. step() runs the same checks and reports the
// first problem; validate() lists them.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "flightweave/config.h"
#include "flightweave/memory.h"
#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "flightweave/status.h"
#include "flightweave/types.h"
#include "flightweave/workspace.h"

namespace flightweave {

struct ProblemReport {
    Problem problem = Problem::None;
    Entity entity = Entity::None;  // what it is about
    Id id = no_id;                 // its id; for Waypoint and ProxySphere the array index

    constexpr bool operator==(const ProblemReport&) const = default;
};

struct Validation {
    // All problems found, and the first max_problems of them in canonical order: clock,
    // config, memory, capacity (Memory, then workspace and output), duplicate and invalid
    // ids, then agents, groups and contacts by ascending id, then waypoints and proxy
    // spheres by index. One report per distinct (problem, entity, id): an agent with three
    // non-finite numbers is one NotFinite report, and `count` counts reports.
    std::uint32_t count = 0;
    std::array<ProblemReport, max_problems> problems{};
    // What would have sufficed, always filled.
    Limits required{};
    std::size_t required_workspace_bytes = 0;
    std::uint32_t required_output = 0;

    constexpr bool ok() const { return count == 0; }
    // InvalidInput if any problem is an input problem, else CapacityExceeded, else Ok.
    FLIGHTWEAVE_API TickStatus status() const;
};

// Checks the inputs alone: clock against `previous`, every number, id, range and setting.
// Has no effects.
//
// COST. validate() writes nowhere, so it has nothing to sort ids in. A kind (agents, groups,
// contacts) whose array is in ascending id order costs O(n). One that is not costs O(n^2):
// negligible for a few hundred entities, about 1 s for 20,000 and 100 s for 100,000. Keep
// the arrays in id order, or do not call validate() on a large unsorted array where time
// matters. step() sorts in its Workspace and costs O(n log n) whatever the order.
FLIGHTWEAVE_API Validation validate(const Snapshot& world, const Config& config,
                                    const Memory& previous);

// The same, plus the capacity checks step() makes against a workspace and an output of
// `output_capacity` Guidance slots.
FLIGHTWEAVE_API Validation validate(const Snapshot& world, const Config& config,
                                    const Memory& previous, const Workspace& scratch,
                                    std::size_t output_capacity);

}  // namespace flightweave
