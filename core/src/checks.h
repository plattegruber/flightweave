// Internal. Input validation shared by validate() and step(). A snapshot that fails any
// check here is rejected before anything is written.
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "flightweave/validate.h"
#include "model.h"

namespace flightweave::detail {

// Appends a problem to `out` (keeping the first max_problems) and counts it.
void report(Validation& out, Problem problem, Entity entity, Id id);

// True for the problems that mean CapacityExceeded rather than InvalidInput.
bool is_capacity_problem(Problem problem);

// Clock against Memory: dt, tick, seed, frame revision, version, snapshot age, staleness.
void check_clock(const Clock& clock, const Config& config, const Memory& previous,
                 Validation& out);

// Every Config field against the ranges documented in settings.h.
void check_config(const Config& config, double dt, Validation& out);

// One entity each. Ranges as documented in snapshot.h and style.h; every double finite
// unless the documentation allows infinity; orientation unit to 1e-6.
void check_agent(const Agent& agent, const Snapshot& world, double dt, Validation& out);
void check_group(const Group& group, const Snapshot& world, Validation& out);
void check_contact(const Contact& contact, const Snapshot& world, Validation& out);
void check_waypoint(const Waypoint& waypoint, std::uint32_t index, Validation& out);
void check_proxy_sphere(const ProxySphere& sphere, std::uint32_t index, Validation& out);
void check_style(const Style& style, Id group, Validation& out);

// Duplicate and invalid ids. Needs no scratch memory beyond the caller's stack: it uses an
// in-place O(n log n) pass over `order` scratch when given one (order.size() == count), and
// an O(n^2) comparison when the span is empty (validate() without a workspace).
void check_ids(const Snapshot& world, std::span<std::uint32_t> agent_order,
               std::span<std::uint32_t> group_order, std::span<std::uint32_t> contact_order,
               Validation& out);

// Counts against Memory capacity; fills Validation::required*.
void check_capacity(const Snapshot& world, const Memory& previous, Validation& out);
// Counts against a workspace and an output of `output_capacity` slots.
void check_storage(const Snapshot& world, const Memory& previous, const Workspace& scratch,
                   std::size_t output_capacity, Validation& out);

}  // namespace flightweave::detail
