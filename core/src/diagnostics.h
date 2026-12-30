// Internal. Reports: per group, per tick, and the optional per-agent debug records.
// Everything here is written from values that were computed anyway. Nothing in this module
// may feed back into an order or into Memory other than GroupMemory's report latches.
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/debug.h"
#include "flightweave/guidance.h"
#include "flightweave/report.h"
#include "model.h"

namespace flightweave::detail {

// One report per group (ascending id), from the orders (ascending agent id) and memories of
// its members. Updates the group latches:
//   ready            every guided member and every one locked in a socket arrived, there is at
//                    least one, and unmatched and required_missing are 0. A member with a dock has
//                    arrived at ReadyToLatch, a locked one unless its command is Withdraw
//   corridor_blocked a member is Blocked
//   needs_new_route  a member that has not arrived has a preference that reported
//                    route_blocked or goal_inside_keep_out, or goal_near_obstacle while it is
//                    on the stall ladder; or members have been Blocked for
//                    Progress::blocked_after since GroupMemory::blocked_since; latched until
//                    progress resumes; never together with ready
//   blocking         the limiter of the first (lowest id) member responsible
//   progress, remaining, spread, waypoint_index as documented in report.h
void fill_group_reports(const World& world, std::span<const Preference> preferences,
                        std::span<const Guidance> orders, std::span<GroupMemory> group_memory,
                        std::span<GroupReport> reports);

// Counts statuses over the orders into `result` (guided, waiting, limited, without_target,
// blocked, conflicts, worst) and sets Result::status to Ok or Degraded.
void tally(std::span<const Guidance> orders, Result& result);

// One debug record. `previous` is the agent's memory as it entered the tick (for the
// `changed` bits), `memory` as it leaves it.
AgentDebug make_debug(const World& world, std::uint32_t agent, const Preference& preference,
                      const Decision& decision, const Guidance& order,
                      const AgentMemory& previous, const AgentMemory& memory);

}  // namespace flightweave::detail
