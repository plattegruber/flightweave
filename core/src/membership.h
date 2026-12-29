// Internal. Membership is whatever the snapshot says. This module carries each agent's memory
// across the tick boundary by id and makes the differences visible as events.
//
// Join, leave, split, merge and retarget are all the same thing here: a difference between
// Agent::group / Group::revision and what Memory recorded. An agent whose group and revision
// are unchanged keeps its memory untouched, whatever happens to anyone else.
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/memory.h"
#include "flightweave/report.h"
#include "model.h"

namespace flightweave::detail {

// Memory of an agent seen for the first time: defaults, with lateral_axis =
// hashed_unit_vector(seed, id, no_id, channel::lateral_axis). It has no plan.
AgentMemory fresh_agent_memory(Id id, std::uint64_t seed);

// Starts a new leg for one agent: resets waypoint_index, leg_length, the virtual slot, the
// detour latch, the progress and stall fields and the arrival latches. Keeps the committed
// plan, rest velocity, intent, authority, lateral axis and passing sides, so motion and
// avoidance carry on without a jump.
void begin_leg(AgentMemory& memory);

// Merge-joins `agents` (ascending id) with previous.agents and writes one AgentMemory per
// agent into `out` (same order, out.size() == agents.size()):
//   id unknown            fresh_agent_memory; events Appeared, and Joined if it has a group
//   group changed         carried, begin_leg; event Joined, Left or Moved
//   group's revision changed (group known, Group::revision != group_revision)
//                         carried, begin_leg; no per-agent event
//   otherwise             carried unchanged
// `group` and `group_revision` of every output are set to the snapshot's. Ids in `previous`
// that are not in the snapshot are dropped with a Disappeared event.
// Events are appended to `events` in the order workspace.h documents (Disappeared by id, then
// the rest by id); returns the number written. events.size() >= 2 * agents.size() +
// previous.agent_count is guaranteed by the arena.
std::uint32_t reconcile_agents(const Memory& previous, std::span<const AgentView> agents,
                               std::span<const GroupView> groups, std::uint64_t seed,
                               std::span<AgentMemory> out, std::span<Event> events);

// The same for groups: carries GroupMemory by id into `out` (ascending id), resets it and
// appends a Retargeted event when Group::revision changed, starts fresh for unknown ids.
// Appends after `event_count` existing events and returns the new total.
std::uint32_t reconcile_groups(const Memory& previous, std::span<const GroupView> groups,
                               std::span<GroupMemory> out, std::span<Event> events,
                               std::uint32_t event_count);

}  // namespace flightweave::detail
