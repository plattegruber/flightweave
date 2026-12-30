// What step() reports beside the orders: the tick result, one report per group, and the
// membership events of the tick.
#pragma once

#include <cstddef>
#include <cstdint>

#include "flightweave/math.h"
#include "flightweave/status.h"
#include "flightweave/types.h"

namespace flightweave {

// Returned by step(). Small and trivially copyable; the per-group and per-event detail is
// read from the Workspace.
struct Result {
    TickStatus status = TickStatus::InvalidInput;
    bool committed = false;  // == flightweave::committed(status)
    Tick tick = 0;           // Clock::tick of the snapshot

    // --- Rejected ticks. The first problem in canonical order (clock, config, memory,
    // capacity, ids, then agents, groups and contacts by ascending id), what it is about, and
    // how many distinct problems there are in all. validate() lists them. MemoryAliased, which
    // only step() can see, is named ahead of everything else. One exception to the count:
    // when the Workspace is too small for the snapshot and a kind has more than 1024
    // entities that are not in ascending id order, step() does not search that kind for
    // duplicate ids (it sees them only where they are neighbours in the array), so
    // problem_count can differ from validate()'s. `problem` and `status` are not affected.
    Problem problem = Problem::None;
    Entity offending_kind = Entity::None;
    Id offending_id = no_id;       // for Waypoint and ProxySphere, the array index
    std::uint32_t problem_count = 0;
    // What would have sufficed, filled on every call: a Workspace bound for `required`
    // (required_workspace_bytes of storage) and required_output Guidance slots.
    Limits required{};
    std::size_t required_workspace_bytes = 0;
    std::uint32_t required_output = 0;

    // --- Committed ticks.
    std::uint32_t guidance_count = 0;  // orders written: one per agent in the snapshot
    std::uint32_t group_count = 0;     // Workspace::group_reports().size()
    std::uint32_t event_count = 0;     // Workspace::events().size()
    Status worst = Status::Valid;      // most severe per-agent status
    std::uint32_t guided = 0;          // agents that received an order other than None
    std::uint32_t waiting = 0;         // by status, among guided agents
    std::uint32_t limited = 0;
    std::uint32_t without_target = 0;  // StaleTarget or MissingTarget
    std::uint32_t blocked = 0;
    std::uint32_t conflicts = 0;       // UnavoidableConflict
    // Passing-side entries replaced because an agent's table was full. A preference was
    // forgotten, nothing else: every neighbour is always checked.
    std::uint32_t side_evictions = 0;
    // Cost counters for the benchmark report.
    std::uint32_t candidates_evaluated = 0;
    // Pairs of paths that were swept. Most pairs are shown clear without a sweep and are not
    // counted, so this is a measure of work, not of how many bodies were looked at.
    std::uint32_t pair_checks = 0;
};

struct GroupReport {
    Id id = no_id;
    std::uint32_t members = 0;    // agents naming this group, every flight state
    std::uint32_t guided = 0;     // of those, the ones that received an order
    // Guided members inside the ArrivalPolicy for its hold_time, and members locked in a socket,
    // unless their command is Withdraw.
    std::uint32_t arrived = 0;
    std::uint32_t waiting = 0;
    std::uint32_t blocked = 0;
    std::uint32_t conflicts = 0;
    // Every guided and every locked member has arrived, there is at least one of them, and
    // unmatched and required_missing are 0. False for a group with no guided and no locked member.
    bool ready = false;
    bool target_missing = false;
    bool target_stale = false;
    // A member is Blocked by something on the route or in the corridor.
    bool corridor_blocked = false;
    // The route is not being flown as given and the library cannot solve it locally: a
    // detour leaves the corridor or chains past Config::routing.max_detour_passes, a member
    // is outside the corridor of its run, a goal cannot be held where it is (Reason::
    // GoalInsideKeepOut), or members stay Blocked. The host must supply a new route or
    // target. Only members that have not arrived raise it; never true together with ready.
    bool needs_new_route = false;
    Entity blocking_kind = Entity::None;  // what blocks, for either flag above
    Id blocking_id = no_id;
    double progress = 0;   // 0..1: 1 - mean remaining distance / mean leg length
    double remaining = 0;  // m, mean distance of guided members to their slots
    double spread = 0;     // m, largest distance of a member from the members' centroid
    std::uint32_t waypoint_index = 0;  // route position of the least advanced guided member
    // Release B: members with docking.seeking that have no docking.socket. (Who is missing where,
    // and why, is what assign() reports.) A member with a socket counts as arrived while it is
    // Phase::ReadyToLatch or locked, and not before.
    std::uint32_t unmatched = 0;
    // Release B: the crew is not complete. Of the owners that a member is committed to (command
    // Approach) or locked in, the required sockets in which nobody is locked and for which nobody
    // is ReadyToLatch. Whose member that would be does not matter.
    std::uint32_t required_missing = 0;
};

struct Event {
    EventKind kind = EventKind::Appeared;
    Id agent = no_id;
    Id from_group = no_id;
    Id to_group = no_id;

    constexpr bool operator==(const Event&) const = default;
};

}  // namespace flightweave
