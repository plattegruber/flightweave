// Module "diagnostics": group reports, the tick tally and the per-agent debug records.
//
// Everything here is read-only bookkeeping over values the tick computed anyway. The only
// state it writes is GroupMemory's report latches (ready, needs_new_route, blocked_since,
// has_blocked), and nothing in the decision path reads those: turning reports or debug
// records on or off cannot change an order.
#include "diagnostics.h"

#include <cstddef>

#include "canonical.h"
#include "dock.h"
#include "planning_limits.h"

namespace flightweave::detail {

namespace {

constexpr std::uint8_t stage_blocked = 4;  // AgentMemory::stall_stage of Status::Blocked

double clamp01(double value) {
    if (!(value > 0)) return 0;
    return value < 1 ? value : 1;
}

bool same_sides(const AgentMemory& a, const AgentMemory& b) {
    if (a.side_count != b.side_count) return false;
    const std::size_t count = a.side_count < max_side_entries ? a.side_count : max_side_entries;
    for (std::size_t k = 0; k < count; ++k) {
        const PassingSide& x = a.sides[k];
        const PassingSide& y = b.sides[k];
        // last_needed moves every tick an encounter is live; it is not a change of side.
        if (x.kind != y.kind || x.other != y.other || !(x.side == y.side) ||
            x.flipped != y.flipped) {
            return false;
        }
    }
    return true;
}

// Release B: is there a guided agent that is ready to be latched in this socket?
bool has_ready_agent(std::span<const Guidance> orders, Id socket) {
    for (const Guidance& order : orders) {
        if (order.phase == Phase::ReadyToLatch && order.socket == socket) return true;
    }
    return false;
}

// Is a member of this group committed to a socket of `owner`, or locked in one?
bool has_member_at(const World& world, Id group, Id owner) {
    for (const AgentView& agent : world.agents) {
        const Docking& say = agent.in->docking;
        if (agent.in->group != group || say.socket == no_id) continue;
        if (agent.in->state != FlightState::Excluded && say.command != DockingCommand::Approach) {
            continue;
        }
        const std::uint32_t socket = find_socket(world.sockets, say.socket);
        if (socket != npos && world.sockets[socket].in->owner == owner) return true;
    }
    return false;
}

// The required sockets nobody is in or ready for, at the owners this group has to do with.
std::uint32_t required_missing(const World& world, std::span<const Guidance> orders, Id group) {
    std::uint32_t missing = 0;
    for (const SocketView& socket : world.sockets) {
        if (socket.in->required && socket.locked == npos &&
            !has_ready_agent(orders, socket.in->id) &&
            has_member_at(world, group, socket.in->owner)) {
            ++missing;
        }
    }
    return missing;
}

}  // namespace

void fill_group_reports(const World& world, std::span<const Preference> preferences,
                        std::span<const Guidance> orders, std::span<GroupMemory> group_memory,
                        std::span<GroupReport> reports) {
    const std::size_t group_count =
        reports.size() < world.groups.size() ? reports.size() : world.groups.size();
    const std::size_t agent_count = world.agents.size();
    const double blocked_after = world.config != nullptr ? world.config->progress.blocked_after : 0;

    // Groups outside, agents inside: every count and every sum of one group is taken over
    // its members in ascending id, whatever the other groups hold.
    for (std::size_t g = 0; g < group_count; ++g) {
        const GroupView& group = world.groups[g];
        GroupReport report;
        report.id = group.in != nullptr ? group.in->id : no_id;
        report.target_missing = group.target_status == Status::MissingTarget;
        report.target_stale = group.target_status == Status::StaleTarget;

        bool any_blocked = false;       // a guided member is Blocked (status or stall stage)
        bool any_route_flag = false;    // a guided member's preference asks for a new route
        bool any_stalled = false;       // a guided member is anywhere on the stall ladder
        bool have_responsible = false;  // the lowest id member behind either flag was seen
        Named responsible{};
        std::uint32_t with_goal = 0;
        double remaining_sum = 0;
        double leg_sum = 0;
        double spread = 0;
        bool have_waypoint = false;
        std::uint32_t waypoint = 0;
        std::uint32_t locked = 0;

        for (std::size_t i = 0; i < agent_count; ++i) {
            const AgentView& agent = world.agents[i];
            // One with a dock flies for its socket and not for its slot (dock.h, dock_targets),
            // but it is a member still.
            const bool docking = agent.dock != npos;
            if (docking ? agent.in->group != report.id || report.id == no_id : agent.group != g) {
                continue;
            }
            ++report.members;
            if (agent.in != nullptr) {
                const Docking& say = agent.in->docking;
                if (say.seeking && say.socket == no_id) ++report.unmatched;
                if (agent.in->state == FlightState::Excluded && say.socket != no_id) {
                    ++locked;
                    if (say.command != DockingCommand::Withdraw) ++report.arrived;
                }
            }

            // Spread is about the centroid resolve computed, which is over the members that
            // are bodies; an Excluded member has no geometry of its own.
            if (agent.body) {
                const double distance = length(agent.position - group.centroid);
                if (distance > spread) spread = distance;
            }

            if (i >= orders.size() || orders[i].kind == OrderKind::None) continue;
            const Guidance& order = orders[i];
            ++report.guided;

            const AgentMemory* memory = i < world.memory.size() ? &world.memory[i] : nullptr;
            const Preference* preference = i < preferences.size() ? &preferences[i] : nullptr;

            // Release B: in the corridor or on the way to it nobody has arrived, but who is ready.
            const bool arrived = docking ? order.phase == Phase::ReadyToLatch
                                         : memory != nullptr && memory->arrived;
            if (arrived) ++report.arrived;
            if (order.status == Status::Waiting) ++report.waiting;
            if (order.status == Status::Blocked) ++report.blocked;
            if (order.status == Status::UnavoidableConflict) ++report.conflicts;

            // A conflict outranks Blocked in the order's status; the ladder still says so.
            const bool blocked = order.status == Status::Blocked ||
                                 (memory != nullptr && memory->stall_stage >= stage_blocked);
            const bool stalled = blocked || (memory != nullptr && memory->stall_stage > 0);
            // A member that has arrived asks for no new route, whatever its preference says
            // about where it stands. A goal inside a detour radius that can be held counts
            // only once the member has stalled short of it.
            const bool route_flag =
                    preference != nullptr && !arrived &&
                    (preference->route_blocked || preference->goal_inside_keep_out ||
                     (stalled && preference->goal_near_obstacle));
            any_blocked = any_blocked || blocked;
            any_route_flag = any_route_flag || route_flag;
            any_stalled = any_stalled || stalled;

            if ((blocked || route_flag) && !have_responsible) {
                have_responsible = true;
                if (route_flag) responsible = name_of(world, preference->route_blocker);
                if (responsible.kind == Entity::None && order.limiting_kind != Entity::None) {
                    responsible = {order.limiting_kind, order.limiting_id};
                }
                if (responsible.kind == Entity::None && memory != nullptr &&
                    memory->limiter_kind != Entity::None) {
                    responsible = {memory->limiter_kind, memory->limiter_id};
                }
            }

            // Progress along the leg, over the members that have somewhere to go.
            if (agent.target.status == Status::Valid && agent.target.has_goal) {
                const double distance = length(agent.target.position - agent.point);
                double leg = memory != nullptr ? memory->leg_length : 0;
                if (!(leg > distance)) leg = distance;  // the leg is the longest distance seen
                remaining_sum += distance;
                leg_sum += leg;
                ++with_goal;
            }

            if (memory != nullptr && (!have_waypoint || memory->waypoint_index < waypoint)) {
                waypoint = memory->waypoint_index;
                have_waypoint = true;
            }
        }

        if (!world.sockets.empty()) {
            report.required_missing = required_missing(world, orders, report.id);
        }
        report.ready = report.guided + locked > 0 && report.arrived == report.guided + locked &&
                       report.unmatched == 0 && report.required_missing == 0;
        report.corridor_blocked = any_blocked;
        report.spread = spread;
        report.waypoint_index = have_waypoint ? waypoint : 0;
        if (with_goal > 0) {
            // Mean remaining over mean leg: the member count cancels in the ratio.
            report.remaining = remaining_sum / static_cast<double>(with_goal);
            report.progress = leg_sum > 0 ? clamp01(1.0 - remaining_sum / leg_sum) : 1.0;
        }

        // --- Latches.
        bool needs_new_route = any_route_flag;
        if (g < group_memory.size()) {
            GroupMemory& latch = group_memory[g];
            if (any_blocked) {
                if (!latch.has_blocked) {
                    latch.has_blocked = true;
                    latch.blocked_since = world.tick;
                }
                // Blocked itself already took Progress::blocked_after without progress; a
                // run of Blocked that lasts as long again is beyond what waiting solves.
                const Tick run = world.tick >= latch.blocked_since
                                     ? world.tick - latch.blocked_since : 0;
                if (static_cast<double>(run) * world.dt >= blocked_after) needs_new_route = true;
            } else {
                latch.has_blocked = false;
                latch.blocked_since = 0;
            }
            // Latched until progress resumes: once raised it stays while any guided member is
            // still on the stall ladder, and drops when none is and nothing raises it now.
            // (A new Group::revision resets GroupMemory in membership, which also clears it.)
            if (!needs_new_route && latch.needs_new_route && any_stalled) needs_new_route = true;
            // A group that is ready has arrived: there is nothing to re-plan.
            if (report.ready) needs_new_route = false;
            latch.needs_new_route = needs_new_route;
            latch.ready = report.ready;
        }
        report.needs_new_route = needs_new_route;
        if (report.corridor_blocked || report.needs_new_route) {
            report.blocking_kind = responsible.kind;
            report.blocking_id = responsible.kind != Entity::None ? responsible.id : no_id;
        }
        reports[g] = report;
    }
}

void tally(std::span<const Guidance> orders, Result& result) {
    result.guided = 0;
    result.waiting = 0;
    result.limited = 0;
    result.without_target = 0;
    result.blocked = 0;
    result.conflicts = 0;
    result.worst = Status::Valid;
    bool all_valid = true;
    for (const Guidance& order : orders) {
        // Severity is the enumerator order of Status. NoControl takes part in `worst`, so a
        // body nobody flies is visible there, but it is not a guided agent.
        if (static_cast<std::uint8_t>(order.status) > static_cast<std::uint8_t>(result.worst)) {
            result.worst = order.status;
        }
        if (order.kind == OrderKind::None) continue;
        ++result.guided;
        if (order.status != Status::Valid) all_valid = false;
        switch (order.status) {
            case Status::Waiting: ++result.waiting; break;
            case Status::LimitedAuthority: ++result.limited; break;
            case Status::StaleTarget:
            case Status::MissingTarget: ++result.without_target; break;
            case Status::Blocked: ++result.blocked; break;
            case Status::UnavoidableConflict: ++result.conflicts; break;
            case Status::Valid:
            case Status::NoControl: break;
        }
    }
    result.status = all_valid ? TickStatus::Ok : TickStatus::Degraded;
    result.committed = true;
}

AgentDebug make_debug(const World& world, std::uint32_t agent, const Preference& preference,
                      const Decision& decision, const Guidance& order,
                      const AgentMemory& previous, const AgentMemory& memory) {
    AgentDebug debug;
    debug.id = order.id;
    debug.group = memory.group;
    debug.tick = world.tick;
    debug.phase = order.phase;
    debug.status = order.status;
    debug.reason = order.reason;
    debug.order = order.kind;

    debug.goal_velocity = preference.goal_velocity;
    debug.cohesion = preference.cohesion;
    debug.alignment = preference.alignment;
    debug.separation = preference.separation;
    debug.sidestep = preference.sidestep;
    debug.preferred_velocity = preference.velocity;
    debug.cruise_speed = preference.cruise;
    debug.distance_to_slot = preference.distance;
    debug.leg_length = memory.leg_length;

    debug.selected_acceleration = decision.chosen.acceleration;
    debug.selected_velocity = decision.chosen.intent_velocity;
    debug.candidate_index = decision.chosen.index;
    debug.tier = decision.evaluation.tier;
    debug.wrong_side = decision.evaluation.wrong_side;
    debug.candidates_generated = decision.generated;
    debug.candidates_evaluated = decision.evaluated;
    debug.rejected_invariant = decision.rejected_invariant;
    debug.rejected_clean_stop = decision.rejected_clean_stop;
    debug.rejected_intent = decision.rejected_intent;
    debug.cost = decision.evaluation.cost;
    debug.authority_scale = memory.authority_scale;
    debug.tracking_error = memory.tracking_error;

    if (agent < world.agents.size() && world.agents[agent].in != nullptr) {
        const AgentView& view = world.agents[agent];
        debug.id = view.in->id;
        debug.group = view.in->group;
        // What the preferred manoeuvre asks for before any clamp (candidates.h, index 1):
        // the feedforward plus the velocity error closed over the response time.
        Vec3 request = preference.feedforward;
        if (preference.response_time > 0) {
            request = request + (preference.velocity - view.velocity) *
                                    (1.0 / preference.response_time);
        }
        debug.requested_acceleration = length(request);
        // ... and what planning allows along it: the Safety fraction of the attainable
        // acceleration in that direction, at the authority scale in force.
        const Vec3 direction = normalized(request);
        if (world.config != nullptr && length_squared(direction) > 0) {
            debug.attainable_acceleration =
                world.config->safety.acceleration_fraction *
                attainable_acceleration(*view.in, view.planning.scale, direction,
                                        normalized(view.velocity - view.rest_velocity));
        } else {
            debug.attainable_acceleration = view.planning.acceleration;
        }
    }

    // --- What limits it. The limiter is the body that turned the preferred manoeuvre down
    // when one did; otherwise the body nearest to the chosen one.
    const bool preferred_failed = decision.preferred.failed != Check::None &&
                                  decision.preferred.limiter.kind != Entity::None;
    const Evaluation& limiting = preferred_failed ? decision.preferred : decision.evaluation;
    Named limiter = name_of(world, limiting.limiter);
    if (limiter.kind == Entity::None && order.limiting_kind != Entity::None) {
        limiter = {order.limiting_kind, order.limiting_id};
    }
    debug.limiter_kind = limiter.kind;
    debug.limiter_id = limiter.id;
    debug.limiter_check = decision.preferred.failed;
    debug.preferred_closest_time = decision.preferred.closest_time;
    debug.preferred_closest_gap = decision.preferred.closest_gap;
    debug.selected_closest_time = decision.evaluation.closest_time;
    debug.selected_closest_gap = decision.evaluation.closest_gap;
    debug.required_gap = limiting.required_gap;

    // --- Latches.
    if (limiter.kind != Entity::None) {
        const std::size_t count =
            memory.side_count < max_side_entries ? memory.side_count : max_side_entries;
        for (std::size_t k = 0; k < count; ++k) {
            const PassingSide& side = memory.sides[k];
            if (side.kind == limiter.kind && side.other == limiter.id) {
                debug.pass_kind = side.kind;
                debug.pass_other = side.other;
                debug.pass_side = side.side;
                break;
            }
        }
    }
    debug.detour_obstacle = memory.detour_obstacle;
    debug.detour_normal = memory.detour_normal;
    debug.waypoint_index = memory.waypoint_index;
    debug.stall_stage = memory.stall_stage;
    // The ladder's own clock; it only runs for an agent that is on the ladder.
    debug.stalled_for = memory.stall_stage > 0 && world.tick >= memory.progress_tick
                            ? static_cast<double>(world.tick - memory.progress_tick) * world.dt
                            : 0.0;

    debug.speed_factor = preference.traits.speed_factor;
    debug.response_factor = preference.traits.response_factor;
    debug.spacing_factor = preference.traits.spacing_factor;
    debug.lane_offset = preference.traits.lane_offset;

    // --- What differs from the previous tick.
    std::uint32_t bits = 0;
    if (previous.order != memory.order) bits |= changed::order_kind;
    if (previous.candidate_index != memory.candidate_index) bits |= changed::candidate;
    if (previous.limiter_kind != memory.limiter_kind || previous.limiter_id != memory.limiter_id) {
        bits |= changed::limiter;
    }
    if (!same_sides(previous, memory)) bits |= changed::passing_side;
    if (previous.detour_obstacle != memory.detour_obstacle ||
        !(previous.detour_normal == memory.detour_normal)) {
        bits |= changed::detour;
    }
    if (previous.phase != memory.phase) bits |= changed::phase;
    if (previous.status != memory.status) bits |= changed::status;
    if (previous.group != memory.group) bits |= changed::group;
    if (!(previous.rest_velocity == memory.rest_velocity)) bits |= changed::rest_velocity;
    debug.changed = bits;

    // --- Release B: the shoe against the socket.
    if (agent < world.agents.size() && world.agents[agent].dock != npos) {
        const std::uint32_t index = world.agents[agent].dock;
        const DockView& dock = world.docks[index];
        const DockMemory& docking = world.dock_memory[index];
        debug.socket = docking.socket;
        if (in_corridor(docking) || dock.reason != Reason::SocketMissing) {
            debug.depth = dock.shoe.depth;
            debug.side = dock.shoe.side;
            debug.closing = dock.shoe.closing;
            debug.speed_error = dock.shoe.speed_error;
            debug.angle_error = dock.shoe.angle_error;
            debug.rate_error = dock.shoe.rate_error;
        }
        if (in_corridor(docking)) {
            debug.retreat_margin = dock.retreat_margin;
            debug.retreat_time = docking.retreat_time;
        }
    }
    return debug;
}

}  // namespace flightweave::detail
