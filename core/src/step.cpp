// Module "step": the entry point, which only orchestrates the other modules.
//
// THE PIPELINE (docs/design.md, "One tick"). Steps 1 and 2 have no effects beyond scratch
// arrays that no report lives in; after step 2 the tick is certain to commit. "Ascending id"
// loops may not read anything another agent wrote in the same step, so their order cannot
// matter; only step 7 is sequential by design.
//
//   1. Reject early        previous and next the same object (the one problem validation
//                          cannot see); it is named first, ahead of anything else.
//   2. Validate            WorkspaceAccess::layout for required_limits(); check_snapshot
//                          (clock, config, memory, capacity and storage, ids, entities),
//                          which also leaves the id order in the arena. Any problem:
//                          next = previous, return the first.
//   3. Resolve             resolve_contacts, resolve_agents, resolve_groups, link_groups;
//                          resolve_sockets.
//   4. Membership          reconcile_agents into next.agents, reconcile_groups into
//                          next.groups; events.
//   5. Per agent, ascending id:
//                          update_authority, resolve_target, the rest velocity already
//                          certified (memory's if it has a plan, else the target's, else the
//                          present velocity), planning_limits. Then who has to do with a
//                          socket: resolve_docks, grant_corridors, dock_targets (dock.h).
//                          Then give_way (or make_room beside a docking, or refuge beside
//                          the owner of its socket) for every agent
//                          (from the state the tick began with), and per agent again:
//                          apply_give_way, remainder_path and remainder_intent into
//                          World::contingency / intent (approach_remainder and
//                          approach_intent for one in a corridor); update_stall. Last,
//                          ask_for_room for whoever wants into a corridor.
//   6. Per guided agent, ascending id:
//                          preferred_velocity (snapshot states and own latches only); for
//                          one that has no plan yet, first_intent into World::intent.
//                          Then path_bounds of every body's two paths.
//   7. Per guided agent, in decision_order:
//                          select_dock for one with a socket; if that says no, and for
//                          everybody else, select (collect_bodies, generate_candidates,
//                          evaluate); either replaces the agent's paths in the World with the
//                          chosen ones.
//   8. Per agent, ascending id:
//                          update_arrival; make_order or no_control_order into output[k];
//                          commit_plan or clear_plan. finish_docks before, and
//                          grant_releases for the locked ones after.
//   9. Reports             fill_group_reports, tally, debug records (make_debug) into the
//                          sink, WorkspaceAccess::publish; write next's header (started,
//                          tick, dt, seed, frame_revision, counts); keep_docks.
//
// Everything about sockets (release B) is skipped when there are neither sockets, nor agents that
// name one, nor dockings in Memory. Without them a tick is release A's, bit for bit.
#include "flightweave/step.h"

#include <cstddef>
#include <cstdint>
#include <span>

#include "approach.h"
#include "arena.h"
#include "bounds.h"
#include "canonical.h"
#include "checks.h"
#include "diagnostics.h"
#include "dock.h"
#include "dodge.h"
#include "giveway.h"
#include "membership.h"
#include "model.h"
#include "orders.h"
#include "path.h"
#include "planning_limits.h"
#include "preferred.h"
#include "progress.h"
#include "resolve.h"
#include "room.h"
#include "select.h"

namespace flightweave {
namespace {

using detail::AgentView;
using detail::Arena;
using detail::Decision;
using detail::GiveWay;
using detail::GroupView;
using detail::Preference;
using detail::World;

std::uint32_t saturate(std::uint64_t value) {
    const std::uint64_t top = ~std::uint32_t{0};
    return static_cast<std::uint32_t>(value < top ? value : top);
}

Result rejected(const Snapshot& world, const Validation& found, bool aliased) {
    Result result;
    result.tick = world.clock.tick;
    result.committed = false;
    result.required = found.required;
    result.required_workspace_bytes = found.required_workspace_bytes;
    result.required_output = found.required_output;
    if (aliased) {
        result.status = TickStatus::InvalidInput;
        result.problem = Problem::MemoryAliased;
        result.offending_kind = Entity::Memory;
        result.offending_id = no_id;
        result.problem_count = found.count + 1;
        return result;
    }
    result.status = found.status();
    result.problem = found.problems[0].problem;
    result.offending_kind = found.problems[0].entity;
    result.offending_id = found.problems[0].id;
    result.problem_count = found.count;
    return result;
}

}  // namespace

Result step(const Snapshot& world, const Config& config, const Memory& previous, Memory& next,
            Workspace& scratch, std::span<Guidance> output) {
    // --- 1, 2. Reject early; validate. Nothing but id-order scratch is written here.
    const bool aliased = &previous == &next;
    const Limits needed = detail::required_limits(world, previous);
    Arena arena;
    const bool laid_out = detail::WorkspaceAccess::layout(scratch, needed, arena);
    const std::size_t agent_count = world.agents.size();
    const std::size_t group_count = world.groups.size();
    const std::size_t contact_count = world.contacts.size();

    Validation found;
    if (laid_out) {
        detail::check_snapshot(world, config, previous, &scratch, output.size(),
                               arena.agent_order.first(agent_count),
                               arena.group_order.first(group_count),
                               arena.contact_order.first(contact_count), found,
                               detail::Thoroughness::Exact, arena.socket_order);
    } else {
        // No scratch to sort ids in, and the tick is rejected for capacity already. An
        // array far beyond the capacity is not paid for with the square of its length.
        detail::check_snapshot(world, config, previous, &scratch, output.size(), {}, {}, {},
                               found, detail::Thoroughness::Bounded);
    }
    if (aliased || !found.ok() || !laid_out) {
        if (!aliased) {
            next = previous;
        }
        if (!aliased && found.ok()) {
            // Cannot happen: a workspace that validation accepts can be laid out. Refuse
            // rather than run without storage.
            detail::report(found, Problem::WorkspaceTooSmall, Entity::Workspace, no_id);
        }
        return rejected(world, found, aliased);
    }

    // --- The tick commits from here on.
    const std::span<const std::uint32_t> agent_order = arena.agent_order.first(agent_count);
    const std::span<const std::uint32_t> group_order = arena.group_order.first(group_count);
    const std::span<const std::uint32_t> contact_order =
            arena.contact_order.first(contact_count);
    const std::span<AgentView> agents = arena.agents.first(agent_count);
    const std::span<GroupView> groups = arena.groups.first(group_count);
    const std::span<detail::ContactView> contacts = arena.contacts.first(contact_count);
    const std::span<Preference> preferences = arena.preferences.first(agent_count);
    const std::span<Decision> decisions = arena.decisions.first(agent_count);
    const std::span<Guidance> orders = output.first(agent_count);

    const Tick tick = world.clock.tick;
    const double dt = world.clock.dt;
    const std::uint64_t seed = world.clock.seed;

    // --- 3. Resolve.
    detail::resolve_contacts(world, contact_order, contacts);
    detail::resolve_agents(world, agent_order, agents);
    detail::resolve_groups(world, config, group_order, agents, contacts, groups);
    detail::link_groups(agents, groups);

    // --- 4. Membership. Carried memory goes straight into `next`.
    next.version = memory_version;
    const std::span<AgentMemory> memory(next.agents.data(), agent_count);
    const std::span<GroupMemory> group_memory(next.groups.data(), group_count);
    std::uint32_t event_count =
            detail::reconcile_agents(previous, agents, groups, seed, memory, arena.events);
    event_count = detail::reconcile_groups(previous, groups, group_memory, arena.events,
                                           event_count);

    World model;
    model.snapshot = &world;
    model.config = &config;
    model.tick = tick;
    model.dt = dt;
    model.seed = seed;
    model.fresh = !previous.started;
    model.elapsed_ticks =
            model.fresh || tick <= previous.tick ? 1u : saturate(tick - previous.tick);
    model.agents = agents;
    model.contacts = contacts;
    model.groups = groups;
    model.memory = memory;
    model.contingency = arena.contingency.first(agent_count);
    model.intent = arena.intent.first(agent_count);
    model.contingency_bounds = arena.contingency_bounds.first(agent_count);
    model.intent_bounds = arena.intent_bounds.first(agent_count);
    model.decided = arena.decided.first(agent_count);
    model.proxy_spheres = world.proxy_spheres;
    model.sphere_scratch = arena.spheres;

    const bool docking = !world.sockets.empty() || !arena.docks.empty();
    if (docking) {
        detail::resolve_sockets(world, arena.socket_order, agents, contacts, arena.sockets);
        model.sockets = arena.sockets;
    }

    // --- 5. Per agent: feedback, target, limits, what is left of the last plan, stall ladder.
    for (std::size_t k = 0; k < agent_count; ++k) {
        AgentView& agent = agents[k];
        AgentMemory& mine = memory[k];
        if (agent.guided) {
            detail::update_authority(agent, mine, config, tick, model.elapsed_ticks, dt);
        }
        const GroupView* group = agent.group != detail::npos ? &groups[agent.group] : nullptr;
        agent.target = detail::resolve_target(agent, group, mine, seed);
        if (!agent.guided) {
            agent.rest_velocity = agent.velocity;
        } else if (mine.has_plan) {
            agent.rest_velocity = mine.rest_velocity;
        } else if (agent.target.status == Status::Valid) {
            agent.rest_velocity = agent.target.rest_velocity;
        } else {
            agent.rest_velocity = agent.velocity;
        }
        if (agent.guided) {
            agent.planning =
                    detail::planning_limits(*agent.in, mine, config, dt, world.clock.snapshot_age,
                                            agent.velocity - agent.rest_velocity);
            // A plan certified with more brake than the body has now is flown, and from here
            // on predicted and re-issued, with the brake it has.
            detail::limit_plan_brake(agent.planning, mine);
        }
    }
    // Who has to do with a socket, whose turn it is, and where they are sent instead of to their
    // slots.
    next.dock_count = 0;
    if (docking) {
        const std::span<DockMemory> dock_memory(next.docks.data(), arena.docks.size());
        const std::uint32_t docks =
                detail::resolve_docks(model, previous, agents, contacts, arena.docks, dock_memory);
        model.docks = arena.docks.first(docks);
        model.dock_memory = dock_memory.first(docks);
        detail::grant_corridors(model);
        detail::dock_targets(model, agents);
        for (const detail::DockView& dock : model.docks) {
            AgentView& agent = agents[dock.agent];
            if (agent.guided) {
                // As limit_plan_brake above.
                detail::limit_plan_retreat(agent.planning, model.dock_memory[agent.dock]);
            }
            if (agent.guided && !memory[dock.agent].has_plan &&
                agent.target.status == Status::Valid) {
                agent.rest_velocity = agent.target.rest_velocity;
            }
        }
    }
    // An agent with a dock sees the owner of its socket without itself in it (dock.h). Everything
    // that decides for it as for an ordinary agent is asked between these two.
    const auto look = [&](std::size_t k) {
        if (agents[k].dock != detail::npos) {
            detail::look_at_owner(contacts, model.docks[agents[k].dock]);
        }
    };
    const auto look_away = [&](std::size_t k) {
        if (agents[k].dock != detail::npos) {
            detail::look_away_from_owner(contacts, model.docks[agents[k].dock]);
        }
    };
    const auto inside = [&](std::size_t k) {
        return agents[k].dock != detail::npos &&
               detail::in_corridor(model.dock_memory[agents[k].dock]);
    };

    // Stations that have to be given up for a body that will not go round them. Decided for
    // everyone from the state the tick began with, then applied, so that no agent's answer
    // depends on another's.
    // (The decision order is not needed before phase 7: its array holds the movers here.)
    const std::span<const std::uint32_t> movers =
            detail::list_movers(model, arena.decision_order.first(agent_count));
    // Out of the room a docking needs, though, one after the other: two are not sent to one place.
    const detail::Rooms rooms = docking ? detail::collect_rooms(model) : detail::Rooms{};
    for (std::size_t k = 0; k < agent_count; ++k) {
        const std::uint32_t index = static_cast<std::uint32_t>(k);
        look(k);
        agents[k].give_way = detail::give_way(model, index, movers);
        look_away(k);
        const detail::BodyRef by = agents[k].give_way.body;
        if (docking && (!agents[k].give_way.active ||
                        (by.kind == Entity::Contact && detail::has_sockets(model, by.index)))) {
            const detail::GiveWay room = detail::make_room(model, rooms, index);
            if (room.active) {
                agents[k].give_way = room;
            }
        }
        if ((agents[k].dock != detail::npos && !inside(k)) || agents[k].beside != detail::npos) {
            agents[k].give_way = detail::refuge(model, index);
        }
    }
    for (std::size_t k = 0; k < agent_count; ++k) {
        AgentView& agent = agents[k];
        AgentMemory& mine = memory[k];
        if (inside(k)) {
            agent.give_way = GiveWay{};
        }
        detail::apply_give_way(agent, mine);
        if (inside(k) && agent.guided) {
            detail::DockView& dock = model.docks[agent.dock];
            const DockMemory& corridor = model.dock_memory[agent.dock];
            const bool approaches = mine.has_plan && mine.order == OrderKind::Approach;
            if (approaches) {
                const detail::Retreat left =
                        detail::approach_remainder(model, dock, corridor, mine);
                model.contingency[k] = left.path;
                dock.astray = left.astray;
            } else {
                model.contingency[k] = detail::first_way_out(model, dock);
            }
            model.intent[k] = detail::approach_intent(model, dock);
        } else {
            model.contingency[k] = detail::remainder_path(agent, mine, tick, dt, config);
            model.intent[k] = detail::remainder_intent(agent, mine, tick, dt, config);
        }
        model.decided[k] = 0;
        look(k);
        const detail::RouteAim aim = detail::route_peek(model, agent, mine);
        look_away(k);
        detail::notice_moved_target(agent, mine, config, model.elapsed_ticks, dt);
        detail::update_stall(agent, mine, config, tick, dt, &aim);
    }
    // Reads the stall stages of the others, so only when all are known.
    for (std::size_t k = 0; k < agent_count; ++k) {
        detail::update_stand_off(model, static_cast<std::uint32_t>(k), memory[k]);
    }
    if (docking) {
        detail::ask_for_room(model, contacts);
    }

    // --- 6. Preferences, from snapshot states only.
    for (std::size_t k = 0; k < agent_count; ++k) {
        look(k);
        preferences[k] = agents[k].guided
                                 ? detail::preferred_velocity(model, static_cast<std::uint32_t>(k),
                                                              memory[k])
                                 : Preference{};
        look_away(k);
        decisions[k] = Decision{};
        // An agent that has no plan yet announces what it would like to do, not a stop it
        // does not mean to make (path.h, first_intent). Only check N of the others reads it.
        if (agents[k].guided && !memory[k].has_plan && !inside(k)) {
            model.intent[k] = detail::first_intent(agents[k], preferences[k].velocity, dt);
        }
        model.contingency_bounds[k] = detail::path_bounds(model.contingency[k]);
        model.intent_bounds[k] = detail::path_bounds(model.intent[k]);
    }

    // --- 7. Selection, sequential in decision order.
    const std::uint32_t deciding =
            detail::decision_order(agents, arena.decision_order.first(agent_count));
    for (std::uint32_t d = 0; d < deciding; ++d) {
        const std::uint32_t k = arena.decision_order[d];
        if (agents[k].dock != detail::npos &&
            detail::select_dock(model, agents[k].dock, memory[k], arena.bodies, decisions[k])) {
            continue;
        }
        look(k);
        decisions[k] = detail::select(model, k, preferences[k], memory[k], arena.bodies);
        look_away(k);
    }
    if (docking) {
        detail::finish_docks(model);
    }

    // --- 8. Orders, arrival latches and plans.
    Result result;
    result.tick = tick;
    for (std::size_t k = 0; k < agent_count; ++k) {
        const AgentView& agent = agents[k];
        AgentMemory& mine = memory[k];
        const std::uint32_t index = static_cast<std::uint32_t>(k);
        if (!agent.guided) {
            orders[k] = detail::no_control_order(agent, tick);
            detail::clear_plan(mine);
            mine.reason = orders[k].reason;
            continue;
        }
        const Decision& decision = decisions[k];
        const ArrivalPolicy policy =
                agent.group != detail::npos ? groups[agent.group].in->arrival : ArrivalPolicy{};
        detail::update_arrival(agent, policy, decision.chosen.index == detail::candidate::hold,
                               mine, tick, dt);
        const bool derated = mine.derated && mine.derated_tick == tick;
        orders[k] = detail::make_order(model, index, preferences[k], decision, mine, derated);
        detail::commit_plan(model, index, decision, orders[k], mine);
        if (orders[k].kind == OrderKind::Approach) {
            detail::approach_schedule(model, model.docks[agent.dock], mine);
        }
        result.side_evictions += decision.side_evictions;
        result.candidates_evaluated += decision.evaluated;
        result.pair_checks += decision.pair_checks;
    }

    if (docking) {
        detail::grant_releases(model, arena.bodies, orders);
    }

    // --- 9. Reports, debug records, the Memory header.
    const std::span<GroupReport> reports = arena.reports.first(group_count);
    detail::fill_group_reports(model, preferences, orders, group_memory, reports);
    detail::tally(orders, result);
    for (const GroupReport& report : reports) {
        if (report.needs_new_route || report.corridor_blocked || report.target_missing ||
            report.target_stale) {
            result.status = TickStatus::Degraded;
        }
    }
    result.committed = true;
    result.required = found.required;
    result.required_workspace_bytes = found.required_workspace_bytes;
    result.required_output = found.required_output;
    result.guidance_count = saturate(agent_count);
    result.group_count = saturate(group_count);
    result.event_count = event_count;

    const std::span<AgentDebug> sink = detail::WorkspaceAccess::debug_sink(scratch);
    const Id only = detail::WorkspaceAccess::debug_only(scratch);
    std::uint32_t written = 0;
    std::uint32_t dropped = 0;
    if (!sink.empty()) {
        for (std::size_t k = 0; k < agent_count; ++k) {
            const Id id = agents[k].in->id;
            if (!agents[k].guided || (only != no_id && only != id)) {
                continue;
            }
            if (written >= sink.size()) {
                ++dropped;
                continue;
            }
            // The memory as it entered the tick, before membership rewrote its group.
            const std::uint32_t before = detail::find_agent_memory(previous, id);
            AgentMemory entered{};
            if (before != detail::npos) {
                entered = previous.agents[before];
            } else {
                entered.id = id;
            }
            sink[written] = detail::make_debug(model, static_cast<std::uint32_t>(k),
                                               preferences[k], decisions[k], orders[k], entered,
                                               memory[k]);
            ++written;
        }
    }
    detail::WorkspaceAccess::set_debug_counts(scratch, written, dropped);
    detail::WorkspaceAccess::publish(scratch, arena, saturate(group_count), event_count);

    next.started = true;
    next.tick = tick;
    next.dt = dt;
    next.seed = seed;
    next.frame_revision = world.clock.frame_revision;
    next.agent_count = saturate(agent_count);
    next.group_count = saturate(group_count);
    next.dock_count = detail::keep_docks(model, model.dock_memory);
    return result;
}

}  // namespace flightweave
