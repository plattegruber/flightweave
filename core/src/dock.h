// Internal, release B. Module "dock": the life of a docking. Who has to do with which socket, how
// far he has come, whose turn it is, and where he waits. docs/design-b.md section 6 has the state
// table; this module and the entry in select_dock() are the whole of it.
//
// ORDER OF CALLS in step(); nothing is called for a snapshot without sockets and without docks in
// Memory, which is what keeps release A's decisions bit for bit:
//   phase 3   resolve_sockets
//   phase 5   resolve_docks, grant_corridors, dock_targets; before give_way
//             then for every agent apply_give_way .. as before; an agent Inside or Leaving gets
//             give_way = {} and, with an Approach plan, World::contingency = approach_remainder()
//             and World::intent = approach_intent()
//   phase 7   select_dock() first, select() if it says no
//   phase 8   finish_docks before the orders; approach_order() and dock_order() after
//             make_order(); commit_plan() as it is; release_clear() for locked agents
//   phase 9   keep_docks
// give_way, route_peek, preferred_velocity and select are bracketed by look_at_owner() and
// look_away_from_owner().
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/guidance.h"
#include "flightweave/memory.h"
#include "flightweave/snapshot.h"
#include "model.h"

namespace flightweave::detail {

// Inside or Leaving: in the corridor.
bool in_corridor(const DockMemory& memory);

// Sockets by ascending id (`order` from order_by_id): owner by find_contact, `locked` the
// Excluded agent whose docking.socket names it. An owner older than
// Config::routing.max_target_age counts as gone for whoever is outside; resolve_docks sees to
// that.
void resolve_sockets(const Snapshot& snapshot, std::span<const std::uint32_t> order,
                     std::span<const AgentView> agents, std::span<const ContactView> contacts,
                     std::span<SocketView> out);

// One DockView and one DockMemory for every agent, by ascending id, that is not Excluded and
//   was in a corridor at the last tick, or has command Approach, or names a socket whose
//   funnel its shoe is in, nearer to the owner than S, whatever the command and whatever
//   Memory says (just unlocked, or Memory was reset): stage Inside.
// Sets AgentView::dock; returns the number. An agent that has a dock in `previous` and command
// other than Approach begins a new leg (membership.h, begin_leg).
// In three passes over the agents: who has a dock, with which socket, shape and owner, and who is
// in a corridor (S here is still that of the proxy and the other sockets alone); then
// measure_owners(); then reasons, stages and bias.
//   The socket it is about: the one in Memory while in the corridor, else docking.socket.
//   Outside, a change of socket starts a blank DockMemory with waiting_since = tick.
//   The shape: remembered while in the corridor. If the snapshot has other numbers for that
//   socket it has moved: DockView::socket = npos, and it leaves by the old ones. Outside: from
//   the snapshot, and copied into the memory.
//   The owner: owner_state(), or if it is gone while in the corridor, the remembered one advanced
//   by the ticks that have passed.
//   uncertainty = motion_uncertainty + pilot_uncertainty * contingency brake.
//   reason, the first that applies (`wanted` is "none"):
//     Withdrawing       command other than Approach, or another socket named while in a corridor
//     SocketMissing     socket or owner not in the snapshot, or the owner's track is too old
//     SocketTaken       not Open, or another agent is locked in it
//     CannotDock        turn_rate or turn_acceleration not > 0
//     ControlLost       not guided
//     SpinTooFast       |w| > turn_share * turn_rate
//     OwnerManoeuvring  |acceleration| + |angular_acceleration| S > motion_uncertainty
//     StagingTooClose   Socket::staging > 0, and the centre distance there is less than
//                       full_radius + radius + min_surface_gap + tracking_tolerance + margin +
//                       comfort_margin + 0.1 |w| S
//   In the corridor then:
//     Inside -> Leaving   not wanted; or nearer than S and funnel_room < 0 or angle_error >
//                         attitude_envelope: OffApproach
//     Leaving -> Inside   wanted, depth >= 1 m, side at most half of what the funnel allows,
//                         angle_error <= entry_angle; until then OffApproach
//   and the bias, if the last tick's plan was an Approach plan and one tick has passed: with
//   seen = (v - AgentMemory::planned_velocity) / dt - (V - V at the last tick) / dt,
//   bias += 0.1 (seen - bias), shortened to `uncertainty`.
std::uint32_t resolve_docks(const World& world, const Memory& previous,
                            std::span<AgentView> agents, std::span<ContactView> contacts,
                            std::span<DockView> docks, std::span<DockMemory> memory);

// The owner's size. With reach(j, a) = |seat_origin(socket j, control point of a)| + radius of a:
//   grown_radius of a contact   max(proxy radius, reach(j, a)) over its sockets j and the agents a
//                               locked in j, in the corridor of j, or with command Approach for j
//   full_radius of a dock       max(proxy radius, reach(k, self)) over the owner's OTHER sockets
//                               k, filled or not; and reach(j, a) for every other agent a that
//                               counts above, its own socket included. While in the corridor
//                               never less than the remembered one.
// Then S = full_radius + radius + min_surface_gap + tracking_tolerance + margin,
//   staging_depth   depth_at_distance(full_radius + radius + staging_gap), or Socket::staging
//   waiting_radius  |s + n x|, x = max(staging_depth, 2 depth_at_distance(S)) + past,
//                   past = 2 radius + min_surface_gap + 2 tracking_tolerance + waiting_distance
//                   (a retreat gathers speed up to S and needs as much again to stop: it ends at
//                   about twice the depth of S)
// Writes these into the docks, plain_radius, plain_spheres and grown_radius into the contacts,
// and leaves the contacts as look_away_from_owner() does.
void measure_owners(const World& world, std::span<ContactView> contacts,
                    std::span<DockView> docks, std::span<DockMemory> memory);

// The owner as this agent sees it: radius full_radius; and as everybody else does: grown_radius.
// In both, sphere_count is 0 (one sphere) if the radius is more than plain_radius.
void look_at_owner(std::span<ContactView> contacts, const DockView& dock);
void look_away_from_owner(std::span<ContactView> contacts, const DockView& dock);

// Whose turn it is, from the state the tick began with, in two passes over the docks. Two docks
// SHARE a corridor if they name the same socket or the same Socket::corridor other than no_id. i
// is BEFORE j by higher priority, then earlier waiting_since, then lower id.
//   1. front is taken back: in the corridor; not wanted for SocketTaken, SocketMissing,
//      CannotDock, StagingTooClose or SpinTooFast; somebody is in a shared corridor; not guided.
//      And after turn_time in stage Staged, if at the same owner somebody is in a corridor, or
//      somebody wanted shares its corridor, or another front is Staged and before it: then
//      stepped_back = true, front_since = waiting_since = tick, stage Transit.
//   2. front is given to a guided agent outside, with no reason or OwnerManoeuvring, that has not
//      stepped back within turn_time, if nobody who shares its corridor is in it, is front, or is
//      eligible in the same way and before it. Who is refused gets wanted = false and the reason
//      SocketTaken if what stands in its way names the same socket, else CorridorTaken.
void grant_corridors(const World& world);

// Where the agent is sent, in place of its slot: AgentView::target (status Valid, has_goal,
// rest_velocity V, anchor the owner), with arm = 0, point = position and group = npos, because
// the BODY ORIGIN keeps station while the body turns.
//   in the corridor or front   o + R (s + n xi), xi the staging depth (in the corridor its own),
//                              velocity V + w x r, acceleration w x (w x r)
//   waiting                    o + waiting_direction * (waiting_radius + rank * berth), velocity
//                              V; rank = agents waiting at the same owner that are before it,
//                              berth = 2 radius + min_surface_gap + 2 tracking_tolerance +
//                              comfort_margin. The direction is taken once, when it begins to
//                              wait: from the centre to where it is (the axis, if it is within 1
//                              m of the centre).
// If |station| changed: DockMemory::station and begin_leg(). SocketMissing outside: status
// MissingTarget. An agent outside with command Withdraw, no group and a socket whose owner is
// there: no goal, rest_velocity V.
void dock_targets(const World& world, std::span<AgentView> agents);

// After phase 7: the owner's state into the memory; `capturing` = Inside, wanted and in_tolerance;
// capture_since = the first tick of it; ready = capturing for capture.hold_time (1e-9 s allowed).
void finish_docks(const World& world);

// On an order of an agent with a dock, whatever its kind: socket, has_orientation,
// angular_velocity = w, orientation = R Q advanced by the latency; the control point 0 unless it
// is Approach. Outside the corridor phase Staging, or Align when Staged. DockView::reason, if
// there is one and the order's status is no worse than Waiting: reason, with status MissingTarget
// for SocketMissing, Valid for Aligning and Withdrawing, else Waiting. Without one an Approach
// order has reason None.
void dock_order(const World& world, const DockView& dock, const DockMemory& memory,
                Guidance& order);

// Which entries of `memory` go into the next tick; closes the gaps and returns how many. One that
// is Leaving with a plan whose retreat_time is 0 is outside for good (retreat.h, the plain plan):
// dropped, or with command Approach a blank one in Transit for docking.socket.
std::uint32_t keep_docks(const World& world, std::span<DockMemory> memory);

}  // namespace flightweave::detail
