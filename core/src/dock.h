// Internal, release B. Module "dock": the life of a docking. Who has to do with which socket, how
// far he has come, whose turn it is, and where he waits. docs/design-b.md section 6 has the state
// table; this module and the entry in select_dock() are the whole of it.
//
// ORDER OF CALLS in step(); nothing is called for a snapshot without sockets and without docks in
// Memory, which is what keeps release A's decisions bit for bit:
//   phase 3   resolve_sockets
//   phase 5   resolve_docks, grant_corridors, dock_targets; before give_way
//             then for every agent apply_give_way .. as before, and make_room() (room.h) where that
//             has found nothing; an agent Inside or Leaving gets give_way = {} and World::intent =
//             approach_intent() and World::contingency = approach_remainder() with an Approach
//             plan, first_way_out() without one (it has just been unlocked)
//             ask_for_room() last, when every World::contingency is there
//   phase 7   select_dock() first, select() if it says no
//   phase 8   finish_docks before the orders; approach_order() and dock_order() after
//             make_order(); commit_plan() as it is; when all orders are made, grant_releases()
//   phase 9   keep_docks
// All of it also with sockets and without docks: who is locked counts for the owner's size, an
// agent beside it has to be led out (make_room), and one that is locked may ask to be let go.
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

// How far an agent docked in a socket reaches from the owner's centre:
// |seat_origin(socket, control point)| + radius. Both by index into the World.
double socket_reach(const World& world, std::uint32_t socket, std::uint32_t agent);

// The socket (index) in which agent `agent` COUNTS for the size of its owner, npos if in none: see
// measure_owners(). `docks` and `memory` are World's, which may not hold them yet.
std::uint32_t counted_socket(const World& world, std::span<const DockView> docks,
                             std::span<const DockMemory> memory, std::uint32_t agent);

// Sockets by ascending id (`order` from order_by_id): owner by find_contact, `locked` the
// Excluded agent whose docking.socket names it. An owner older than
// Config::routing.max_target_age counts as gone for whoever is outside; resolve_docks sees to
// that.
void resolve_sockets(const Snapshot& snapshot, std::span<const std::uint32_t> order,
                     std::span<const AgentView> agents, std::span<const ContactView> contacts,
                     std::span<SocketView> out);

// One DockView and one DockMemory for every agent, by ascending id, that is not Excluded and
//   was in a corridor at the last tick, or has command Approach, or names a socket whose
//   funnel its shoe is in, nearer to the owner than an ordinary agent may be (S, but with the
//   owner as large as its proxy and those locked in it make it), whatever the command and
//   whatever Memory says (just unlocked, or Memory was reset): stage Inside, at
//   Socket::approach_speed. From there to S an ordinary agent has a plan of its own, and need
//   not have a certified one in the corridor. Not a socket whose axis leads into its owner: its
//   funnel is no way out.
// Sets AgentView::dock; returns the number. An agent that has a dock in `previous` and command
// other than Approach begins a new leg (membership.h, begin_leg).
// In three passes over the agents: who has a dock, with which socket, shape and owner, and who is
// in a corridor; then
// measure_owners(); then reasons, stages and bias.
//   The socket it is about: the one in Memory while in the corridor, else docking.socket.
//   Outside, a change of socket starts a blank DockMemory with waiting_since = tick.
//   The shape: remembered while in the corridor. If the snapshot has other numbers for that
//   socket it has moved (has_moved, socket.h): DockView::socket = npos, and it leaves by the old
//   ones. Outside: from the snapshot, and copied into the memory.
//   The owner: owner_state(), or if it is gone while in the corridor, the remembered one advanced
//   by the ticks that have passed.
//   uncertainty = motion_uncertainty + pilot_uncertainty * contingency brake.
//   reason, the first that applies (`wanted` is "none"):
//     Withdrawing       command other than Approach, or another socket named while in a corridor
//     SocketMissing     socket or owner not in the snapshot, or the owner's track is too old
//     SocketTaken       not Open, or another agent is locked in it
//     CannotDock        turn_rate or turn_acceleration not > 0
//     ControlLost       not guided
//     AxisInward        s . n < 0
//     SpinTooFast       |w| > turn_share * turn_rate; or, outside, with r = |s + n
//                       staging_depth|: |w|^2 r > station_share * planning acceleration, or
//                       |w| r > station_share * speed cap
//     OwnerManoeuvring  |acceleration| + |angular_acceleration| S > motion_uncertainty
//     StagingTooClose   Socket::staging > 0, and the centre distance there is less than
//                       full_radius + radius + min_surface_gap + tracking_tolerance + margin +
//                       comfort_margin + 0.1 |w| S
//   In the corridor then:
//     Inside -> Leaving   not wanted; or funnel_room < 0, or nearer than S and angle_error >
//                         attitude_envelope: OffApproach. (Out of the funnel outside S too: there
//                         it is an ordinary agent again at once and flies to its staging point;
//                         the law of the corridor would bring it round the owner from anywhere.)
//                         Or Stalled: neither ready nor capturing,
//                         and no nearer than turn_best - approach_speed turn_time / 10 for
//                         turn_time (turn_best and turn_tick follow the depth; the clock starts at
//                         the entry, and again on every tick on which it is ready). Stalled sets
//                         stepped_back, and then it does not come back in from Leaving.
//     Leaving -> Inside   wanted, not stepped back, depth >= 1 m, side at most half of what the
//                         funnel allows, angle_error <= entry_angle; until then OffApproach. The
//                         clock starts again.
//   AxisInward, StagingTooClose and what SpinTooFast says about the staging point count outside
//   only: the socket did not move, and nobody inside goes back to the staging point. An owner that
//   spins up beyond turn_share does send away who is inside: he cannot keep turned.
//   and the bias, if the last tick's plan was an Approach plan and one tick has passed: with
//   seen = (v - AgentMemory::planned_velocity) / dt - (V - V at the last tick) / dt,
//   bias += 0.1 (seen - bias), shortened to `uncertainty`.
std::uint32_t resolve_docks(const World& world, const Memory& previous,
                            std::span<AgentView> agents, std::span<ContactView> contacts,
                            std::span<DockView> docks, std::span<DockMemory> memory);

// The owner's size. With reach(j, a) = |seat_origin(socket j, control point of a)| + radius of a.
// Who COUNTS: an agent locked in j, in the corridor of j, or with DockMemory::front and cleared
// for j. A commitment does not.
//   grown_radius of a contact   max(proxy radius, reach(j, a)) over its sockets j and the agents a
//                               that count: what everybody sees who has no dock there
//   seen_radius of a dock       the same without the agent itself: what it sees while it is
//                               outside. Its own entry must not put it in conflict with the owner
//                               it is about to touch.
//   full_radius of a dock       max(seen_radius, reach(k, self)) over the owner's OTHER sockets k,
//                               filled or not: for S and the staging point only, so that neither
//                               moves when a neighbour is latched. In the corridor never less than
//                               the remembered one.
// Then g = min_surface_gap + tracking_tolerance + margin, S = full_radius + radius + g,
//   staging_depth   depth_at_distance(full_radius + radius + staging_gap), or Socket::staging
//   waiting_radius  E + radius + r_max + min_surface_gap + 2 tracking_tolerance +
//                   waiting_distance, with E = max |s_j + n_j x_j| over EVERY socket j of the
//                   owner, for this agent and for every agent b that names j,
//                     x_j = max(staging depth, 2 depth_at_distance(full_radius + r_b + g))
//                   and r_max the largest radius among them. (A retreat gathers speed up to S and
//                   needs as much again to stop: it ends at about twice the depth of S. A deep
//                   seat on another side of the owner may end farther out than one's own.)
// Writes these into the docks, plain_radius, plain_spheres and grown_radius into the contacts,
// and leaves the contacts as look_away_from_owner() does.
void measure_owners(const World& world, std::span<ContactView> contacts,
                    std::span<DockView> docks, std::span<DockMemory> memory);

// The owner as this agent sees it: radius seen_radius; and as everybody else does: grown_radius.
// In both, sphere_count is 0 (one sphere) if the radius is more than plain_radius.
void look_at_owner(std::span<ContactView> contacts, const DockView& dock);
void look_away_from_owner(std::span<ContactView> contacts, const DockView& dock);

// The size of owner `contact` with everybody who counts but agent `agent`: what one that is locked
// or has just been let go has to get clear of. (Not its reach in the other sockets, as for one that
// comes in: that made way outs twice as long as they had to be, and withheld releases.)
double size_of_others(const World& world, std::uint32_t contact, std::uint32_t agent);

// For an agent that is locked: the dock it would have if it were let go now, as far as its way out
// needs it (socket, contact, owner, shape, seat, full_radius, keep_out), and its limits. False: its
// socket or its owner is not there, or the axis leads inward.
bool locked_dock(const World& world, std::uint32_t agent, DockView& dock, Planning& planning);

// Lets the owner grow, at the one moment of a tick at which nobody has decided yet and every
// World::contingency is what the agent will do if nothing better is found. For every dock, in
// ascending order, that is front, wanted, not cleared, and nearer to the centre than
// waiting_radius:
//   1. approach_speed is above 0: grant_corridors() has made the entry test, so that nobody is
//      moved for an agent that could not come in anyway.
//   2. with r = reach(its socket, it), the first of these is the blocker:
//        an agent in a corridor of that owner whose full_radius is less than r (its S would move)
//        an agent, lowest id first, guided and not in a corridor of that owner, that sees the
//        owner smaller than r now, and whose World::contingency does not keep required_gap from
//        the owner at radius r: for ever if its rest velocity is the owner's, else until its
//        dwell ends (release A's check I and F against that sphere)
//      With one: DockView::blocker, and OwnerCrowded is reported, also on the way there. So it is
//      for a body that stands in the way in or out (who_stands_in, room.h), and for as long as
//      the agent rests after it has stepped back for one.
//   3. without one: cleared = true, and grown_radius and everybody's seen_radius are at least r
//      from here on.
// Everybody's `keep` candidate is then as good against the larger owner as it was against the
// smaller: no commitment and no entry puts a bystander in conflict (design-b.md, section 9).
void ask_for_room(const World& world, std::span<ContactView> contacts);

// Whose turn it is, from the state the tick began with, in two passes over the docks. Two docks
// SHARE a corridor if they name the same socket or the same Socket::corridor other than no_id. i
// is BEFORE j by higher priority, then earlier waiting_since, then lower id. To STEP BACK is:
// stepped_back = the reason, front = cleared = false, front_since = waiting_since = tick,
// approach_speed 0, stage Transit.
//   1. front is taken back, with cleared: in the corridor; not guided; a reason other than None
//      and OwnerManoeuvring; somebody is in a shared corridor. And when the turn is over: a turn
//      is counted from the tick it is given, whatever the stage. turn_tick is when it last came
//      progress_epsilon nearer to its staging point than turn_best (straight distance); once it
//      has been on station turn_best is 0 and nothing sets the clock back, so flickering between
//      Transit and Staged does not. After turn_time without progress it steps back if anybody
//      else at that owner is in a corridor or is guided with no reason or OwnerManoeuvring; after
//      3 turn_time if it is alone and not on station. Reason: if it was on station what kept it
//      out at the last tick, else Stalled.
//   2. front is given to a guided agent outside, with no reason or OwnerManoeuvring, that has not
//      stepped back within turn_time, if nobody who shares its corridor is in it, is front, or is
//      eligible in the same way and before it: front_since = turn_tick = tick, turn_best = its
//      distance, cleared = false; stepped_back = None when turn_time is over. Who is refused gets
//      wanted = false and the reason SocketTaken if what stands in its way names the same socket,
//      else CorridorTaken, with that agent as DockView::blocker (one in the corridor before one
//      that is front before one that is eligible; the lowest id); who still rests from stepping
//      back, stepped_back.
void grant_corridors(const World& world);

// Where the agent is sent, in place of its slot: AgentView::target (status Valid, has_goal,
// rest_velocity V, anchor the owner), with arm = 0, point = position and group = npos, because
// the BODY ORIGIN keeps station while the body turns.
//   in the corridor or front   o + R (s + n xi), xi the staging depth (in the corridor its own),
//                              velocity V + w x r, acceleration w x (w x r)
//   waiting                    o + waiting_direction * (waiting_radius + rank * berth), velocity
//                              V; rank = agents waiting at the same owner that are before it,
//                              berth = 2 r_max + min_surface_gap + 2 tracking_tolerance +
//                              comfort_margin, r_max the largest radius of those that wait there,
//                              so that spheres of unequal agents do not cross. An agent that is
//                              not guided takes no berth. The direction is
//                              taken once, when it begins to wait: from the centre to where it is
//                              (the axis, if it is within 1 m of the centre).
// If |station| changed by more than 1 cm: DockMemory::station and begin_leg(). SocketMissing
// outside: status MissingTarget. An agent without a dock, with command Withdraw, no group, no
// destination and a socket whose owner is there: AgentView::beside, a goal beside the owner, away
// from its centre as it is now, at its present distance or, if that is less, at the waiting radius;
// velocity and rest_velocity V, anchor the owner.
void dock_targets(const World& world, std::span<AgentView> agents);

// After phase 7: the owner's state into the memory; `capturing` = Inside, wanted and in_tolerance
// with 95% of the capture tolerance for the position and 80% of the others; capture_since = the
// first tick of it; ready = capturing for capture.hold_time from the second tick of it on (1e-9 s
// allowed; with hold_time 0 at once). On the first one the shoe is on the edge of the tolerances,
// and with a host that measures millimetres not surely inside; nor is it at 95% of the speed with
// one that measures to a centimetre a second.
// After a gap in the ticks longer than an order is good for the time starts anew: nobody looked.
void finish_docks(const World& world);

// On an order of an agent with a dock, whatever its kind: socket, has_orientation,
// angular_velocity = w, orientation = R Q advanced by the latency; the control point 0 unless it
// is Approach; no attitude for SocketMissing outside. While the order's status is no worse than
// Waiting: outside the corridor phase Staging, or Align when Staged; and DockView::reason, if there
// is one, as the reason, with status MissingTarget for SocketMissing, Valid for Aligning and
// Withdrawing, else Waiting; with SocketTaken, CorridorTaken, CorridorSwept or OwnerCrowded,
// limiting_kind and limiting_id = DockView::blocker. Without one an Approach order is Valid with
// reason None, or Waiting with OwnerCrowded and DockView::held_up, if there is one. A conflict or a
// lost authority keeps release A's words, and so does a stall that needs help, but for an agent
// that is blocked while somebody is in its way: OwnerCrowded and who.
void dock_order(const World& world, const DockView& dock, const DockMemory& memory,
                Guidance& order);

// The memory of an agent that has left a corridor and is an ordinary one with command Approach
// again: a blank entry in Transit for docking.socket, that keeps stepped_back unless that is
// CorridorSwept, with which it left because something came (approach.h); front_since =
// waiting_since = tick.
void start_over(const World& world, const Agent& agent, DockMemory& memory);

// Which entries of `memory` go into the next tick; closes the gaps and returns how many. One that
// is Leaving with a plan that is outside from beginning to end (retreat_time 0 and an infinite
// margin, retreat.h; a `keep` whose retreat has just run out has retreat_time 0 too and may still
// be inside) is outside for good: dropped, or with command Approach start_over(). So is one in a
// corridor whose agent is NOT GUIDED, once it is outside S and not on its way back: |d| >= S and,
// with u its velocity relative to V, d . u >= 0 or the nearest point of the line d + u t at least S
// from the centre. An unguided body that stays inside S keeps the corridor, and whoever waits names
// it (DockView::blocker): to tow it out or to lock it is up to the host.
std::uint32_t keep_docks(const World& world, std::span<DockMemory> memory);

}  // namespace flightweave::detail
