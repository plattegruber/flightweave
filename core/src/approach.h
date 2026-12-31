// Internal, release B. Module "approach": one agent in one corridor. What it would like to do,
// whether it may go in, which candidate it flies, and the order for it.
//
// Every order starts from the REALISED state, like release A's, and is one constant acceleration
// for one period. There is no nominal trajectory to fall behind.
#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "flightweave/guidance.h"
#include "model.h"
#include "retreat.h"

namespace flightweave::detail {

// The body where the candidate's own commit begins, after the orders in flight (path.h,
// commit_start), and the owner at that time.
struct ApproachHead {
    Vec3 position{};                    // m
    Vec3 velocity{};                    // m/s
    RigidState owner{};
    Vec3 arm{};                         // m, R Q c at that time
    // m/s^2, one per period: in_flight_schedule() (path.h) as far as the schedule goes. Later
    // periods (ticks were lost) are flown by the last order that arrived, an Approach order with
    // stages of its own: coast_acceleration until plan_brake_tick, then retreat_acceleration for
    // retreat_time, then the brake to AgentMemory::rest_velocity; a period with two of them in it
    // gets the mean. Not zero: release A's orders coast there, these do not. They start from the
    // velocity the order itself has reached by then (planned_velocity and the schedule), not from
    // the body's: a pilot flies the changes its order asks for, and what the body was pushed to
    // stays. Braking from the body's velocity instead was wrong by 0.08 m/s after a gap that
    // followed a gap, 0.25 m at the end.
    std::array<Vec3, max_latency_ticks> in_flight{};
    std::uint32_t in_flight_count = 0;
    double lead = 0;                    // s, in_flight_count * dt
    // What such periods leave open, for the certificate (RetreatQuery); 0 unless the last order is
    // past its coast before the next can take effect.
    //   slip   m. Accelerations of at most A within a period let the velocity stray from the
    //          straight line between its ends by at most 2 A s (dt - s) / dt, the position by
    //          A dt^2 / 3: for each period that got a mean, A the larger of retreat and brake.
    //   drift  m/s. An order that brakes ends at the rest velocity. Whether the pilot takes off
    //          what it was pushed to since, or only what the order says, nobody knows here: how
    //          far the body's velocity is from the order's now, and no less than
    //          DockView::uncertainty times the time since AgentMemory::plan_tick.
    double slip = 0;
    double drift = 0;
};
ApproachHead approach_head(const World& world, const DockView& dock);

// The acceleration it would like, in the turning frame of the owner. `speed` > 0: in, at most
// that fast; 0: stay where it is; < 0: out, at -speed. With r the shoe from the centre, x its
// velocity relative to V + w x r (both for the attitude it is meant to have, b + arm), xi, e_side
// as in socket.h, and B = approach_brake_fraction * planning acceleration, G =
// min(speed_gain, 1 / (2 dt)), k = min(position_gain, G / 2), g =
//   B / k: in    u = min(speed, sqrt(2 B xi + g^2) - g)      (k xi for xi < 0)
//         uff = u B / (u + g) if u < speed and xi > 0, else 0
//   else  u = speed, uff = 0
//         on its way out still, x . N > 0: u less x . N, but not below 0. A late pilot swings past
//         what it is asked for by a share of the whole change, so it is stopped first.
//         Leaving, speed 0 and on its way in still, x . N < 0: u = -withdraw_speed, or what stops it
//         in this one period, x . N (1 / (G dt) - 1), if that is less. It has no business any
//         nearer, and stops as hard as if it left.
//   a = G (-u N - k e_side - x) + uff N                              control
//       + 2 w x x + w x (w x r) - w x (w x arm)                      what turning costs
//       - DockMemory::bias                                          what nobody ordered
// limited by sustained_acceleration() with the velocity v - V: what brakes the way in at first may
// be a push outward before the period is over.
Vec3 approach_law(const World& world, const DockView& dock, const DockMemory& memory,
                  const AgentView& agent, const ApproachHead& head, double speed);

// s until another contact (not the owner) comes nearer than required_gap to the agent, if it goes
// in at `speed` now and stays latch_time in the socket; infinity: none does. The body origin is
// put on the axis at the shoe's present depth, moves in on the braking curve of approach_law, and
// turns with the owner; contacts keep their velocity and grow as contact_path does, and so do
// agents that are not guided and not Excluded. For an agent in the corridor a body that is nearer
// than required_gap already does not "come" unless it comes 0.1 m nearer than it is now: else the
// rule for a blocked way out (select_dock) would end where it is needed most. Steps of 0.25 s, at
// most 400. With `speed` 0 it stays at its depth, and latch_time counts from now; with `speed` < 0
// it moves out at -speed, until it is outside S, and that is the end of it. A forecast, not a
// proof: a body that turns towards the corridor later is met by the way out.
double corridor_forecast(const World& world, const DockView& dock, double speed);

// May the corridor be entered? For v = Socket::approach_speed, then v / 2, then v / 4: at these
// depths xi: 0 to 1 m in steps of 0.1, from there to depth_at_distance(S) in steps of 0.5, and that
// one itself, an agent on the axis closing at the speed of the curve, that commits approach_law for
// (1 + latency) periods, must have a certified retreat (tilt = capture.angle, no bias, response =
// response_delay). Between the depths nothing is shown; the plan of every tick has its own
// certificate. The first v that passes is taken; if that is not the first one of all, twice the
// middle between it and the next larger one is tried too: it takes minutes to go in at a quarter.
// Written to dock.approach_speed and memory.approach_speed. False: NoWayOut, and both are 0. At
// most 200 depths; more: false.
bool entry_test(const World& world, DockView& dock, DockMemory& memory);

// Decides for an agent with a dock, at its turn in decision order, in place of select().
// False: it is an ordinary agent this tick; the caller calls select(), and nothing but stage,
// turn_best, approach_speed and DockView's reason and flags has been changed (but see SOMEBODY IS
// IN THE WAY). True: `decision`
// is filled, world.contingency, intent, their bounds and `decided` are written, the agent's
// rest_velocity is V, and the coast, retreat and retreat_time in the DockMemory belong to the
// plan.
//
//   OUTSIDE (Transit, Staged). False unless DockMemory::front and DockView::wanted. Then in this
//   order, the first that fails is the reason, and false:
//     on station        it has a plan, no give_way, within entry_position and entry_speed of its
//                       target. Else stage Transit. The first time: stage Staged, turn_best = 0.
//     Aligning          angle_error <= entry_angle, rate_error <= entry_rate; sets dock.aligned
//     CorridorTaken     somebody who decided earlier this tick is Inside or Leaving in it
//     OwnerCrowded      DockMemory::cleared (ask_for_room)
//     NoWayOut          entry_test
//     CorridorSwept     corridor_forecast < infinity
//     and last, candidate `preferred` below is not tier 0: NoWayOut because of the owner,
//                       CorridorTaken because of an agent with a dock, else OwnerCrowded
//   Then stage Inside, front and cleared false, turn_tick = tick, turn_best = the depth.
//   INSIDE. Candidates, each with its plan_retreat() as contingency, evaluated by evaluate()
//   against every body but the owner (collect_bodies with cull = false; rest velocity V) and
//   compared by better(). The first that is tier 0 ends the search.
//     index               acceleration                              base cost
//     preferred           approach_law(approach_speed)                  0
//     nudge               approach_law(approach_speed / 4)              1
//     coast               approach_law(0): stay                         2
//     brake               leave: the first period of the retreat of plan_retreat with
//                         commit_time and coast_time 0; if that is the plain plan,
//                         approach_acceleration towards V at the contingency brake   3
//     keep                approach_remainder: what is left of the last plan  4
//   The first four are the same kind of plan: Candidate::acceleration a committed for dt,
//   brake_tick = tick + 1 + order_grace_ticks, contingency plan_retreat(commit = a). `brake` is not
//   release A's Stop: the acceleration is ordered. `keep` commits nothing: brake_tick is that of
//   the plan it keeps, and Candidate::acceleration, which commit_plan writes into the schedule,
//   the mean acceleration of its path over the period after those in flight.
//   LEAVING. The same with approach_law(-withdraw_speed) as the only one before brake and keep.
//   A plan that is not certified is tier 4 (invariant_lost), limiter the owner, with
//   violation_gap its margin. With corridor_forecast < infinity (stage Inside) the first three
//   are at best tier 2: it leaves if it can. If it is outside S then, |b - o| >= S, it becomes
//   Leaving with CorridorSwept before the candidates are tried: with a plain plan keep_docks()
//   makes it an ordinary agent, which can also go round what comes. Inside it could not.
//   IT HAS FLED. One that is Inside and has just come out of S, on its way further out, because its
//   plan was to leave: if it turned round it might not be in time. It would come to rest, go in at
//   approach_speed, and be called back anywhere on that way: then it may go on in as far as the
//   clearance everybody keeps from the owner's proxy, and has to wait there, or where it is, until
//   the way out is free. If a body that nobody guides comes too near then, it becomes Leaving with
//   stepped_back = CorridorSwept: it does not turn round, and enters again as everybody does.
//   HELD UP. Inside, slower than a fifth of approach_speed and more than twice capture.position
//   from the socket, with a `preferred` that is not tier 0 because of an agent: DockView::held_up
//   is that agent, and dock_order() says so.
//   SOMEBODY IS IN THE WAY. The certificate says what happens if the orders stop. When the best is
//   tier 3 or 4 because of somebody else than the owner, or tier 1 because of an agent (at rest with
//   the owner it is carried there later), or when what it leads to comes too near to somebody though
//   the plan does not (Leaving; Inside, unless `preferred` is tier 0), it is chosen by what each way
//   really gives, from where the body is, on the axis or beside it, for all of max_forecast_steps
//   (of guided agents, and for `preferred` and `coast` Inside: only for as long as leaving takes,
//   its brake and traffic_dwell included):
//     Leaving   out at withdraw_speed (`preferred`), `brake`, stay (`coast`), and, if the socket is
//               still there and free and the body not outside S yet, in at approach_speed (`nudge`)
//     Inside    in at approach_speed (`preferred`), stay (`coast`), `brake`
//     and what is left of the last plan (`keep`) if the owner's velocity is the one it ends at.
//   The ways along the axis begin with the speed along it that the body has now.
//   For each: the least gap beyond required_gap to every body but the owner that nobody guides, and
//   to the guided ones on their plans too (one without a goal: on its intent, it goes on as it is) if
//   the invariant is lost (tier 4) or an agent is what the best plan meets (tier 1 or 3).
//   A way out ends as an ordinary agent beside the owner, and what comes over that place does not
//   find it there: if the way itself does not keep the gap, it counts up to where the agent parts
//   from the corridor (outside S, and on a plain brake or as deep as depth_to_part_at()), and from
//   there on the best manoeuvre of dodge.h counts. A way that stays or goes in and keeps the gap
//   only for as long as leaving takes counts with that gap.
//   First those that keep the gap (and, going in, are not in the way of what comes through the
//   corridor); of them those that do it for certain: by the way itself, or by a dodge with a metre
//   to spare; of them those whose own way out is certified and not in conflict; of those the first;
//   if there is none, the one with the largest Retreat::margin. If none keeps the gap, the one that
//   keeps the most of it.
//   Inside, a best plan of tier 0 with nobody in its way gives way only to one that keeps the gap
//   and is certified, looked at for all of max_forecast_steps: a body that comes over the socket
//   later than leaving takes would find the one that stayed.
//   Leaving, two things come before that. If the last plan was a plain one, outside S from
//   beginning to end, it is an ordinary agent now and not one tick later: start_over(), and false,
//   with stage and memory changed. And if `brake`, or the way on out it begins, never comes nearer
//   than S again and is clear until it ends, that is flown: then it can go round what comes.
//   FLOWN AWAY. A late pilot can fly the body off its last plan, so that `keep` is not certified
//   any more. New plans are asked for more than the required gap (select.h, late_by) so that the
//   last one can be kept in their place; when it cannot, they are looked at again without that.
//   WHO SLOWS DOWN IS STILL THERE. If something else than `preferred` has won, Inside, and somebody
//   nobody guides comes through while it stays where it is, or it is because of such a one that
//   `brake` or `keep` has won, and nobody comes through if it goes on in, both looked at for all of
//   max_forecast_steps: then it goes on in, if that is certified and below tier 3.
//   IN TIME. Inside, or Leaving and not outside S yet, and somebody nobody guides comes over the
//   socket within max_forecast_steps: he may close the way out long before he is there. The way out
//   is looked at once as it is now, and as it is after waiting 1 to 60 s more, turned with the
//   owner. If it leaves now, on a way that is not clear for certain, and a later one is, it stays;
//   if it would stay, no later one is and the one now is, it leaves, and goes on leaving, whatever
//   a later one would be, while the one now is, or, if it was not called back, while it is worth
//   more than to be there when he comes. Both only on a certified plan below tier 3.
//   KEPT, AND FLOWN BY THAT. With response > 0 a new plan allows for a late pilot (select.h,
//   late_by) and `keep` does not. So near a body `keep` can win at tier 0 tick after tick, until it
//   is flown. When late_by() is more than what `keep` leaves beyond the required gap, then going on
//   in (Inside) or staying is taken in its place, if it is certified, below tier 3, and clear of
//   the bodies nobody guides for all of max_forecast_steps.
//   KEPT, AND TOO FAST. `keep` coasts, and near the socket the way in slows down. If the body closes
//   faster than the braking curve there, `preferred` is looked at once more without late_by(), and
//   taken if it is tier 0 then: like `keep` it keeps the required gap.
//   The evaluation is that of what is taken: with tier 3 or 4 it is UnavoidableConflict with that
//   body, because if orders stopped now that is where it would go.
//   The intent of every candidate is approach_intent().
bool select_dock(const World& world, std::uint32_t dock, AgentMemory& memory,
                 std::span<ActiveBody> scratch, Decision& decision);

// What is left of an Approach plan at this tick, from the realised state; for candidate `keep`
// and, before anybody has decided, for World::contingency. check_retreat() with commit_time 0, the
// in-flight accelerations of approach_head, the coast for
//   left = (plan_brake_tick - tick) dt - lead
// response = AgentMemory::response_delay, and DockMemory::retreat_time; if left < 0 the coast is 0
// and the retreat is shorter by that much, down to 0. Rest velocity and brake are those in
// AgentMemory.
Retreat approach_remainder(const World& world, const DockView& dock, const DockMemory& memory,
                           const AgentMemory& plan);

// What the others are told it means to do: to come to rest beside the owner. From position and
// velocity straight to V at the planning acceleration.
Path approach_intent(const World& world, const DockView& dock);

// Turns the order make_order() built into an Approach order, for an agent Inside or Leaving:
// kind, position and velocity (World::contingency after the orders in flight. Not approach_head():
// select_dock() has written the new coast and retreat into the DockMemory by now, and after a gap
// in the ticks the periods in flight are flown by the old ones), the coast, the retreat, target_*
// and tolerances (the socket at second 0), control_point; and, whatever make_order() took the
// candidate for,
//                     acceleration             commit_time   valid_until_tick
//   keep              0                        0             max(its brake_tick, tick)
//   every other one   Candidate::acceleration  dt            Candidate::brake_tick
// with rest_velocity and fallback_brake those of the plan (for `keep` those in AgentMemory) and
// retreat_time what check_retreat() was given, so that reference() of this order is the certified
// path of the candidate, second for second. Phase
// (Withdraw when Leaving, ReadyToLatch when DockMemory::ready, else FinalApproach), socket.
// speed_cap is raised to the largest speed relative to V anywhere on the path, acceleration_cap
// to its largest acceleration.
void approach_order(const World& world, const DockView& dock, const DockMemory& memory,
                    const Decision& decision, Guidance& order);

// After commit_plan() of an Approach order: what is in flight before the new order, into
// AgentMemory::schedule, period by period as World::contingency flies it. commit_plan() has zeros
// where the old schedule had run out (ticks were lost); an Approach order does not coast there. The
// last entry, the candidate's own, is left as it is. The same numbers when no tick was lost, but
// for rounding.
void approach_schedule(const World& world, const DockView& dock, AgentMemory& memory);

// The way out of an agent that is in a corridor and has no Approach plan yet, because it was locked
// at the last tick: plan_retreat() with commit w x (w x r) for dt and nothing in flight but
// zeros. World::contingency until it decides, so that nobody plans round a brake it cannot fly.
Path first_way_out(const World& world, const DockView& dock);

// The way out that grant_releases() looks at for locked agent `agent`, whose socket and owner are
// there (dock.h, locked_dock), and `asked`: what that way must keep from everybody beyond the
// required gap. For the room it needs (room.h). Leaves World::agents as it found it.
Path way_if_let_go(const World& world, std::uint32_t agent, double& asked);

// Which of the agents that are still locked, with command Withdraw, may the host let go? Asked
// when all orders are made. In order of higher priority, then lower id, each is refused if
//   somebody is Inside or Leaving in its socket or a corridor it shares, or one that was granted
//   on this tick shares its corridor; or
//   its way out is not certified: the agent as if guided and in the socket, with the limits
//   planning_limits() gives an agent without a past, `latency` periods of zero acceleration (no
//   order has reached it), commit w x (w x r) for dt, tilt = capture.angle; or
//   that way out does not keep required_gap + release_margin from the published contingency of
//   every other body, those granted before it included; or
//   the axis, flown out at withdraw_speed, does not keep as much from where an agent without a goal
//   goes on (its intent): its plan is to stand still, beside an owner that flies on out of the way.
// Else its order gets Phase::ReadyToRelease and its way out counts as a body, `contingency`, for
// the ones after it. Nothing is remembered: the grants hold for the next snapshot, all of them or
// any of them, and a locked agent that is still there is asked about afresh. Writes
// World::contingency, intent and their bounds of the agents granted (nobody reads a locked
// agent's), and leaves World::agents as it found it.
// One that is refused says why in its order: Reason and limiting body (status.h, release B).
void grant_releases(const World& world, std::span<ActiveBody> scratch, std::span<Guidance> orders);

}  // namespace flightweave::detail
