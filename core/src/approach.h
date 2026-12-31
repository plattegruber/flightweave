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
//   a = G (-u N - k e_side - x) + uff N                              control
//       + 2 w x x + w x (w x r) - w x (w x arm)                      what turning costs
//       - DockMemory::bias                                          what nobody ordered
// limited by clamp_acceleration() with the heading v - V.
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
// certificate. The first v that passes is written to dock.approach_speed and
// memory.approach_speed. False: NoWayOut, and both are 0. At most 200 depths; more: false.
bool entry_test(const World& world, DockView& dock, DockMemory& memory);

// Decides for an agent with a dock, at its turn in decision order, in place of select().
// False: it is an ordinary agent this tick; the caller calls select(), and nothing but stage,
// turn_best, approach_speed and DockView's reason and flags has been changed. True: `decision`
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
//     CorridorTaken     candidate `preferred` below is not tier 0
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
//   THE WAY OUT IS BLOCKED. If the best is tier 3 or 4 (traffic is only predicted, so it never
//   makes a tier 4), or, when Leaving, of any tier but 0 with corridor_forecast(-withdraw_speed)
//   finite, and its limiter is a body that is not guided (a contact other than the owner, an agent
//   out of control), better() would drive it out, into that body, although the corridor may be the
//   one safe place. So: with v = approach_speed when Inside, 0 when Leaving, if
//   corridor_forecast(v) is infinity, `preferred` (Inside) or approach_law(0) as `coast` (Leaving)
//   is taken, provided its way out is certified against the OWNER. It goes in, or stays, and leaves
//   when it can. The evaluation is that of what is taken: with tier 3 or 4 UnavoidableConflict with
//   that body, because if orders stopped now it would go out.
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

// Which of the agents that are still locked, with command Withdraw, may the host let go? Asked
// when all orders are made. In order of higher priority, then lower id, each is refused if
//   somebody is Inside or Leaving in its socket or a corridor it shares, or one that was granted
//   on this tick shares its corridor; or
//   its way out is not certified: the agent as if guided and in the socket, with the limits
//   planning_limits() gives an agent without a past, `latency` periods of zero acceleration (no
//   order has reached it), commit w x (w x r) for dt, tilt = capture.angle; or
//   that way out does not keep required_gap + release_margin from the published contingency of
//   every other body, those granted before it included.
// Else its order gets Phase::ReadyToRelease and its way out counts as a body, `contingency`, for
// the ones after it. Nothing is remembered: the grants hold for the next snapshot, all of them or
// any of them, and a locked agent that is still there is asked about afresh. Writes
// World::contingency, intent and their bounds of the agents granted (nobody reads a locked
// agent's), and leaves World::agents as it found it.
// One that is refused says why in its order: Reason and limiting body (status.h, release B).
void grant_releases(const World& world, std::span<ActiveBody> scratch, std::span<Guidance> orders);

}  // namespace flightweave::detail
