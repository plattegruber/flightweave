// Internal. Predicted motions as piecewise constant acceleration.
//
// Two kinds of path are built for every candidate manoeuvre of every agent:
//
//   contingency   what the body does if no further order ever arrives. This is exactly the
//                 reference motion of the order (pilot.h) with its expiry branch:
//                   [orders in flight, one coordination period each]
//                   [the candidate's acceleration for dt]
//                   [hold the velocity reached until the order expires, plus response delay]
//                   [brake straight to the rest velocity at the contingency brake]
//                   [rest velocity for ever]
//   intent        what it does if it carries on as it means to:
//                   [orders in flight] [the candidate's acceleration for dt]
//                   [straight to the intent velocity at the ramp acceleration] [hold it]
//
// A path is exact for an acceleration-limited point mass; the reference host reproduces it
// to rounding. Nothing is smoothed or clamped after a path has been checked.
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/settings.h"
#include "model.h"

namespace flightweave::detail {

// Position and velocity on `path` at time t >= 0.
PathState state_at(const Path& path, double t);

// Keep-out radius of `path` at time t: radius + growth * t + growth2 * t^2 / 2.
double radius_at(const Path& path, double t);

// A body that keeps its velocity (contacts, uncontrolled agents). `radius` should already
// hold any growth accrued before t = 0.
Path constant_velocity_path(Vec3 position, Vec3 velocity, double radius, double growth,
                            double growth2);

// Appends a segment; zero-length segments are skipped (and return true). Returns false (and
// leaves the path unchanged) if it is full, which the fixed layouts above never cause, or if
// the duration is not finite.
bool append(Path& path, double duration, Vec3 acceleration);

// The acceleration that takes `velocity` straight toward `target` at `rate` for one period
// `dt`, without passing it: -rate * unit(velocity - target), or (target - velocity) / dt if
// that is smaller. Zero if they are equal.
Vec3 approach_acceleration(Vec3 velocity, Vec3 target, double rate, double dt);

// Where a plan starts: the body now, and what is already on its way.
struct PlanStart {
    Vec3 position{};                // m, body origin at the decision instant
    Vec3 velocity{};                // m/s
    std::span<const Vec3> in_flight;  // m/s^2, one per latency tick, in order of taking effect
    double dt = 0;                  // s
    double radius = 0;              // m
};

// THE definition of what is in flight: the accelerations of the plan remembered in `memory`
// that are still on their way to the pilot at `tick`, one per coordination period until an
// order issued now takes hold (`latency_ticks` periods from now, at most max_latency_ticks).
// Schedule entry k acts during period k after plan_tick, so entries from index
// tick - plan_tick on are still ahead. Slots the plan does not cover (no plan, skipped ticks,
// a latency that grew) are zero: a pilot between orders holds the velocity it has. Entries
// beyond the latency (it shrank) are dropped: the new order arrives first and replaces them.
// Writes min(latency_ticks, max_latency_ticks, out.size()) entries and returns that number.
// Candidates, selection, orders and the committed schedule all start from this.
std::uint32_t in_flight_schedule(const AgentMemory& memory, Tick tick,
                                 std::uint32_t latency_ticks, std::span<Vec3> out);

// State at the end of the in-flight segments: where the candidate's own commit begins.
// Guidance::velocity is this velocity.
PathState commit_start(const PlanStart& start);

// The contingency of a candidate. `hold_time` (>= 0) is the time between the end of the
// commit and the start of braking: order_grace_ticks * dt + response delay for an ordinary
// candidate, 0 for one that is itself braking (a Stop order has no hold).
// The brake segment runs straight from the velocity reached to `rest_velocity` at `brake`
// and lasts |difference| / brake.
Path contingency_path(const PlanStart& start, Vec3 acceleration, double hold_time,
                      Vec3 rest_velocity, double brake);

// Where an intent ends. An agent with a goal means to stop there, not to fly through it: its
// intent holds the intent velocity only for as long as leaves room to brake to the target's
// velocity inside the distance that remains. Without this every pair of agents converging on
// neighbouring berths is predicted to collide beyond them (the intent velocity carried on for
// the whole anticipation time overruns a berth 10 m away by 10 m and more), and check N turns
// the arrival curve down for conflicts that nobody means to fly.
struct IntentStop {
    bool active = false;
    Vec3 position{};   // m, where the body origin belongs now: target position - arm
    Vec3 velocity{};   // m/s, of the target
    double brake = 0;  // m/s^2, the arrival brake
};

// The stop of a guided agent with a valid goal and a positive arrival brake; inactive otherwise.
IntentStop intent_stop(const AgentView& agent);

// The intent of a candidate: after the commit, straight to `intent_velocity` at
// `ramp_acceleration` (> 0), then hold it. With an active `stop` the hold lasts
//   max(0, (L - s^2 / (2 brake)) / s)
// with L the distance from the end of the ramp to where the target then is and s the speed
// relative to the target, and is followed by a straight brake to the target's velocity: the
// path is as long as the way that is left. Aimed at the target it ends on it; aimed elsewhere
// it ends as far from the start as the target is. `brake_begin`, if given, receives the time
// at which that brake begins (infinity without one): before it the path is exactly the one
// without a stop.
Path intent_path(const PlanStart& start, Vec3 acceleration, Vec3 intent_velocity,
                 double ramp_acceleration, const IntentStop& stop = {},
                 double* brake_begin = nullptr);

// The contingency of an agent that keeps station: it rides its target point (body origin at
// target position - arm, at the target's velocity) until `hold_time`, then brakes to
// `rest_velocity`. Its radius is the proxy radius plus `allowance`.
Path hold_path(const AgentView& agent, double allowance, double hold_time, Vec3 rest_velocity,
               double brake);

// The tick at which the body begins to brake under the plan in `memory`, if no further order
// reaches it: brake_tick (Guidance::valid_until_tick, which the pilot counts from receipt)
// plus the ticks the order took to arrive, schedule_count - 1. Without latency it is
// brake_tick.
Tick plan_brake_tick(const AgentMemory& memory);

// What is left, at tick `tick`, of the plan an agent committed earlier (AgentMemory), built
// from its REALISED position and velocity:
//   schedule entries not yet finished, each for its remaining time (and none of them
//     beyond the start of braking)
//   hold until (plan_brake_tick - tick) * dt + response_delay from now (not below 0); a plan
//     that was a Stop order has no hold
//   brake to memory.rest_velocity at memory.fallback_brake
// With OrderKind::Hold it is hold_path with memory.hold_allowance and that hold time, as long
// as the agent is still holding (memory.holding) on a target that resolves; a Hold plan whose
// slot has gone (new leg, target lost) is the ordinary remainder from the realised state with
// the hold allowance kept in the radius.
// Without a plan (fresh Memory, newly appeared agent) it is "brake now": straight to
// agent.rest_velocity at planning.contingency_brake.
// An unguided body gets constant_velocity_path with Safety::uncontrolled_uncertainty.
Path remainder_path(const AgentView& agent, const AgentMemory& memory, Tick tick, double dt,
                    const Config& config);

// What is left of the intent it announced: straight from the realised velocity to
// memory.intent_velocity at planning.acceleration, then hold, and stop for the target as
// intent_path does (intent_stop of the agent). Without a plan, and for
// unguided bodies, the same path as remainder_path. With a Hold plan still on its slot it is the ball
// riding its slot (hold_path's start and radius, the target's velocity for ever).
Path remainder_intent(const AgentView& agent, const AgentMemory& memory, Tick tick, double dt,
                      const Config& config);

// The intent of a guided agent that has no plan yet (fresh Memory, just appeared) and has
// not decided on this tick: what it would do if it were alone. It holds its velocity until
// an order issued now can take hold (its latency ticks), goes straight to
// `preferred_velocity` at planning.acceleration, holds that, and stops for its target as
// intent_path does. Check N of the agents that decide before it uses this; its contingency
// stays "brake now" (remainder_path), which is what checks I and F are entitled to assume.
// Without it every agent behind another at a start from rest sees a leader that means to
// stand still for ever, fails check N on its own preference, and leaves sideways.
Path first_intent(const AgentView& agent, Vec3 preferred_velocity, double dt);

}  // namespace flightweave::detail
