// Internal. The manoeuvres an agent chooses among.
//
// Every candidate is an acceleration for one coordination period that the agent can really
// produce: it is clamped to the attainable acceleration (planning_limits.h) and to the speed cap
// BEFORE it is evaluated, and nothing is clamped or smoothed afterwards. What is checked is
// what is ordered. The set is fixed and small; indices are stable and ties go to the lower
// index, so the choice is deterministic and explainable ("candidate 9, tier 0").
#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "model.h"

namespace flightweave::detail {

// Orthonormal basis for the direction candidates. No world axis is involved:
//   e1 = unit(preferred velocity - rest velocity), else unit(velocity - rest velocity), else
//        the agent's lateral axis
//   e2 = the lateral axis made perpendicular to e1 (hashed_perpendicular if degenerate)
//   e3 = e1 x e2
struct Basis {
    Vec3 e1{}, e2{}, e3{};
};
Basis candidate_basis(Vec3 preferred_velocity, Vec3 velocity, Vec3 rest_velocity,
                      Vec3 lateral_axis, std::uint64_t seed, Id id);

// The acceleration that closes a velocity error: feedforward + (preferred - velocity) /
// response_time, or exactly zero while coasting (|preferred - velocity| inside the deadband,
// with the hysteresis of AgentMemory::coasting, and no feedforward).
Vec3 preferred_acceleration(const Preference& preference, Vec3 velocity, bool coasting);

// A velocity that passes body `other` on side `side` at centre distance `distance`: in the
// frame of the other body the relative preferred velocity keeps its length and is turned onto
// the tangent cone of a sphere of that radius about the other body, toward `side`
// (tangent_direction of detour.h with plane normal unit(to_other x side)); if the relative
// position is already inside `distance` it points along `side`. Returned in the reference
// frame (other_velocity added back).
Vec3 tangent_velocity(Vec3 position, Vec3 preferred_velocity, Vec3 other_position,
                      Vec3 other_velocity, double distance, Vec3 side);

// Fills `out` with the candidates of agent `agent` whose contingency ends at `rest_velocity`,
// indexed as in model.h (out[k].index == k, out[k].valid says whether slot k is in use):
//
//   hold        only if preference.wants_hold: no acceleration of its own; evaluated with
//               hold_path
//   preferred   preferred_acceleration; intent = preference.velocity
//   repeat      last tick's intent again: acceleration = (memory.intent_velocity - velocity)
//               / response_time; absent without a plan, and after a tick that chose keep.
//               (Not last tick's acceleration: a copied coast with an intent the velocity
//               has drifted away from is an announcement that is never flown.)
//   coast       zero; intent = present velocity
//   brake       approach_acceleration(velocity, rest_velocity, contingency_brake); intent =
//               rest_velocity; hold_time 0 (it becomes a Stop order). Not shortened to the
//               planning share: its commit is the expiry brake the Stop order prescribes
//   keep        the remainder of the last certified plan, whatever `rest_velocity` is: its
//               contingency IS remainder_path (path.h), with the rest velocity, brake and
//               brake_tick of memory. Before that brake tick its acceleration is zero (a
//               Coast order that expires when the old one would have); from it on it is the
//               brake toward the old rest velocity (a Stop order). Absent without a plan.
//               This is the candidate that makes the invariant inductive.
//               Its intent and its base_cost are those of the coast or brake it orders:
//               the present velocity, or the rest velocity. (Not last tick's intent: an
//               intent that is announced again every tick and never flown would pass check
//               N for free.)
//   tangent     up to two: tangent_velocity round `limiters` (the bodies the preferred
//               manoeuvre is predicted to come too close to, nearest in time first) at the
//               pair's comfort distance scaled by this agent's share, on the latched side;
//               acceleration = (tangent velocity - velocity) / response_time. The distance
//               is widened by what the ramp onto the tangent costs (|dv|^2 / 2a, the part
//               across the direction of passing), so that the intent path, not just its
//               final heading, passes at the distance asked for
//   nudge       preferred acceleration plus Selection::nudge_fraction * planning acceleration
//               along +e2, +e3, -e2, -e3 and the four diagonals, in that order; intent =
//               preference.velocity + the nudge * intent_time
//   axis        planning acceleration along +e1, -e1, +e2, -e2, +e3, -e3; intent = velocity +
//   corner      acceleration * intent_time, the same for the corners (+-e1 +-e2 +-e3) / sqrt(3)
//               in binary order of the signs
//
// Every acceleration but those of keep and brake goes through limit_speed and then
// sustained_acceleration (in that order, planning_limits.h), every intent velocity
// is shortened to the cruise speed relative to the rest velocity. Except for keep and brake,
// brake_tick is tick + 1 + order_grace_ticks and hold_time is order_grace_ticks * dt +
// response delay. base_cost is
//   weight_deviation * |intent - preferred|^2 / c^2
//   + weight_effort * |acceleration - preferred acceleration|^2 / a^2
//   + weight_change * |intent - last intent|^2 / c^2
// with c = max(|preference.velocity - rest_velocity|, 0.5 m/s), the speed the agent is asked
// to fly now, a = planning acceleration and "preferred acceleration" the acceleration of
// candidate `preferred` (hold costs nothing; no change term without a plan). c is not the
// cruise speed: against cruise, 1 m/s of error 3 m from a berth costs 0.006 and is outbid by
// any comfort term, and agents overran their berths at twice the arrival speed.
// Effort is measured from the preferred acceleration rather than from zero so that doing what
// the preference asks is never dearer than not doing it: measured from zero, coasting beats
// accelerating whenever the velocity error is below sqrt(weight_effort / weight_deviation)
// of c, and the agent neither reaches cruise speed nor brakes for its slot in time.
// Returns the number of valid candidates.
struct TangentLimiter {
    Vec3 position{};       // m, of the other body now
    Vec3 velocity{};       // m/s, what its intent flies when the two are closest
    double distance = 0;   // m, centre distance to pass at
    Vec3 side{};           // unit
};
std::uint32_t generate_candidates(const World& world, std::uint32_t agent,
                                  const Preference& preference, Vec3 rest_velocity,
                                  std::span<const TangentLimiter> limiters,
                                  std::array<Candidate, max_candidates>& out);

// --- Helpers shared with select.cpp ------------------------------------------------------

// The orders of agent `agent` that are still on their way to its pilot, one per latency tick
// of its present planning limits, in order of taking effect (PlanStart::in_flight of path.h).
// in_flight_schedule (path.h) for that agent's memory and latency. Returns the number written.
std::uint32_t in_flight_orders(const World& world, std::uint32_t agent,
                               std::array<Vec3, max_latency_ticks>& out);

// Fills only the tangent slots of `out` (candidate::tangent and the next) from `limiters`,
// exactly as generate_candidates does, and clears the slots without a limiter. select() calls
// it once the preferred manoeuvre has been evaluated and its limiters are known, instead of
// generating the whole set again. Returns the number of tangent candidates written.
std::uint32_t add_tangent_candidates(const World& world, std::uint32_t agent,
                                     const Preference& preference, Vec3 rest_velocity,
                                     std::span<const TangentLimiter> limiters,
                                     std::array<Candidate, max_candidates>& out);

}  // namespace flightweave::detail
