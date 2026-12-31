// Internal. Choosing: every candidate is predicted twice and ranked by what the predictions
// show, safety first, style last.
//
// THE INVARIANT. Every guided agent always holds a certified contingency: a path it can fly
// with no further orders (commit, hold, brake to its rest velocity) that keeps the required
// gap from every obstacle at rest in its frame and from the contingency of every cooperating
// agent with the same rest velocity, for all time. Agents decide one after another in
// decision order; each sees the new contingency of those before it and the remaining old one
// of those after it, and may only commit a contingency that clears them all. Candidate
// `keep`, the remainder of its own last contingency, cleared all of those at the last tick
// and still does, so the set of contingencies stays mutually clear by induction, whatever
// anyone chooses. No agent's safety ever depends on another agent giving way.
//
// The induction needs: every cooperating agent in one snapshot; pilots that follow the
// reference motion within Safety::tracking_tolerance and brake on expiry; truthful Ability;
// obstacles that keep their velocity. When one of these fails the agent lands in tier 4 and
// says so. Against traffic there can be no such invariant, only prediction (checks F and N).
#pragma once

#include <array>
#include <cstdint>
#include <span>

#include "candidates.h"
#include "model.h"
#include "sweep.h"

namespace flightweave::detail {

// Surface gap agent `agent` must keep from `other`:
//   Safety::min_surface_gap + Contact::margin (contacts)
//   + Safety::tracking_tolerance for each guided agent in the pair.
// Hold allowances and uncertainty growth are in the paths' radii, not here.
double required_gap(const World& world, std::uint32_t agent, BodyRef other);

// Release B. The induction above holds as far as the paths are flown, and next to a corridor they
// are long: a way out lasts ten seconds, and what a pilot does otherwise at its beginning has
// become metres at its end. Two bodies there came within what they had certified of each other,
// metres too late. So where one of a pair has a dock, a NEW contingency keeps more than the
// required gap, for each of the two late_by(), and `keep` the required gap: what was certified
// with it may use it up. Other pairs are asked for what release A asks.
//
// m. How far a body whose thrust follows its orders `response_delay` D late (a first-order lag, or
// a delay) is from `path` at most. Its velocity lags by D times what its acceleration has changed
// since now, so with a0 the acceleration it has now it is off by
//     D |a0 t - (v(t) - v(0))|,
// which is largest where two pieces of the path meet. That is so up to the end of the path; after
// it the brake of the expired order ends at the rest velocity whatever the error was. To this
// comes what lost ticks leave open of a way out (Retreat::astray). Noise is not in it.
double late_by(const World& world, std::uint32_t agent, const Path& path);

// This agent's share of the comfort gap against `other`, 0..1:
//   contact, unguided agent, holding agent:  1
//   guided agent:  w_i / (w_i + w_j),  w = planning acceleration * priority_ratio^(-priority),
//                  the exponent taken relative to the other and limited to +-8 steps
// so the weaker agent deviates less and the lower priority more.
double responsibility(const World& world, std::uint32_t agent, BodyRef other);

// How far ahead the intents of a pair are compared:
//   tau = anticipation_min + c / (2 * eta * a_pair), at most anticipation_max
// with c the present closing speed (>= 0), eta = anticipation_brake_fraction and
// a_pair = min(a_i / s_i, a_j / s_j) over the parties that can dodge (s = responsibility).
double anticipation_time(const World& world, std::uint32_t agent, BodyRef other,
                         double closing_speed);

// Lists every other body for agent `agent` into `out` (agents in ascending id, then contacts
// in ascending id; out.size() >= agents + contacts) and returns how many. For each it sets the
// gaps, anticipation, share, the check it falls under and the passing side (latched through
// sides.h when the linear closest approach inside the anticipation time is nearer than the
// comfort gap; `evictions` counts replaced entries). An agent that makes room (GiveWay::room) has
// no side against a contact at rest in its frame: it goes round the owner to its new place.
//
//   invariant = other is a guided agent whose rest velocity equals this agent's exactly, or
//               an Obstacle within static_speed_tolerance of it        -> horizon infinity
//   otherwise                                                           -> horizon =
//               min(max_horizon, later rest time of the two paths + traffic_dwell)
//
// Culling. A body may be marked check_contingency = false / check_intent = false only when
// that provably cannot change any candidate's tier, cost or limiter:
//   contingency  the bounds (bounds.h) of the zero-acceleration contingency and of the
//                other's path show a gap above required_gap + D, where D bounds how far any candidate's
//                contingency can stray from that one:
//                  D = a dt (dt / 2 + T_hold + (s + a dt) / b) + s (dt + T_hold)
//                (a planning acceleration, b contingency brake, s present speed relative to
//                rest, T_hold the hold time). Braking straight to rest is a contraction, so a
//                velocity difference never grows while braking.
//   intent       the bounds of "keep the present velocity" and of the other's intent show,
//                at every t of the anticipation time, a gap above comfort_gap + U * t, where
//                U bounds how far a candidate's intent velocity can be from the present velocity:
//                  U = max(|preferred - velocity|, a * intent_time) + nudge * a * intent_time
//                The bound is on intents without their stop (path.h, IntentStop): it covers
//                a candidate for a body only when the pair's anticipation ends before that
//                candidate's intent begins to brake for its target. Later than that the
//                body is swept.
// Candidates that D and U do not cover (hold, keep, a rest velocity other than the one the
// reference contingency brakes to) are checked against every body regardless. Orders and
// Memory must be identical with culling on or off; the tests compare both. `cull` = false also
// leaves the bounds out of the checks: every pair is swept.
std::uint32_t collect_bodies(const World& world, std::uint32_t agent,
                             const Preference& preference, AgentMemory& memory,
                             std::span<ActiveBody> out, std::uint32_t& evictions,
                             bool cull = true);

// Predicts one candidate. `contingency` and `intent` are its two paths.
//   check I   sweep(contingency, other's contingency) over [0, infinity) for invariant bodies.
//             A new contingency must show the required gap plus two sweep tolerances; `keep`
//             must show the required gap. The difference is the sweep's own one-sided error,
//             so a path that was certified once still passes when it is swept again.
//   check F   sweep(contingency, other's contingency or track) over [0, horizon] for the rest,
//             against ActiveBody::stop_gap. That is the required gap as the list is
//             collected. select() raises it, after predicting the preferred manoeuvre and
//             before anything else, for a body that keeps moving relative to the agent's
//             rest velocity when the preferred manoeuvre is tier 1 and has no clean stop
//             from it: to min(G - 4 sweep tolerances, comfort gap), G being the gap the
//             preferred intent keeps from the body's announced motion over the same
//             horizon. A stop that is a closer call than the flight it replaces is not a
//             clean stop (select.cpp, raise_stop_gaps; design 4.7).
//   check N   sweep(intent, other's intent) over [0, anticipation]; a holding agent
//             (intent_exempt) skips the cooperating agents that go round it here: those
//             with its own rest velocity, and those that are not on station themselves.
//             An agent that keeps station in a group with another rest velocity goes round
//             nobody and is checked like traffic
// I and N against required_gap, in that order, bodies in list order. I failing stops the
// evaluation (tier 4). Otherwise the tier follows model.h, and
//   cost = base_cost + weight_comfort * sum over bodies of
//          2 * share * max(0, m^2 - m0^2) / (1 + t_N / 2)
//          m  = max(0, comfort_gap - min(gap_N + 2 sweep tolerances, gap now)) / comfort_margin
//          m0 = max(0, comfort_gap - gap now) / comfort_margin
//   For an agent that squeezes (Preference::squeeze) select() leaves other agents out of
//   the sum; evaluate() never does.
//   Only the gap a candidate loses is charged. The gap a pair has now is the same for every
//   candidate; charged in full, it cost most (no discount, t_N = 0) for the candidates that
//   open the gap at once and least for those that close further and later.
//   wrong_side = for some body with a side, the intent's miss vector at its closest approach
//                points against the side while the gap is below the comfort gap.
// The limiter is the body with the smallest (gap - required) over all checks made.
Evaluation evaluate(const World& world, std::uint32_t agent, const Candidate& candidate,
                    const Path& contingency, const Path& intent,
                    std::span<const ActiveBody> bodies, std::uint32_t& pair_checks);

// Strict preference of evaluation `a` (candidate index ia) over `b` (index ib):
//   lower tier; then, within tiers 0..2: wrong_side false before true, then lower cost, costs
//   within 1e-9 relative (and 1e-12 absolute) counting as equal; within tiers 3..4: larger
//   violation_gap, then later violation_time, then lower closing_speed, then larger end_gap;
//   then lower index.
// A gap that is already lost as the paths begin is the same for every candidate: the depth
// of such a pair is min(reported gap + 2 sweep tolerances, gap now) - required, so that the
// candidates that do not go deeper tie on it, and end_gap, what the manoeuvre still lacks of
// the required gap where it ends (<= 0), then prefers the one that opens the gap
// (select.cpp, note_failure). Without that an agent at rest inside a required gap coasted
// there for ever.
bool better(const Evaluation& a, std::uint8_t ia, const Evaluation& b, std::uint8_t ib);

// Decides for one agent, in decision order.
//   1. collect_bodies.
//   2. generate_candidates toward the target's rest velocity; evaluate `preferred` first to
//      learn its limiters, then generate the tangent candidates.
//   3. Evaluate candidates in ascending (base_cost, index), keeping the best. Stop once the
//      best is tier 0 on the right side and no remaining base_cost is below its cost: cost
//      never falls below base_cost, so nothing later can win.
//   4. If the best failed check I or F (tier 1, 3 or 4) and the agent's remembered rest
//      velocity differs from the target's, repeat 2 and 3 with the remembered one and keep the
//      better result (Decision::kept_rest_velocity): a group that changed velocity keeps its
//      old certified contingency until a brake-out to the new velocity is clear. `keep`, which
//      always brakes to the remembered rest velocity, is judged in the pass for that velocity.
//   5. Release B: if the best is tier 3 or 4 and a pair with a dock was among the bodies, repeat 2
//      to 4 without late_by() and take the result if it is tier 0 to 2. Else an agent beside a
//      corridor, whose every new plan lacks that allowance, keeps standing in front of what comes.
//   6. Release B: if the best is still tier 3 or 4 and there are sockets, repeat 2 to 4 with the
//      thrust Ability declares instead of Memory::authority_scale of it, and take what is better.
//      world.agents[agent].planning is then that of the plan taken.
//   7. Store the winner's paths in world.contingency / world.intent, mark the agent decided,
//      and set world.agents[agent].rest_velocity to the rest velocity of the contingency just
//      published, so that agents deciding later sort this one into check I or F by the plan
//      they actually see.
// `scratch` is the body list, at least agents + contacts long.
Decision select(const World& world, std::uint32_t agent, const Preference& preference,
                AgentMemory& memory, std::span<ActiveBody> scratch, bool cull = true);

}  // namespace flightweave::detail
