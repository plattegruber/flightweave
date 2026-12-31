// Internal. What an agent can really do: planning limits, attainable acceleration in a given
// direction, and the feedback loop that lowers them when execution falls short.
//
// Nothing here ever returns more than Ability promises.
#pragma once

#include <cstdint>

#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "model.h"

namespace flightweave::detail {

// Execution feedback, once per tick per guided agent, before planning_limits.
//   tracking_error = |position - planned_position| when the last plan was issued exactly one
//                    tick ago and was not a Hold (a holding pilot is allowed the hold
//                    allowance about its slot, which is wider than this test), else 0.
//   derate (authority_scale *= Authority::derate, not below floor; derated_tick = tick) when
//     Feedback::status == Saturated, or
//     has_achieved_acceleration and the last order asked for more than 0.2 of the planning
//       acceleration and |achieved| < achieved_fraction * |ordered| (the order being the
//       schedule entry of the period that just ended; never judged for a Hold plan or once
//       the schedule has run out, and not before the order has been steady for
//       Ability::response_time: see below), or
//     tracking_error > max(Safety::tracking_tolerance / 2, tracking_floor).
//   otherwise, once recovery_delay has passed since derated_tick, authority_scale is
//     multiplied by recovery_rate per elapsed tick, up to 1.
// A pilot is not judged for the response time its Ability declares. The acceleration that
// acted during a period is "steady" while it stays within 0.1 * (1 - achieved_fraction) of
// the planning acceleration of the one the run of orders settled on (Memory: settled_order,
// since settled_tick); a larger change starts a new run. The achieved acceleration of a
// period is compared with its order only if the run began at least response_time before
// that period did. The band is chosen so that a pilot which has reached any order of the run
// still passes: it is then within two bands of the present order, which asks for at least
// 0.2 of the planning acceleration. With response_time zero every order is judged, as before.
// Returns true if it derated on this tick (Status::LimitedAuthority).
// m. A tracking error at or below this never derates, whatever the tolerance: with
// Safety::tracking_tolerance 0 the test would otherwise fire on the rounding of a pilot
// that is exactly on the planned path (some 1e-15 m near the origin).
inline constexpr double tracking_floor = 1e-6;
bool update_authority(const AgentView& agent, AgentMemory& memory, const Config& config,
                      Tick tick, std::uint32_t elapsed_ticks, double dt);

// Planning limits for this tick. With s = Ability::authority * memory.authority_scale:
//   speed_cap         = Safety::speed_fraction * max_speed * s
//   acceleration      = Safety::acceleration_fraction * max_acceleration * s
//   contingency_brake = Safety::contingency_brake_fraction * max_braking * s (with
//                       Ability::has_axis_limits: the smallest of max_braking and the six
//                       faces of the box in its place, because the expiry brake acts against
//                       whatever the velocity is then and has one magnitude), and no more
//                       than v^2 / (2 * stopping_distance) when the pilot reported a stopping
//                       distance (> 0) for the present speed v relative to the rest velocity;
//                       that reduction stops at Authority::floor of the nominal value, so the
//                       brake stays positive when v is near zero and the ratio is noise
//   retreat_push      = the smaller of contingency_brake and Safety::contingency_brake_fraction *
//                       max_acceleration * s: a brake is only had against the motion, and a way
//                       out of a corridor (retreat.h) begins against it and ends with it. Equal
//                       to contingency_brake for a body that accelerates as it brakes, or harder
//   arrival_brake     = Safety::arrival_brake_fraction * (contingency_brake /
//                       contingency_brake_fraction)
//   latency_ticks     = ceil((command_latency + snapshot_age) / dt - 1e-9), at most
//                       max_latency_ticks   (validated <= max)
//   response_delay    = Ability::response_time
Planning planning_limits(const Agent& agent, const AgentMemory& memory, const Config& config,
                         double dt, double snapshot_age, Vec3 velocity_relative_to_rest);

// The plan in `memory` was certified with the brake the body had then. If the body has less
// now (Ability::authority fell, the pilot was derated, it reported a longer stopping
// distance), the plan's brake-out is flown with what is left: fallback_brake becomes
// planning.contingency_brake where that is smaller. It is never raised: a plan is not made
// better than it was certified. Called before anything reads the plan on this tick, so the
// remainder that the others plan against, the keep candidate and the order keep issues all
// brake as the body can. Returns true if the plan was weakened.
bool limit_plan_brake(const Planning& planning, AgentMemory& memory);

// The same for the way out of a corridor that was certified with it: coast and retreat are
// shortened, never turned, to planning.retreat_push. Returns true if one was.
bool limit_plan_retreat(const Planning& planning, DockMemory& memory);

// Largest attainable acceleration along unit `direction`, before the Config fraction.
// With h = unit(velocity relative to rest), c = direction . h, A = max_acceleration and
// B = max_braking, both times `scale`:
//   c >= 0 or h is zero:  A
//   c < 0:                1 / sqrt((c / B)^2 + (1 - c^2) / A^2)
// and, with Ability::has_axis_limits, no more than the distance along `direction` to the
// faces of the body-axis box (direction taken into body axes with the snapshot orientation),
// also times `scale`.
double attainable_acceleration(const Agent& agent, double scale, Vec3 direction, Vec3 heading);

// `acceleration` shortened, never turned, to Safety::acceleration_fraction times what is
// attainable along it.
Vec3 clamp_acceleration(const Agent& agent, const Planning& planning, const Config& config,
                        Vec3 acceleration, Vec3 heading);

// `acceleration` shortened, never turned, until the body can keep it up for a whole period
// `dt` starting at `relative_velocity` (velocity minus rest velocity): never more than
// clamp_acceleration allows at the start, and no more than is attainable along it at the
// heading the body has at any later instant of the period.
//
// The two differ only for a body that brakes harder than it accelerates. Braking turns the
// heading toward the acceleration, and what was braking at up to max_braking ends as
// acceleration, limited to max_acceleration: a request against a slow motion would be carried
// through rest and out the other side at a rate the body does not have. Along a fixed
// direction the limit only falls as the heading comes round, so the condition is the one at
// the end of the period; the largest acceleration that meets it is found by bisection
// (20 steps, + - * / sqrt only). An acceleration that ends the period exactly at rest has
// been braking all the way and keeps the braking limit.
Vec3 sustained_acceleration(const Agent& agent, const Planning& planning, const Config& config,
                            Vec3 acceleration, Vec3 relative_velocity, double dt);

// `acceleration` with as much removed as is needed for |velocity + acceleration * dt -
// rest_velocity| <= speed_cap: the component that raises the relative speed is scaled back.
// A velocity already above the cap may only keep or lower its relative speed.
// The end velocity is taken back to the cap along its own radius, so turning at the cap stays
// possible; the result is never larger than `acceleration` but may be tilted slightly against
// the motion. Where both apply, call this first and clamp_acceleration (or
// sustained_acceleration) second: shortening afterwards keeps the speed bound, while this
// after a clamp could leave an axis-limit box, or exceed what a body that brakes less than it
// accelerates has against its motion.
Vec3 limit_speed(Vec3 acceleration, Vec3 velocity, Vec3 rest_velocity, double speed_cap,
                 double dt);

}  // namespace flightweave::detail
