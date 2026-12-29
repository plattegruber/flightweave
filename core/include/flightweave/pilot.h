// Helpers for whoever executes orders: the reference motion an order stands for, and the
// canonical hash of a set of orders.
//
// Coordination is slower than physics (20 Hz against 60 Hz in the fixtures). Between two
// coordination ticks a pilot calls reference() every physics tick with the time since it
// received the order, and steers to the result with real thrust. Because reference() is the
// one definition of what an order means, the reference host, a jetselect pilot and the
// library's own predictions all agree.
//
// Mapping to jetselect (attitude is the host's choice, e.g. Attitude::orientation(q)):
//
//   thrust == false                 Translation::free()
//   otherwise, no position          Translation::match({.target = {.velocity = r.velocity,
//                                                                  .acceleration = r.acceleration}})
//   has_position (Hold)             Translation::match on r.velocity plus a position term the
//                                   pilot limits to Guidance::speed_cap and acceleration_cap;
//                                   control_point = Guidance::control_point
//
// jetselect has no acceleration limit, so a far go_to or a stepped velocity setpoint would
// use its full thruster authority. Following the reference keeps the demand at or below
// Guidance::acceleration_cap because the reference itself never changes faster than that.
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/config.h"
#include "flightweave/guidance.h"
#include "flightweave/math.h"

namespace flightweave {

struct Reference {
    // False for Coast before expiry and for OrderKind::None: apply no force.
    bool thrust = false;
    // m/s and m/s^2, reference frame: the velocity to have now and its rate of change.
    Vec3 velocity{};
    Vec3 acceleration{};
    // Hold before expiry: where the control point belongs now, m.
    bool has_position = false;
    Vec3 position{};
    // The order's validity has run out and this is its Stop branch. (A Stop order flies that
    // branch from second 0 but only reports `expired` once its own validity has run out.)
    // Not a sign of a stale order: a Stop may be issued with valid_until_tick == issued_tick
    // and is then expired at second 0 of the tick that issued it. It is to be flown all the
    // same. Freshness is issued_tick.
    bool expired = false;
    // The Stop branch has reached rest_velocity.
    bool at_rest = false;
};

// The reference motion of `order`, `seconds` (>= 0) after the pilot received it, with
// coordination period `coordination_dt` (Clock::dt). See the timeline in guidance.h.
//
//   None      thrust false, everything zero.
//   Coast     thrust false, velocity = order.velocity, until expiry.
//   Velocity  velocity = order.velocity + order.acceleration * min(seconds, commit_time),
//             acceleration = order.acceleration during the commit, zero after, until expiry.
//   Hold      position = target_position + target_velocity * t + target_acceleration * t^2/2,
//             velocity = target_velocity + target_acceleration * t, until expiry.
//   Stop, and every kind after expiry: from the velocity v the reference had at expiry
//             (second 0 for Stop), velocity = v - fallback_brake * s * unit(v - rest_velocity)
//             for s seconds, until it equals rest_velocity; then rest_velocity, at_rest.
//
// expiry = (valid_until_tick - issued_tick) * coordination_dt.
FLIGHTWEAVE_API Reference reference(const Guidance& order, double coordination_dt,
                                    double seconds);

// Canonical hash of a set of orders for replay tests. Every field takes part, and the result
// does not depend on the order of the span. Not a cryptographic hash.
FLIGHTWEAVE_API std::uint64_t hash(std::span<const Guidance> orders);

}  // namespace flightweave
