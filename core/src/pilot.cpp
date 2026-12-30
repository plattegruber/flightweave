// Module "pilot": the functions of flightweave/pilot.h.
//
// reference() is the single definition of what an order means. The library's own
// predictions (detail::contingency_path / hold_path) describe the same motion as constant
// acceleration segments; this file evaluates it in closed form at one instant, so a pilot
// that calls it every physics tick reproduces what was checked.
#include "flightweave/pilot.h"

#include <cmath>

#include "hashing.h"

namespace flightweave {

namespace {

// The expiry branch, `since` seconds after it began with reference velocity `from`.
//
// With d = from - rest_velocity the velocity error shrinks along its own direction at the
// constant rate fallback_brake, so the branch is a straight line in velocity space that
// reaches rest_velocity after |d| / fallback_brake seconds and stays there:
//
//   velocity(s) = from - fallback_brake * s * unit(d)      0 <= s < |d| / fallback_brake
//               = rest_velocity                            afterwards (at_rest)
//
// rest_velocity is returned exactly once the brake is over, not as from - d, so that the
// reference never drifts from the rest velocity by rounding.
//
// A brake that is not positive (an order no release of the library issues) can never null
// the error; the reference then keeps `from` with zero acceleration rather than demanding
// an impulse, and never reports at_rest unless it already is.
void brake_branch(const Guidance& order, Vec3 from, double since, Reference& out) {
    out.thrust = true;
    out.has_position = false;
    out.position = {};
    const Vec3 error = from - order.rest_velocity;
    const double size = length(error);
    if (!(size > 0)) {
        out.velocity = order.rest_velocity;
        out.acceleration = {};
        out.at_rest = true;
        return;
    }
    if (!(order.fallback_brake > 0)) {
        out.velocity = from;
        out.acceleration = {};
        out.at_rest = false;
        return;
    }
    const double duration = size / order.fallback_brake;
    if (since >= duration) {
        out.velocity = order.rest_velocity;
        out.acceleration = {};
        out.at_rest = true;
        return;
    }
    const Vec3 direction = error * (1.0 / size);
    out.velocity = from - direction * (order.fallback_brake * since);
    out.acceleration = -(direction * order.fallback_brake);
    out.at_rest = false;
}

// Seconds from receipt to expiry. Never negative: an order whose validity ends at or before
// the tick it was issued for is expired from second 0.
double expiry_seconds(const Guidance& order, double coordination_dt) {
    if (order.valid_until_tick <= order.issued_tick || !(coordination_dt > 0)) {
        return 0;
    }
    return static_cast<double>(order.valid_until_tick - order.issued_tick) * coordination_dt;
}

// Release B. Where the body origin is `t` seconds into an Approach order: constant acceleration
// by constant acceleration, position and velocity integrated in closed form.
void approach_motion(const Guidance& order, double expiry, double t, Reference& out) {
    Vec3 p = order.position;
    Vec3 v = order.velocity;
    double left = t;
    const auto run = [&](double duration, Vec3 a) {
        // The state at the end of this stage, or at `t` if that is within it.
        const double s = left < duration ? left : duration;
        p = p + v * s + a * (0.5 * s * s);
        v = v + a * s;
        const bool here = left < duration;
        if (here) {
            out.acceleration = a;
        }
        left -= s;
        return here;
    };
    const double commit = order.commit_time > 0 ? order.commit_time : 0;
    const double ramp = commit < expiry ? commit : expiry;
    const double retreat = order.retreat_time > 0 ? order.retreat_time : 0;
    out.thrust = true;
    out.has_position = true;
    out.at_rest = false;
    if (!run(ramp, order.acceleration) && !run(expiry - ramp, order.coast_acceleration) &&
        !run(retreat, order.retreat_acceleration)) {
        // The brake to the rest velocity, as brake_branch, with the position it covers.
        const Vec3 from = v;
        const Vec3 error = from - order.rest_velocity;
        const double size = length(error);
        if (size > 0 && !(order.fallback_brake > 0)) {
            out.position = p + v * left;  // no brake: it can only keep what it has
            out.velocity = v;
            out.acceleration = {};
            return;
        }
        const double duration = size > 0 ? size / order.fallback_brake : 0;
        const Vec3 brake = size > 0 ? error * (-order.fallback_brake / size) : Vec3{};
        if (left < duration) {
            out.position = p + v * left + brake * (0.5 * left * left);
            out.velocity = v + brake * left;
            out.acceleration = brake;
            return;
        }
        p = p + v * duration + brake * (0.5 * duration * duration);
        out.position = p + order.rest_velocity * (left - duration);
        out.velocity = order.rest_velocity;
        out.acceleration = {};
        out.at_rest = true;
        return;
    }
    out.position = p;
    out.velocity = v;
}

void add_order(detail::Hasher& hasher, const Guidance& order) {
    hasher.add(static_cast<std::uint64_t>(order.id));
    hasher.add(static_cast<std::uint64_t>(order.kind));
    hasher.add(static_cast<std::uint64_t>(order.status));
    hasher.add(static_cast<std::uint64_t>(order.reason));
    hasher.add(static_cast<std::uint64_t>(order.phase));
    hasher.add(static_cast<std::uint64_t>(order.host_assist ? 1 : 0));
    hasher.add(order.velocity);
    hasher.add(order.acceleration);
    hasher.add(order.commit_time);
    hasher.add(order.target_position);
    hasher.add(order.target_velocity);
    hasher.add(order.target_acceleration);
    hasher.add(order.target_offset);
    hasher.add(order.position_tolerance);
    hasher.add(order.velocity_tolerance);
    hasher.add(static_cast<std::uint64_t>(order.group));
    hasher.add(static_cast<std::uint64_t>(order.anchor_kind));
    hasher.add(static_cast<std::uint64_t>(order.anchor));
    hasher.add(order.control_point);
    hasher.add(order.speed_cap);
    hasher.add(order.acceleration_cap);
    hasher.add(order.rest_velocity);
    hasher.add(order.fallback_brake);
    hasher.add(static_cast<std::uint64_t>(order.issued_tick));
    hasher.add(static_cast<std::uint64_t>(order.valid_until_tick));
    hasher.add(static_cast<std::uint64_t>(order.has_orientation ? 1 : 0));
    hasher.add(order.orientation);
    hasher.add(static_cast<std::uint64_t>(order.limiting_kind));
    hasher.add(static_cast<std::uint64_t>(order.limiting_id));
    hasher.add(order.time_to_closest);
    hasher.add(order.closest_gap);
    hasher.add(order.time_to_violation);
    // Release B. Only in an order that uses them, so that the orders of a flight without
    // sockets keep the hash they had in release A.
    if (order.has_orientation || order.kind == OrderKind::Approach) {
        hasher.add(order.angular_velocity);
        hasher.add(static_cast<std::uint64_t>(order.socket));
        hasher.add(order.position);
        hasher.add(order.coast_acceleration);
        hasher.add(order.retreat_acceleration);
        hasher.add(order.retreat_time);
    }
}

}  // namespace

// The reference motion documented in pilot.h and guidance.h. It agrees with
// detail::contingency_path / hold_path for the same order (those add the pilot's response
// delay to the hold, which is a property of the body, not of the order).
//
// Intervals are half open, [0, commit), [commit, expiry), [expiry, ...): at a boundary the
// later branch applies. The velocity is continuous across every boundary; only the
// acceleration steps.
Reference reference(const Guidance& order, double coordination_dt, double seconds) {
    Reference out;
    if (order.kind == OrderKind::None) {
        return out;  // not flown on the library's behalf: no thrust, everything zero
    }
    // Negative (and NaN) times are read as the moment of receipt.
    const double t = seconds > 0 ? seconds : 0;
    const double expiry = expiry_seconds(order, coordination_dt);
    out.expired = t >= expiry;
    if (order.has_orientation) {
        out.has_orientation = true;
        out.orientation = turned(order.orientation, order.angular_velocity, t);
        out.angular_velocity = order.angular_velocity;
    }

    switch (order.kind) {
        case OrderKind::Coast: {
            if (!out.expired) {
                out.thrust = false;
                out.velocity = order.velocity;
                return out;
            }
            brake_branch(order, order.velocity, t - expiry, out);
            return out;
        }
        case OrderKind::Velocity: {
            const double commit = order.commit_time > 0 ? order.commit_time : 0;
            if (!out.expired) {
                out.thrust = true;
                const bool ramping = t < commit;
                out.velocity = order.velocity + order.acceleration * (ramping ? t : commit);
                out.acceleration = ramping ? order.acceleration : Vec3{};
                return out;
            }
            // An order that expires inside its own commit brakes from the velocity the ramp
            // had reached then.
            const double ramped = expiry < commit ? expiry : commit;
            brake_branch(order, order.velocity + order.acceleration * ramped, t - expiry, out);
            return out;
        }
        case OrderKind::Hold: {
            if (!out.expired) {
                out.thrust = true;
                out.has_position = true;
                out.position = order.target_position + order.target_velocity * t +
                               order.target_acceleration * (0.5 * t * t);
                out.velocity = order.target_velocity + order.target_acceleration * t;
                out.acceleration = order.target_acceleration;
                return out;
            }
            brake_branch(order, order.target_velocity + order.target_acceleration * expiry,
                         t - expiry, out);
            return out;
        }
        case OrderKind::Approach: {
            approach_motion(order, expiry, t, out);
            return out;
        }
        case OrderKind::None:
        case OrderKind::Stop:
            break;
    }
    // Stop is the expiry branch from second 0, whatever its validity.
    brake_branch(order, order.velocity, t, out);
    return out;
}

// The planned track of the socket against the real one; see pilot.h. The shift is shortened, never
// turned, to the tolerance.
Reference reference_tracking(const Guidance& order, double coordination_dt, double seconds,
                             const SocketTrack& now) {
    Reference out = reference(order, coordination_dt, seconds);
    if (order.kind != OrderKind::Approach || out.expired) {
        return out;
    }
    const double t = seconds > 0 ? seconds : 0;
    const auto within = [](Vec3 shift, double limit) {
        const double size = length(shift);
        return size > limit ? shift * (limit / size) : shift;
    };
    out.position = out.position +
                   within(now.position - (order.target_position + order.target_velocity * t +
                                          order.target_acceleration * (0.5 * t * t)),
                          order.position_tolerance);
    out.velocity = out.velocity +
                   within(now.velocity - (order.target_velocity + order.target_acceleration * t),
                          order.velocity_tolerance);
    return out;
}

// The angle is halved until its half is at most 1/2 rad, sine and cosine are taken from their
// series there (the first term left out is below 1e-13), and the quaternion is squared
// as often as the angle was halved.
Quat turned(const Quat& orientation, Vec3 angular_velocity, double seconds) {
    Vec3 half = angular_velocity * (0.5 * seconds);
    double square = length_squared(half);
    int doublings = 0;
    while (square > 0.25 && doublings < 32) {
        half = half * 0.5;
        square *= 0.25;
        ++doublings;
    }
    const double cosine =
            1 - square / 2 *
                        (1 - square / 12 *
                                     (1 - square / 30 *
                                                  (1 - square / 56 *
                                                               (1 - square / 90 *
                                                                            (1 - square / 132)))));
    const double sine =
            1 - square / 6 *
                        (1 - square / 20 *
                                     (1 - square / 42 *
                                                  (1 - square / 72 * (1 - square / 110))));
    Quat spin{cosine, half.x * sine, half.y * sine, half.z * sine};
    for (int k = 0; k < doublings; ++k) {
        spin = spin * spin;
    }
    const Quat out = spin * orientation;
    const double size = std::sqrt(norm_squared(out));
    return {out.w / size, out.x / size, out.y / size, out.z / size};
}

// Sum (modulo 2^64) of one detail::Hasher digest per order over all of its fields in
// declaration order, each digest passed through detail::mix once more. Addition commutes,
// so the result does not depend on the order of the span; the extra mix keeps the sum from
// cancelling structure between orders that differ in a single field, and a repeated order
// changes the sum (it would vanish under xor).
std::uint64_t hash(std::span<const Guidance> orders) {
    std::uint64_t sum = 0;
    for (const Guidance& order : orders) {
        detail::Hasher hasher;
        add_order(hasher, order);
        sum += detail::mix(hasher.state, no_id, no_id, detail::channel::order_digest);
    }
    return sum;
}

}  // namespace flightweave
