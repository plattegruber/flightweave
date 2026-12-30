#include "flightweave_host/pilot.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace fwhost {

using flightweave::Guidance;
using flightweave::OrderKind;
using flightweave::Reference;
using flightweave::dot;
using flightweave::length;

flightweave::Reference reference_model(const Guidance& order, double coordination_dt,
                                       double seconds) {
    Reference r;
    // FLIGHTWEAVE_STUB: Approach (release B) is not modelled here yet; no step() issues it.
    if (order.kind == OrderKind::None || order.kind == OrderKind::Approach) return r;
    const double expiry =
        order.valid_until_tick > order.issued_tick
            ? static_cast<double>(order.valid_until_tick - order.issued_tick) * coordination_dt
            : 0.0;
    const bool stop = order.kind == OrderKind::Stop;
    if (!stop && seconds < expiry) {
        switch (order.kind) {
            case OrderKind::Coast:
                r.thrust = false;
                r.velocity = order.velocity;
                return r;
            case OrderKind::Velocity: {
                const double t = std::min(seconds, order.commit_time);
                r.thrust = true;
                r.velocity = order.velocity + order.acceleration * std::max(t, 0.0);
                r.acceleration = seconds < order.commit_time ? order.acceleration : Vec3{};
                return r;
            }
            case OrderKind::Hold:
                r.thrust = true;
                r.has_position = true;
                r.position = order.target_position + order.target_velocity * seconds +
                             order.target_acceleration * (seconds * seconds / 2.0);
                r.velocity = order.target_velocity + order.target_acceleration * seconds;
                r.acceleration = order.target_acceleration;
                return r;
            default:
                return r;
        }
    }
    // The Stop branch: from the velocity the reference had when it began.
    Vec3 at_expiry = order.velocity;
    double since = seconds;
    if (!stop) {
        since = seconds - expiry;
        if (order.kind == OrderKind::Velocity) {
            at_expiry = order.velocity +
                        order.acceleration * std::max(std::min(expiry, order.commit_time), 0.0);
        } else if (order.kind == OrderKind::Hold) {
            at_expiry = order.target_velocity + order.target_acceleration * expiry;
        }
    }
    const Vec3 excess = at_expiry - order.rest_velocity;
    const double speed = length(excess);
    r.thrust = true;
    r.expired = !stop;
    if (speed <= order.fallback_brake * since || speed == 0.0) {
        r.velocity = order.rest_velocity;
        r.at_rest = true;
        return r;
    }
    const Vec3 direction = excess * (1.0 / speed);
    r.velocity = at_expiry - direction * (order.fallback_brake * since);
    r.acceleration = -direction * order.fallback_brake;
    return r;
}

double attainable_acceleration(const flightweave::Ability& ability, Vec3 direction,
                               Vec3 relative_velocity) {
    const double authority = std::clamp(ability.authority, 0.0, 1.0);
    const double speed = length(relative_velocity);
    double limit = ability.max_acceleration;
    if (speed > 0.0) {
        const double c = dot(direction, relative_velocity) / speed;
        if (c < 0.0 && ability.max_braking > 0.0 && ability.max_acceleration > 0.0) {
            const double along = c / ability.max_braking;
            const double across2 =
                std::max(0.0, 1.0 - c * c) / (ability.max_acceleration * ability.max_acceleration);
            limit = 1.0 / std::sqrt(along * along + across2);
        }
    }
    if (ability.has_axis_limits) {
        const double parts[3] = {direction.x, direction.y, direction.z};
        const double positive[3] = {ability.axis_positive.x, ability.axis_positive.y,
                                    ability.axis_positive.z};
        const double negative[3] = {ability.axis_negative.x, ability.axis_negative.y,
                                    ability.axis_negative.z};
        for (int i = 0; i < 3; ++i) {
            if (parts[i] > 0.0) limit = std::min(limit, positive[i] / parts[i]);
            if (parts[i] < 0.0) limit = std::min(limit, negative[i] / -parts[i]);
        }
    }
    return std::max(0.0, limit * authority);
}

ReferencePilot::ReferencePilot(ReferenceFn reference, ReferencePilotOptions options)
    : reference_(std::move(reference)), options_(options) {}

std::unique_ptr<Pilot> ReferencePilot::clone() const {
    return std::make_unique<ReferencePilot>(*this);
}

PilotOutput ReferencePilot::advance(const PilotInput& input, BodyState& body) {
    PilotOutput out;
    const double h = input.dt;
    const Vec3 v0 = body.velocity;
    Vec3 demand{};
    Vec3 rest{};
    bool thrust = false;
    Reference target;

    if (input.order != nullptr && h > 0.0) {
        const Guidance& order = *input.order;
        rest = order.rest_velocity;
        if (!tracking_ || tracked_tick_ != order.issued_tick) {
            tracking_ = true;
            tracked_tick_ = order.issued_tick;
            reference_position_ = body.position;
        }
        const Reference now = reference_(order, input.coordination_dt, input.seconds);
        target = reference_(order, input.coordination_dt, input.seconds + h);
        thrust = target.thrust;
        if (thrust && target.has_position) {
            // Station keeping, evaluated at the start of the step against same-instant data.
            // The point of a Hold is where the control point belongs, so the loop closes on
            // the control point: its position and its velocity, not the body origin's.
            const Vec3 arm = flightweave::rotate(body.orientation, order.control_point);
            const Vec3 point = body.position + arm;
            const Vec3 point_velocity = v0 + flightweave::cross(body.angular_velocity, arm);
            const double w = options_.hold_frequency;
            Vec3 closing = (now.position - point) * (w / 2.0);
            double closing_cap = order.speed_cap > 0.0 ? order.speed_cap : flightweave::infinity;
            if (order.velocity_tolerance > 0.0) {
                closing_cap =
                    std::min(closing_cap, options_.hold_closing_fraction * order.velocity_tolerance);
            }
            const double closing_speed = length(closing);
            if (closing_speed > closing_cap) closing = closing * (closing_cap / closing_speed);
            demand = now.acceleration + (now.velocity + closing - point_velocity) * (2.0 * w);
            out.tracking_error = length(now.position - point);
        } else if (thrust) {
            const double gain =
                options_.velocity_gain > 0.0 ? std::min(options_.velocity_gain, 1.0 / h) : 1.0 / h;
            demand = (target.velocity - v0) * gain;
            out.tracking_error = length(reference_position_ - body.position);
        }
        // Trapezoid: exact for the piecewise-linear reference velocity.
        reference_position_ =
            reference_position_ + (thrust ? (now.velocity + target.velocity) * (h / 2.0) : v0 * h);
    }

    Vec3 acceleration{};
    if (thrust) {
        acceleration = demand;
        const double magnitude = length(acceleration);
        if (magnitude > 0.0) {
            const Vec3 direction = acceleration * (1.0 / magnitude);
            double limit = attainable_acceleration(input.ability, direction, v0 - rest);
            if (input.order->acceleration_cap > 0.0) {
                limit = std::min(limit, input.order->acceleration_cap);
            }
            if (magnitude > limit) {
                acceleration = direction * limit;
                out.saturated = magnitude > limit * (1.0 + 1e-9) + 1e-12;
            }
        }
        // Speed limit relative to the rest velocity: aim at the new velocity taken back onto
        // the ball |v - rest| <= max_speed, with no more acceleration than the clamp above
        // allows in that direction. For a body inside the ball the projection never lengthens
        // the change and shortening it cannot push the speed back out. A body that is
        // outside it (moved to a group on a faster frame, or started too fast) cannot be back
        // within one step: it brakes toward the ball at what it has, its speed never rises
        // on the way (the aim is inside the ball of its present speed), and every such step
        // is reported as saturated. The excess is never simply written off.
        const double max_speed = input.ability.max_speed;
        if (max_speed > 0.0) {
            const Vec3 next = v0 + acceleration * h - rest;
            const double speed = length(next);
            if (speed > max_speed) {
                const Vec3 capped = next * (max_speed / speed);
                Vec3 limited = (capped + rest - v0) * (1.0 / h);
                const double m = length(limited);
                if (m > 0.0) {
                    double limit =
                        attainable_acceleration(input.ability, limited * (1.0 / m), v0 - rest);
                    if (input.order->acceleration_cap > 0.0) {
                        limit = std::min(limit, input.order->acceleration_cap);
                    }
                    if (m > limit) limited = limited * (limit / m);
                }
                acceleration = limited;
                out.saturated = true;
            }
        }
    }

    // Constant acceleration over the step: the only way position and velocity change.
    body.position = body.position + v0 * h + acceleration * (h * h / 2.0);
    body.velocity = v0 + acceleration * h;
    out.acceleration = acceleration;
    out.reference_velocity = thrust ? target.velocity : body.velocity;
    return out;
}

}  // namespace fwhost
