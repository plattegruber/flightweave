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

namespace {

// An Approach order by superposition. An acceleration a that acts from `begin` to `end` has, at
// time t, added a * (time it has acted) to the velocity and, to the position, half a square while
// it acts and a straight line after.
struct Superposed {
    Vec3 position{};
    Vec3 velocity{};
    void add(Vec3 a, double begin, double end, double t) {
        const double acted = std::clamp(t, begin, std::max(begin, end)) - begin;
        const double after = std::max(t - begin - acted, 0.0);
        velocity = velocity + a * acted;
        position = position + a * (acted * (0.5 * acted + after));
    }
};

Reference approach_model(const Guidance& order, double expiry, double t) {
    const double commit = std::clamp(order.commit_time, 0.0, expiry);
    const double out = expiry + std::max(order.retreat_time, 0.0);
    const auto at = [&](double when) {
        Superposed s;
        s.position = order.position + order.velocity * when;
        s.velocity = order.velocity;
        s.add(order.acceleration, 0.0, commit, when);
        s.add(order.coast_acceleration, commit, expiry, when);
        s.add(order.retreat_acceleration, expiry, out, when);
        return s;
    };
    // The brake to the rest velocity begins where the retreat ends, against the velocity it left.
    const Vec3 excess = at(out).velocity - order.rest_velocity;
    const double speed = length(excess);
    const bool brakes = speed > 0.0 && order.fallback_brake > 0.0;
    const double stop = brakes ? out + speed / order.fallback_brake : out;
    const Vec3 brake = brakes ? excess * (-order.fallback_brake / speed) : Vec3{};

    Superposed now = at(t);
    now.add(brake, out, stop, t);
    Reference r;
    r.thrust = true;
    r.has_position = true;
    r.position = now.position;
    r.velocity = now.velocity;
    r.expired = t >= expiry;
    if (t < commit) {
        r.acceleration = order.acceleration;
    } else if (t < expiry) {
        r.acceleration = order.coast_acceleration;
    } else if (t < out) {
        r.acceleration = order.retreat_acceleration;
    } else if (t < stop) {
        r.acceleration = brake;
    } else if (brakes || speed == 0.0) {
        r.velocity = order.rest_velocity;
        r.at_rest = true;
    }
    return r;
}

// Everything about an order but the attitude it asks for.
Reference motion_model(const Guidance& order, double coordination_dt, double seconds) {
    Reference r;
    if (order.kind == OrderKind::None) return r;
    const double expiry =
        order.valid_until_tick > order.issued_tick
            ? static_cast<double>(order.valid_until_tick - order.issued_tick) * coordination_dt
            : 0.0;
    if (order.kind == OrderKind::Approach) {
        return approach_model(order, expiry, std::max(seconds, 0.0));
    }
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

}  // namespace

flightweave::Reference reference_model(const Guidance& order, double coordination_dt,
                                       double seconds) {
    Reference r = motion_model(order, coordination_dt, seconds);
    if (order.kind != OrderKind::None && order.has_orientation) {
        r.has_orientation = true;
        r.orientation =
            turned_by(order.orientation, order.angular_velocity * std::max(seconds, 0.0));
        r.angular_velocity = order.angular_velocity;
    }
    return r;
}

flightweave::Reference follow_socket(const Reference& reference, const Guidance& order,
                                     double seconds, const flightweave::SocketTrack& now) {
    Reference r = reference;
    if (order.kind != OrderKind::Approach || r.expired) return r;
    const double t = std::max(seconds, 0.0);
    const Vec3 expected_velocity = order.target_velocity + order.target_acceleration * t;
    const Vec3 expected_position =
        order.target_position + (order.target_velocity + expected_velocity) * (t / 2.0);
    Vec3 shift = now.position - expected_position;
    if (length(shift) > order.position_tolerance) {
        shift = shift * (order.position_tolerance / length(shift));
    }
    Vec3 drift = now.velocity - expected_velocity;
    if (length(drift) > order.velocity_tolerance) {
        drift = drift * (order.velocity_tolerance / length(drift));
    }
    r.position = r.position + shift;
    r.velocity = r.velocity + drift;
    return r;
}

// --- Attitude ----------------------------------------------------------------------------

flightweave::Quat rotation(Vec3 v) {
    const double angle = length(v);
    // sin(x/2)/x, by its series where the division would lose it.
    const double s = angle > 1e-6 ? std::sin(angle / 2.0) / angle : 0.5 - angle * angle / 48.0;
    return {std::cos(angle / 2.0), v.x * s, v.y * s, v.z * s};
}

Vec3 rotation_between(const flightweave::Quat& from, const flightweave::Quat& to) {
    flightweave::Quat d = to * flightweave::conjugate(from);
    if (d.w < 0.0) d = {-d.w, -d.x, -d.y, -d.z};
    const Vec3 v{d.x, d.y, d.z};
    const double s = length(v);
    return s > 1e-12 ? v * (2.0 * std::atan2(s, d.w) / s) : v * 2.0;
}

flightweave::Quat turned_by(const flightweave::Quat& orientation, Vec3 v) {
    const flightweave::Quat q = rotation(v) * orientation;
    const double n = std::sqrt(flightweave::norm_squared(q));
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

Vec3 steer_turn(const flightweave::Quat& orientation, Vec3 rate, const flightweave::Quat& target,
                Vec3 target_rate, double max_rate, double max_acceleration, double h,
                const TurnOptions& options) {
    const Vec3 error = rotation_between(orientation, target);
    const double left = length(error);
    Vec3 wanted = target_rate;
    const double base = length(target_rate);
    if (base > max_rate) {
        wanted = target_rate * (max_rate / base);  // it cannot keep up; the best it has
    } else if (left > 0.0) {
        const Vec3 way = error * (1.0 / left);
        const double b = dot(target_rate, way);
        // The largest s with |target_rate + way s| <= max_rate.
        const double room = std::sqrt(b * b + (max_rate * max_rate - base * base)) - b;
        const double turn = std::min(
            {options.gain * left,
             std::sqrt(2.0 * options.brake_fraction * max_acceleration * left), room});
        wanted = target_rate + way * turn;
    }
    Vec3 change = wanted - rate;
    const double most = max_acceleration * h;
    const double size = length(change);
    if (size > most) change = change * (most / size);
    return rate + change;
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

void ReferencePilot::wake(const BodyState& body) {
    tracking_ = false;
    reference_position_ = body.position;
    thrust_ = {};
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
        // The time on the order's timeline this pilot believes it is.
        const auto believed = [&](double seconds) {
            if (options_.retreat_delay <= 0.0 || order.kind != OrderKind::Approach) return seconds;
            const double expiry = static_cast<double>(order.valid_until_tick - order.issued_tick) *
                                  input.coordination_dt;
            if (seconds < expiry) return seconds;
            return std::max(seconds - options_.retreat_delay, std::nextafter(expiry, 0.0));
        };
        const double begin = believed(input.seconds);
        const double end = believed(input.seconds + h);
        // Such a pilot has no path of positions while it is late: it flies on by feel.
        const bool late = end < input.seconds + h;
        Reference now = reference_(order, input.coordination_dt, begin);
        if (input.socket != nullptr) {
            now = follow_socket(now, order, input.seconds, *input.socket);
        }
        target = reference_(order, input.coordination_dt, end);
        thrust = target.thrust;
        if (thrust && target.has_position && late) {
            demand = target.acceleration;
        } else if (thrust && target.has_position) {
            // Station keeping, evaluated at the start of the step against same-instant data.
            // The point of a Hold is where the control point belongs, so the loop closes on
            // the control point: its position and its velocity, not the body origin's.
            // An Approach places the body origin itself.
            const bool approach = order.kind == OrderKind::Approach;
            const Vec3 arm = approach ? Vec3{}
                                      : flightweave::rotate(body.orientation, order.control_point);
            const Vec3 point = body.position + arm;
            const Vec3 point_velocity = v0 + flightweave::cross(body.angular_velocity, arm);
            const double w = options_.hold_frequency;
            Vec3 closing = (now.position - point) * (w / 2.0);
            double closing_cap =
                !approach && order.speed_cap > 0.0 ? order.speed_cap : flightweave::infinity;
            if (order.velocity_tolerance > 0.0) {
                closing_cap =
                    std::min(closing_cap, options_.hold_closing_fraction * order.velocity_tolerance);
            }
            const double closing_speed = length(closing);
            if (closing_speed > closing_cap) closing = closing * (closing_cap / closing_speed);
            demand = now.acceleration + (now.velocity + closing - point_velocity) * (2.0 * w);
            out.tracking_error = length(now.position - point);
        } else if (thrust && (options_.feed_forward || options_.thrust_lag > 0.0)) {
            demand = now.acceleration + (now.velocity - v0) * (2.0 * options_.hold_frequency);
            out.tracking_error = length(reference_position_ - body.position);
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

    // What the body can do along a direction given in reference axes.
    const auto attainable = [&](Vec3 direction) {
        if (options_.turns && input.ability.has_axis_limits) {
            const flightweave::Quat back = flightweave::conjugate(body.orientation);
            return attainable_acceleration(input.ability, flightweave::rotate(back, direction),
                                           flightweave::rotate(back, v0 - rest));
        }
        return attainable_acceleration(input.ability, direction, v0 - rest);
    };
    Vec3 acceleration{};
    if (thrust) {
        acceleration = demand;
        const double magnitude = length(acceleration);
        if (magnitude > 0.0) {
            const Vec3 direction = acceleration * (1.0 / magnitude);
            double limit = attainable(direction);
            if (input.order->acceleration_cap > 0.0) {
                limit = std::min(limit, input.order->acceleration_cap);
            }
            if (magnitude > limit) {
                acceleration = direction * limit;
                out.saturated = magnitude > limit * (1.0 + 1e-9) + 1e-12;
                out.shortfall = magnitude - limit;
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
                    double limit = attainable(limited * (1.0 / m));
                    if (input.order->acceleration_cap > 0.0) {
                        limit = std::min(limit, input.order->acceleration_cap);
                    }
                    if (m > limit) limited = limited * (limit / m);
                }
                out.shortfall = length(demand - limited);
                acceleration = limited;
                out.saturated = true;
            }
        }
    }

    // What comes of it, and what else pulls.
    if (options_.thrust_gain != 1.0) acceleration = acceleration * options_.thrust_gain;
    if (options_.thrust_lag > 0.0) {
        thrust_ = thrust_ + (acceleration - thrust_) * (h / (options_.thrust_lag + h));
        acceleration = thrust_;
    }
    if (input.push != Vec3{}) acceleration = acceleration + input.push;

    // The attitude, on its own: bounded rate, bounded angular acceleration.
    if (options_.turns) {
        Vec3 rate = body.angular_velocity;
        if (input.order != nullptr && input.order->kind != OrderKind::None &&
            input.ability.turn_acceleration > 0.0) {
            const Reference wanted =
                reference_(*input.order, input.coordination_dt, input.seconds);
            const flightweave::Quat to = wanted.has_orientation
                                             ? wanted.orientation * rotation(options_.attitude_bias)
                                             : body.orientation;
            const Vec3 at = wanted.has_orientation ? wanted.angular_velocity : Vec3{};
            rate = steer_turn(body.orientation, rate, to, at, input.ability.turn_rate,
                              input.ability.turn_acceleration, h, options_.turn);
        }
        body.orientation = turned_by(body.orientation, (body.angular_velocity + rate) * (h / 2.0));
        body.angular_velocity = rate;
    }

    // Constant acceleration over the step: the only way position and velocity change.
    body.position = body.position + v0 * h + acceleration * (h * h / 2.0);
    body.velocity = v0 + acceleration * h;
    out.acceleration = acceleration;
    out.reference_velocity = thrust ? target.velocity : body.velocity;
    return out;
}

}  // namespace fwhost
