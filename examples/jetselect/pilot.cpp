#include "flightweave_jetselect/pilot.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "flightweave_jetselect/rigid_body.h"

namespace fwjet {

namespace js = jetselect;
using flightweave::Guidance;
using flightweave::OrderKind;
using flightweave::Reference;
using flightweave::Vec3;
using flightweave::length;

namespace {

// The acceleration to ask for, cut back to what the order and the body's Ability allow for
// a body moving at `velocity` (rest velocity `rest`), and so that the speed relative to
// `rest` stays within Ability::max_speed after `h` seconds; a setpoint that is already above
// that speed is brought down to it within the same limits, never raised on the way. Sets
// `cut` when it was shortened.
Vec3 limited(Vec3 demand, const Guidance& order, const flightweave::Ability& ability,
             Vec3 velocity, Vec3 rest, double h, bool& cut) {
    Vec3 acceleration = demand;
    const double magnitude = length(acceleration);
    if (magnitude > 0.0) {
        const Vec3 direction = acceleration * (1.0 / magnitude);
        double limit = fwhost::attainable_acceleration(ability, direction, velocity - rest);
        if (order.acceleration_cap > 0.0) limit = std::min(limit, order.acceleration_cap);
        if (magnitude > limit) {
            acceleration = direction * limit;
            if (magnitude > limit * (1.0 + 1e-9) + 1e-12) cut = true;
        }
    }
    const double max_speed = ability.max_speed;
    if (max_speed > 0.0) {
        const Vec3 next = velocity + acceleration * h - rest;
        const double speed = length(next);
        if (speed > max_speed) {
            // Aim at the new velocity taken back onto the ball. From inside the ball that
            // never lengthens the change; from outside it the whole excess would be asked of
            // the jets in one tick, so it is shortened to the limits like any other demand.
            Vec3 shortened = (next * (max_speed / speed) + rest - velocity) * (1.0 / h);
            const double m = length(shortened);
            if (m > 0.0) {
                double limit =
                    fwhost::attainable_acceleration(ability, shortened * (1.0 / m), velocity - rest);
                if (order.acceleration_cap > 0.0) limit = std::min(limit, order.acceleration_cap);
                if (m > limit) shortened = shortened * (limit / m);
            }
            acceleration = shortened;
            cut = true;
        }
    }
    return acceleration;
}

// The same for a body that turns: the body-axis box of Ability is taken at the attitude it has.
Vec3 limited_at(const flightweave::Quat& orientation, Vec3 demand, const Guidance& order,
                const flightweave::Ability& ability, Vec3 velocity, Vec3 rest, double h, bool& cut) {
    const flightweave::Quat back = flightweave::conjugate(orientation);
    return flightweave::rotate(
        orientation, limited(flightweave::rotate(back, demand), order, ability,
                             flightweave::rotate(back, velocity), flightweave::rotate(back, rest), h,
                             cut));
}

}  // namespace

JetSelectPilot::JetSelectPilot(std::shared_ptr<const Drone> drone, std::shared_ptr<PilotLog> log,
                               fwhost::ReferenceFn reference, PilotOptions options)
    : drone_(std::move(drone)),
      log_(std::move(log)),
      reference_(std::move(reference)),
      options_(options) {}

std::unique_ptr<fwhost::Pilot> JetSelectPilot::clone() const {
    return std::make_unique<JetSelectPilot>(*this);
}

void JetSelectPilot::wake(const fwhost::BodyState& body) {
    // Whatever moved the body meanwhile was not this pilot: start from what it is now.
    memory_ = {};
    tracking_ = false;
    has_attitude_ = true;
    attitude_ = to_js(body.orientation);
    turning_ = true;
    turn_rate_ = body.angular_velocity;
}

fwhost::PilotOutput JetSelectPilot::advance(const fwhost::PilotInput& input,
                                            fwhost::BodyState& body) {
    fwhost::PilotOutput out;
    out.reference_velocity = body.velocity;
    const double h = input.dt;
    if (!(h > 0.0)) return out;

    const js::Ship& ship = drone_->ship;
    if (!has_attitude_) {
        has_attitude_ = true;
        attitude_ = to_js(body.orientation);
    }
    const Vec3 v0 = body.velocity;
    const Guidance* const order = input.order;

    // --- 1, 2. The reference motion, and the setpoint shaped from it.
    bool idle = false;    // OrderKind::None: not ours to fly
    bool thrust = false;  // a translation goal is given this tick
    bool cut = false;     // the limiter shortened the demand
    bool station = false; // keeping a point (Hold)
    bool approach = false;  // flying the path of an Approach order
    Vec3 feedforward{};   // m/s^2, the setpoint's change over this tick
    Vec3 control_point{};
    Reference next;
    if (order != nullptr) {
        if (!tracking_ || tracked_tick_ != order->issued_tick) {
            // A new order: its reference starts from the realised state, and so do we.
            tracking_ = true;
            tracked_tick_ = order->issued_tick;
            setpoint_ = v0;
            reference_position_ = body.position;
        }
        idle = order->kind == OrderKind::None;
        control_point = order->control_point;
        approach = order->kind == OrderKind::Approach;
        if (approach) control_point = {};  // the path is that of the body origin
        Reference now = reference_(*order, input.coordination_dt, input.seconds);
        if (input.socket != nullptr) {
            now = fwhost::follow_socket(now, *order, input.seconds, *input.socket);
        }
        next = reference_(*order, input.coordination_dt, input.seconds + h);
        thrust = !idle && next.thrust;
        if (thrust) {
            Vec3 demand{};
            if (now.has_position && next.has_position) {
                // Station keeping on same-instant data: the control point against the point
                // to keep, closing at a bounded speed.
                const Vec3 point =
                    body.position + flightweave::rotate(body.orientation, control_point);
                const double w = options_.hold_frequency;
                Vec3 closing = (now.position - point) * (w / 2.0);
                double closing_cap = !approach && order->speed_cap > 0.0 ? order->speed_cap
                                                                         : flightweave::infinity;
                if (order->velocity_tolerance > 0.0) {
                    closing_cap = std::min(
                        closing_cap, options_.hold_closing_fraction * order->velocity_tolerance);
                }
                const double closing_speed = length(closing);
                if (closing_speed > closing_cap) closing = closing * (closing_cap / closing_speed);
                demand = now.acceleration + (now.velocity + closing - setpoint_) * (2.0 * w);
                out.tracking_error = length(now.position - point);
                station = !approach;
            } else {
                // Be on the reference velocity at the end of the tick.
                demand = (next.velocity - setpoint_) * (1.0 / h);
                out.tracking_error = length(reference_position_ - body.position);
            }
            feedforward = turning_ ? limited_at(body.orientation, demand, *order, input.ability,
                                                setpoint_, order->rest_velocity, h, cut)
                                   : limited(demand, *order, input.ability, setpoint_,
                                             order->rest_velocity, h, cut);
            if (cut) out.shortfall = length(demand - feedforward);
        }
        // Trapezoid: exact for the piecewise-linear reference velocity.
        reference_position_ =
            reference_position_ + (thrust ? (now.velocity + next.velocity) * (h / 2.0) : v0 * h);
    }

    // --- The attitude setpoint: it turns as the order asks, within the limits of the body. Until
    // an order asks for an attitude the body keeps the one it started with.
    const bool asked_to_turn = !idle && next.has_orientation;
    if (asked_to_turn && !turning_) {
        turning_ = true;
        attitude_ = to_js(body.orientation);
        turn_rate_ = body.angular_velocity;
    }
    // Every order but a Hold speaks of the body origin: the control point of a body that turns has
    // a velocity of its own, and the attitude decides where it is.
    if (turning_ && !station) control_point = {};
    const Vec3 rate_now = turn_rate_;
    Vec3 rate_next = turn_rate_;
    if (turning_ && !idle && order != nullptr) {
        const flightweave::Quat from = from_js(attitude_);
        const Reference wanted = reference_(*order, input.coordination_dt, input.seconds);
        rate_next = fwhost::steer_turn(
            from, rate_now, wanted.has_orientation ? wanted.orientation : from,
            wanted.has_orientation ? wanted.angular_velocity : Vec3{},
            input.ability.turn_rate * options_.turn_rate_fraction,
            input.ability.turn_acceleration * options_.turn_acceleration_fraction, h,
            options_.turn);
    }

    // --- 3, 4. One command, one jetselect::step.
    js::Wrench wrench{};
    bool thruster_saturated = false;
    double shortfall = 0.0;  // m/s^2 of the feedforward the jets did not deliver
    if (!idle) {
        js::OrientationGoal keep;
        keep.orientation = attitude_;
        if (turning_) keep.angular_velocity = to_js(rate_now);
        js::Command command;
        command.attitude = js::Attitude::orientation(keep);
        if (thrust) {
            js::MatchGoal goal;
            goal.target.velocity = to_js(setpoint_);
            goal.target.acceleration = to_js(feedforward);
            goal.control_point = to_js(control_point);
            command.translation = js::Translation::match(goal);
        } else {
            command.translation = js::Translation::free();
        }
        const auto started = std::chrono::steady_clock::now();
        const js::StepResult result = js::step(ship, to_js(body), command, memory_, h);
        const double spent =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        memory_ = result.memory;
        wrench = sum_of_nozzle_forces(ship, result, drone_->true_body.center_of_mass);

        // Did the jets deliver the feedforward? jetselect's own report cannot say: it cuts
        // its request back to what the layout can do before allocating (so the force
        // fraction stays 1), and it calls a goal Saturated only once the velocity error has
        // grown past the goal's tolerance, which is never the case on the first tick after
        // the setpoint was re-based. So the pilot compares what it asked for with the force
        // that came back, in jetselect's own model of the body (nominal mass: a wrong mass
        // is tracking error, not saturation), and counts a shortfall when a jet is at its cap.
        const js::Report& report = result.report;
        const std::size_t outlets = std::min(result.thrusters.size(), ship.thrusters.size());
        bool at_cap = false;
        for (std::size_t i = 0; i < outlets; ++i) at_cap = at_cap || result.thrusters[i].at_limit;
        const double asked = length(feedforward);
        if (thrust && at_cap && asked > 0.0 && ship.body.mass > 0.0) {
            const js::Wrench nominal = sum_of_nozzle_forces(ship, result, ship.body.center_of_mass);
            const Vec3 delivered = flightweave::rotate(body.orientation, from_js(nominal.force)) *
                                   (1.0 / ship.body.mass);
            shortfall = asked - flightweave::dot(delivered, feedforward) / asked;
            if (shortfall < 1e-6 * asked + 1e-9) shortfall = 0.0;
        }
        out.shortfall = std::max(out.shortfall, shortfall);
        thruster_saturated = shortfall > 0.0 || report.status == js::Status::Saturated ||
                             report.status == js::Status::Underactuated ||
                             report.force_fraction < 1.0 - 1e-6 ||
                             report.torque_fraction < 1.0 - 1e-6;
        if (log_) {
            PilotLog& log = *log_;
            ++log.steps;
            log.step_seconds += spent;
            const std::size_t status = static_cast<std::size_t>(report.status);
            if (status < log.status.size()) ++log.status[status];
            if (thruster_saturated) ++log.thruster_saturated_ticks;
            log.max_shortfall = std::max(log.max_shortfall, shortfall);
            log.min_force_fraction = std::min(log.min_force_fraction, report.force_fraction);
            log.min_torque_fraction = std::min(log.min_torque_fraction, report.torque_fraction);
            log.max_force_error = std::max(
                log.max_force_error, js::length(report.achieved.force - report.requested.force));
            log.propellant += report.propellant_flow * h;
            for (std::size_t i = 0; i < outlets; ++i) {
                const js::ThrusterOutput& output = result.thrusters[i];
                log.impulse += output.thrust * h;
                if (i < drone_->is_main.size() && drone_->is_main[i] != 0) {
                    log.max_main_thrust =
                        std::max(log.max_main_thrust, std::max(output.thrust, js::length(output.force)));
                } else {
                    log.max_trim_throttle = std::max(log.max_trim_throttle, output.throttle);
                }
            }
        }
    }

    // What pushes the body and is nobody's order acts on its centre of mass.
    if (input.push != Vec3{}) {
        const Vec3 force = flightweave::rotate(flightweave::conjugate(body.orientation),
                                               input.push * drone_->true_body.mass);
        wrench.force = wrench.force + to_js(force);
    }

    // --- 5. The forces act on the rigid body, once.
    integrate(body, drone_->true_body, wrench, h);

    // --- 6. What happened.
    if (thrust) {
        setpoint_ = setpoint_ + feedforward * h;
    } else {
        setpoint_ = body.velocity;
    }
    if (turning_) {
        if (idle || order == nullptr) {
            attitude_ = to_js(body.orientation);
            turn_rate_ = body.angular_velocity;
        } else {
            attitude_ = to_js(
                fwhost::turned_by(from_js(attitude_), (rate_now + rate_next) * (h / 2.0)));
            turn_rate_ = rate_next;
        }
    }
    out.acceleration = (body.velocity - v0) * (1.0 / h);
    out.saturated = cut || thruster_saturated;
    out.reference_velocity = thrust ? next.velocity : body.velocity;
    if (log_) {
        PilotLog& log = *log_;
        ++log.ticks;
        if (idle) ++log.idle_ticks;
        if (cut) ++log.limiter_ticks;
        if (thrust) {
            log.max_velocity_error =
                std::max(log.max_velocity_error, length(body.velocity - setpoint_));
            log.max_commanded_acceleration =
                std::max(log.max_commanded_acceleration, length(feedforward));
        }
        if (station) {
            log.max_station_error = std::max(log.max_station_error, out.tracking_error);
            if (order->position_tolerance > 0.0) {
                log.max_station_error_ratio =
                    std::max(log.max_station_error_ratio,
                             out.tracking_error / order->position_tolerance);
            }
        } else if (approach) {
            log.max_approach_error = std::max(log.max_approach_error, out.tracking_error);
        } else {
            log.max_reference_error = std::max(log.max_reference_error, out.tracking_error);
        }
        log.max_acceleration = std::max(log.max_acceleration, length(out.acceleration));
        log.max_attitude_error =
            std::max(log.max_attitude_error, angle_between(from_js(attitude_), body.orientation));
        log.max_angular_speed = std::max(log.max_angular_speed, length(body.angular_velocity));
    }
    return out;
}

}  // namespace fwjet
