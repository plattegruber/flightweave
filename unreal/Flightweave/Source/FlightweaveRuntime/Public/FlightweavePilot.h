// From a flightweave order to what a pilot in Unreal does this physics tick. Engine-free, so
// it is compiled and tested without Unreal (see unreal/tests).
//
// An order is a reference motion, not a setpoint (flightweave/guidance.h). pilot_order()
// evaluates that motion with flightweave::reference(), the one definition of what an order
// means, and converts the result to Unreal world units. Call it every physics tick with the
// time since the order arrived; never hand a pilot the order's end state and let it get there
// at full thrust.
#pragma once

#include <cmath>
#include <cstdint>

#include "FlightweaveUnits.h"
#include "flightweave/guidance.h"
#include "flightweave/pilot.h"

namespace flightweave_unreal {

enum class PilotMode : std::uint8_t {
    // OrderKind::None (and the reserved Approach): flightweave does not fly this body. Leave
    // it to whoever does.
    Release,
    // Apply no force; the body keeps its velocity.
    Free,
    // Have `velocity` now, changing at `acceleration`.
    Velocity,
    // Keep the control point on `location`, which moves at `velocity`.
    Station,
};

// Lengths in cm, Unreal world axes, at the instant asked for.
template <class Vector>
struct PilotOrder {
    PilotMode mode = PilotMode::Release;
    Vector velocity{};       // cm/s, world: the velocity to have now
    Vector acceleration{};   // cm/s^2, world: its rate of change (feedforward)
    Vector location{};       // cm, world; Station only: where the control point belongs now
    Vector control_point{};  // cm, body axes: the point of the body that `location` is for
    // cm/s, relative to the rest velocity (Station: to the point). Guidance::speed_cap: never
    // below the speed of `velocity` relative to the rest velocity, so it may be enforced.
    double max_speed = 0;
    double max_acceleration = 0;  // cm/s^2; the pilot must not exceed it
    double closing_speed = 0;     // cm/s; Station only: cap on the speed of closing on the point
    bool expired = false;         // the order ran out; this is its braking branch
    bool at_rest = false;         // that branch has reached the rest velocity
};

// What `order` asks for `seconds` after it was received. `frame` must be the frame the order
// was issued in, advanced to that same instant (advance()); `coordination_dt` is Clock::dt.
// A Station closes on its point at no more than `closing_fraction` of the order's velocity
// tolerance (and never above its speed cap), so that station keeping cannot itself break the
// arrival condition; the reference host uses the same rule.
template <class Vector>
PilotOrder<Vector> pilot_order(const WorldFrame& frame, const flightweave::Guidance& order,
                               double coordination_dt, double seconds,
                               double closing_fraction = 0.5) {
    PilotOrder<Vector> out;
    // Approach is reserved for a later release and never issued by this one; like None it is
    // not something this boundary may fly.
    if (order.kind == flightweave::OrderKind::None ||
        order.kind == flightweave::OrderKind::Approach) {
        return out;
    }
    const flightweave::Reference r = flightweave::reference(order, coordination_dt, seconds);
    out.mode = !r.thrust ? PilotMode::Free
                         : r.has_position ? PilotMode::Station : PilotMode::Velocity;
    out.velocity = unreal_velocity<Vector>(frame, r.velocity);
    out.acceleration = centimetres<Vector>(r.acceleration);
    out.control_point = centimetres<Vector>(order.control_point);
    out.max_speed = centimetres(order.speed_cap);
    out.max_acceleration = centimetres(order.acceleration_cap);
    out.expired = r.expired;
    out.at_rest = r.at_rest;
    if (r.has_position) {
        out.location = unreal_position<Vector>(frame, r.position);
        // The reference host's rule, term for term (host/src/pilot.cpp).
        double closing = order.speed_cap > 0 ? order.speed_cap : flightweave::infinity;
        if (order.velocity_tolerance > 0) {
            const double gentle = closing_fraction * order.velocity_tolerance;
            if (gentle < closing) closing = gentle;
        }
        out.closing_speed = centimetres(closing);
    }
    return out;
}

// For a pilot that can only be told a velocity, such as jetselect's flight computer component
// (SetTargetVelocity): the world velocity (cm/s) to ask for now. For Free and Velocity it is
// the reference velocity. For a Station it adds a term that closes on the point at
// `frequency / 2` per second of the distance left, capped at closing_speed: the outer half of
// a critically damped loop of natural frequency `frequency` (rad/s) whose inner half is the
// pilot's own velocity tracking. `control_point_location` is where the control point is now,
// cm, world.
template <class Vector>
Vector tracking_velocity(const PilotOrder<Vector>& order, const Vector& control_point_location,
                         double frequency = 2.0) {
    if (order.mode != PilotMode::Station) return order.velocity;
    flightweave::Vec3 closing =
        (plain(order.location) - plain(control_point_location)) * (frequency / 2.0);
    const double speed = flightweave::length(closing);
    if (speed > order.closing_speed) {
        closing = order.closing_speed > 0 ? closing * (order.closing_speed / speed)
                                          : flightweave::Vec3{};
    }
    return plain<Vector>(plain(order.velocity) + closing);
}

}  // namespace flightweave_unreal
