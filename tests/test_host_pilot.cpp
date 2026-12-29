// The reference pilot: it follows the reference motion of an order with bounded acceleration
// and bounded speed, and never changes velocity any other way.
//
// These tests give the pilot the host's own reading of the documented timeline
// (reference_model), which is tested here first against the comments in guidance.h and
// pilot.h, so that the host is checked independently of flightweave::reference.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <memory>

#include "flightweave_host/pilot.h"

using namespace fwhost;
using Catch::Approx;
using flightweave::Guidance;
using flightweave::OrderKind;
using flightweave::Reference;
using flightweave::length;

namespace {

constexpr double cdt = 0.05;       // coordination period
constexpr double h = 1.0 / 60.0;   // physics step

flightweave::Ability school_ability() {
    flightweave::Ability a;
    a.max_speed = 14.0;
    a.max_acceleration = 2.0;
    a.max_braking = 2.0;
    return a;
}

Guidance velocity_order(Vec3 velocity, Vec3 acceleration) {
    Guidance g;
    g.id = 1;
    g.kind = OrderKind::Velocity;
    g.velocity = velocity;
    g.acceleration = acceleration;
    g.commit_time = cdt;
    g.issued_tick = 10;
    g.valid_until_tick = 12;  // one period of commit, one of grace
    g.fallback_brake = 1.7;
    g.acceleration_cap = 1.8;
    g.speed_cap = 13.3;
    return g;
}

struct Flight {
    double peak_acceleration = 0;
    double peak_speed = 0;
    double worst_integration_error = 0;
    bool saturated = false;
};

// Flies `steps` physics steps under one order, checking the bookkeeping every step.
Flight fly(Pilot& pilot, const Guidance* order, const flightweave::Ability& ability,
           BodyState& body, int steps, int first_step = 0) {
    Flight flight;
    for (int k = 0; k < steps; ++k) {
        PilotInput input;
        input.order = order;
        input.coordination_dt = cdt;
        input.seconds = (first_step + k) * h;
        input.dt = h;
        input.ability = ability;
        const BodyState before = body;
        const PilotOutput out = pilot.advance(input, body);
        // What it reports is what happened, and position moved by exactly that much.
        const Vec3 dv = body.velocity - before.velocity;
        CHECK(length(dv - out.acceleration * h) < 1e-12);
        const Vec3 expected =
            before.position + before.velocity * h + out.acceleration * (h * h / 2);
        flight.worst_integration_error =
            std::max(flight.worst_integration_error, length(body.position - expected));
        flight.peak_acceleration = std::max(flight.peak_acceleration, length(out.acceleration));
        flight.peak_speed = std::max(flight.peak_speed, length(body.velocity));
        flight.saturated = flight.saturated || out.saturated;
    }
    return flight;
}

}  // namespace

TEST_CASE("host reference model: the timeline of guidance.h", "[host][pilot]") {
    SECTION("None and Coast apply no force") {
        Guidance none;
        const Reference r = reference_model(none, cdt, 0.3);
        CHECK_FALSE(r.thrust);
        CHECK(r.velocity == Vec3{});

        Guidance coast = velocity_order({3, 0, 0}, {});
        coast.kind = OrderKind::Coast;
        coast.commit_time = 0;
        const Reference c = reference_model(coast, cdt, 0.05);
        CHECK_FALSE(c.thrust);
        CHECK(c.velocity == Vec3{3, 0, 0});
        CHECK_FALSE(c.expired);
    }
    SECTION("Velocity: ramp for the commit, hold, then brake to the rest velocity") {
        const Guidance g = velocity_order({10, 0, 0}, {0, 1.8, 0});
        const Reference start = reference_model(g, cdt, 0.0);
        CHECK(start.thrust);
        CHECK(start.velocity == Vec3{10, 0, 0});
        CHECK(start.acceleration == Vec3{0, 1.8, 0});
        const Reference mid = reference_model(g, cdt, 0.025);
        CHECK(mid.velocity.y == Approx(0.045));
        const Reference held = reference_model(g, cdt, 0.075);
        CHECK(held.velocity.y == Approx(0.09));
        CHECK(held.acceleration == Vec3{});
        CHECK_FALSE(held.expired);
        // expiry = (12 - 10) * 0.05 = 0.1 s
        const Reference expired = reference_model(g, cdt, 0.1 + 1.0);
        CHECK(expired.thrust);
        CHECK(expired.expired);
        CHECK_FALSE(expired.at_rest);
        const Vec3 at_expiry{10, 0.09, 0};
        const double speed = length(at_expiry);
        CHECK(length(expired.velocity) == Approx(speed - 1.7));
        CHECK(length(expired.acceleration) == Approx(1.7));
        // Straight back along the velocity: the direction does not turn.
        CHECK(expired.velocity.y / expired.velocity.x == Approx(0.009));
        const Reference rest = reference_model(g, cdt, 0.1 + speed / 1.7 + 0.01);
        CHECK(rest.at_rest);
        CHECK(rest.velocity == Vec3{});
        CHECK(rest.acceleration == Vec3{});
    }
    SECTION("braking is toward the rest velocity, not toward zero") {
        Guidance g = velocity_order({5, 0, 0}, {});
        g.rest_velocity = {3, 0, 0};
        const Reference r = reference_model(g, cdt, 0.1 + 0.5);
        CHECK(r.velocity.x == Approx(5 - 0.85));
        const Reference rest = reference_model(g, cdt, 60.0);
        CHECK(rest.at_rest);
        CHECK(rest.velocity == Vec3{3, 0, 0});
    }
    SECTION("Stop is the expiry branch from second 0") {
        Guidance g = velocity_order({0, 0, -6.8}, {});
        g.kind = OrderKind::Stop;
        const Reference r = reference_model(g, cdt, 2.0);
        CHECK(r.thrust);
        CHECK(r.velocity.z == Approx(-6.8 + 3.4));
        CHECK(reference_model(g, cdt, 4.0).at_rest);
    }
    SECTION("Hold: a point that moves with its anchor") {
        Guidance g;
        g.kind = OrderKind::Hold;
        g.issued_tick = 0;
        g.valid_until_tick = 100;
        g.target_position = {1, 2, 3};
        g.target_velocity = {0.5, 0, 0};
        g.target_acceleration = {0, 0.2, 0};
        const Reference r = reference_model(g, cdt, 2.0);
        CHECK(r.thrust);
        REQUIRE(r.has_position);
        CHECK(r.position.x == Approx(2.0));
        CHECK(r.position.y == Approx(2.4));
        CHECK(r.position.z == Approx(3.0));
        CHECK(r.velocity.x == Approx(0.5));
        CHECK(r.velocity.y == Approx(0.4));
    }
}

TEST_CASE("host pilot: attainable acceleration", "[host][pilot]") {
    flightweave::Ability a = school_ability();
    a.max_braking = 0.5;
    // Not opposing the motion: the full acceleration, in any direction.
    CHECK(attainable_acceleration(a, {1, 0, 0}, {}) == 2.0);
    CHECK(attainable_acceleration(a, {1, 0, 0}, {5, 0, 0}) == 2.0);
    CHECK(attainable_acceleration(a, {0, 1, 0}, {5, 0, 0}) == 2.0);
    // Straight against it: the braking limit; in between, the ellipse through both.
    CHECK(attainable_acceleration(a, {-1, 0, 0}, {5, 0, 0}) == Approx(0.5));
    const double s = std::sqrt(0.5);
    const double between = attainable_acceleration(a, {-s, s, 0}, {5, 0, 0});
    CHECK(between > 0.5);
    CHECK(between < 2.0);
    CHECK(between == Approx(1.0 / std::sqrt(0.5 / 0.25 + 0.5 / 4.0)));
    // Degraded authority scales it; a body-axis box cuts it.
    a.authority = 0.5;
    CHECK(attainable_acceleration(a, {1, 0, 0}, {}) == 1.0);
    a.authority = 1.0;
    a.has_axis_limits = true;
    a.axis_positive = {0.3, 5, 5};
    a.axis_negative = {5, 5, 0.1};
    CHECK(attainable_acceleration(a, {1, 0, 0}, {}) == Approx(0.3));
    CHECK(attainable_acceleration(a, {0, 0, -1}, {}) == Approx(0.1));
    CHECK(attainable_acceleration(a, {0, 1, 0}, {}) == Approx(2.0));
}

TEST_CASE("host pilot: a feasible order is reproduced exactly", "[host][pilot]") {
    ReferencePilot pilot(reference_model);
    BodyState body;
    body.position = {0, 0, 0};
    body.velocity = {0, 5, 0};
    const Guidance g = velocity_order(body.velocity, {1.2, 0, 1.2});
    const Flight flight = fly(pilot, &g, school_ability(), body, 3);
    // Three physics steps are one coordination period of constant acceleration.
    CHECK(body.velocity.x == Approx(0.06).margin(1e-12));
    CHECK(body.velocity.y == Approx(5.0).margin(1e-12));
    CHECK(body.velocity.z == Approx(0.06).margin(1e-12));
    CHECK(body.position.x == Approx(0.5 * 1.2 * cdt * cdt).margin(1e-12));
    CHECK(body.position.y == Approx(5 * cdt).margin(1e-12));
    CHECK(flight.peak_acceleration == Approx(std::sqrt(2.0) * 1.2));
    CHECK_FALSE(flight.saturated);
    CHECK(flight.worst_integration_error < 1e-12);
}

TEST_CASE("host pilot: acceleration is hard-clamped to the ability", "[host][pilot]") {
    ReferencePilot pilot(reference_model);
    BodyState body;
    Guidance g = velocity_order({}, {30, 0, 0});  // far beyond anything attainable
    g.acceleration_cap = 0;                       // no cap in the order: Ability alone decides
    g.valid_until_tick = 1000;
    const Flight flight = fly(pilot, &g, school_ability(), body, 30);
    CHECK(flight.peak_acceleration <= 2.0 + 1e-12);
    CHECK(flight.peak_acceleration == Approx(2.0));
    CHECK(flight.saturated);
    // Velocity went up only as fast as 2 m/s^2 allows: no jump to the commanded value.
    CHECK(body.velocity.x <= 2.0 * 30 * h + 1e-12);
    CHECK(flight.worst_integration_error < 1e-12);

    // The order's own cap is honoured when it is the tighter one.
    ReferencePilot capped(reference_model);
    BodyState second;
    g.acceleration_cap = 1.8;
    const Flight limited = fly(capped, &g, school_ability(), second, 30);
    CHECK(limited.peak_acceleration <= 1.8 + 1e-12);

    // A weak agent brakes no harder than its braking limit, even when the order expires.
    flightweave::Ability weak = school_ability();
    weak.max_acceleration = 0.5;
    weak.max_braking = 0.5;
    ReferencePilot weak_pilot(reference_model);
    BodyState third;
    third.velocity = {7, 0, 0};
    Guidance stop = velocity_order(third.velocity, {});
    stop.kind = OrderKind::Stop;
    stop.fallback_brake = 1.7;  // more than this body has
    stop.acceleration_cap = 0;
    const Flight braking = fly(weak_pilot, &stop, weak, third, 600);
    CHECK(braking.peak_acceleration <= 0.5 + 1e-12);
    CHECK(braking.saturated);
    CHECK(third.velocity.x > 7.0 - 0.5 * 10.0 - 1e-9);
}

TEST_CASE("host pilot: speed never exceeds max_speed", "[host][pilot]") {
    ReferencePilot pilot(reference_model);
    BodyState body;
    Guidance g = velocity_order({}, {1.0, 1.0, 0.5});
    g.acceleration_cap = 0;
    Flight worst;
    // A coordinator that keeps asking for more, re-issued every period for 40 s.
    for (int tick = 0; tick < 800; ++tick) {
        g.velocity = body.velocity;
        g.issued_tick = static_cast<flightweave::Tick>(tick);
        g.valid_until_tick = g.issued_tick + 2;
        const Flight f = fly(pilot, &g, school_ability(), body, 3);
        worst.peak_speed = std::max(worst.peak_speed, f.peak_speed);
        worst.peak_acceleration = std::max(worst.peak_acceleration, f.peak_acceleration);
    }
    CHECK(worst.peak_speed <= 14.0 + 1e-9);
    CHECK(worst.peak_speed == Approx(14.0));
    CHECK(worst.peak_acceleration <= 2.0 + 1e-9);
}

// A body faster than Ability::max_speed relative to the order's rest velocity: what a move to
// a group on another frame gives, or an over-speed start. The library answers with a Stop
// order; the pilot used to take the whole excess out in one step (10 m/s to 3 m/s in 1/60 s,
// 420 m/s^2 against a limit of 2).
TEST_CASE("host pilot: speed above max_speed is braked off, not written off", "[host][pilot]") {
    flightweave::Ability ability;
    ability.max_speed = 3;
    ability.max_acceleration = 2;
    ability.max_braking = 2;
    const auto fly_one = [&](ReferencePilot& pilot, const Guidance& order, BodyState& body,
                             double seconds) {
        PilotInput in;
        in.order = &order;
        in.coordination_dt = cdt;
        in.seconds = seconds;
        in.dt = h;
        in.ability = ability;
        return pilot.advance(in, body);
    };

    SECTION("a Stop order") {
        BodyState body;
        body.velocity = {10, 0, 0};
        Guidance order;
        order.id = 1;
        order.kind = OrderKind::Stop;
        order.status = flightweave::Status::Valid;
        order.velocity = body.velocity;
        order.fallback_brake = 1.7;
        order.acceleration_cap = 1.8;
        order.speed_cap = 2.85;
        order.issued_tick = 5;
        order.valid_until_tick = 5;
        ReferencePilot pilot;
        const PilotOutput first = fly_one(pilot, order, body, 0);
        INFO("velocity after one step " << body.velocity.x << " m/s, realised acceleration "
                                        << length(first.acceleration));
        CHECK(length(first.acceleration) <= ability.max_braking + 1e-9);
        CHECK(length(first.acceleration) <= order.acceleration_cap + 1e-9);
        CHECK(first.saturated);
        CHECK(body.velocity.x > 10 - 2 * h - 1e-12);

        // Flown on: never more than the cap, never faster again, and it comes to rest.
        double peak = length(first.acceleration);
        double speed = length(body.velocity);
        for (int k = 1; k < 600; ++k) {
            const PilotOutput out = fly_one(pilot, order, body, k * h);
            peak = std::max(peak, length(out.acceleration));
            CHECK(length(body.velocity) <= speed + 1e-12);
            speed = length(body.velocity);
        }
        CHECK(peak <= order.acceleration_cap + 1e-9);
        CHECK(speed < 1e-9);
    }
    SECTION("a Velocity order across the motion does not raise the speed") {
        BodyState body;
        body.velocity = {10, 0, 0};
        Guidance order = velocity_order(body.velocity, {0, 1.8, 0});
        order.speed_cap = 10;
        ReferencePilot pilot;
        double speed = length(body.velocity);
        for (int k = 0; k < 3; ++k) {
            const PilotOutput out = fly_one(pilot, order, body, k * h);
            CHECK(length(out.acceleration) <= order.acceleration_cap + 1e-9);
            CHECK(out.saturated);
            CHECK(length(body.velocity) <= speed + 1e-12);
            speed = length(body.velocity);
        }
        CHECK(speed > 3);  // still above max_speed: it takes 3.9 s to brake off, not a step
    }
}

TEST_CASE("host pilot: an expired order becomes its braking branch", "[host][pilot]") {
    ReferencePilot pilot(reference_model);
    BodyState body;
    body.velocity = {0, 13.3, 0};
    const Guidance g = velocity_order(body.velocity, {});
    // Nobody replaces the order. Expiry is at 0.1 s; a stop from 13.3 m/s at 1.7 takes 7.82 s.
    Flight flight = fly(pilot, &g, school_ability(), body, 6);
    CHECK(body.velocity.y == Approx(13.3));  // still valid: velocity held
    CHECK(flight.peak_acceleration == Approx(0.0).margin(1e-9));
    flight = fly(pilot, &g, school_ability(), body, 60, 6);
    CHECK(body.velocity.y == Approx(13.3 - 1.7).margin(1e-9));
    CHECK(flight.peak_acceleration == Approx(1.7));
    const double before_stop = body.position.y;
    flight = fly(pilot, &g, school_ability(), body, 600, 66);
    CHECK(length(body.velocity) == Approx(0.0).margin(1e-9));
    CHECK(flight.peak_acceleration <= 1.7 + 1e-9);
    // It stays stopped, and it stopped in v^2 / 2b from where braking began.
    const double stopped_at = body.position.y;
    fly(pilot, &g, school_ability(), body, 60, 666);
    CHECK(body.position.y == Approx(stopped_at).margin(1e-9));
    const double braking_began = before_stop - (13.3 * 1.0 - 0.5 * 1.7);
    CHECK(stopped_at - braking_began == Approx(13.3 * 13.3 / (2 * 1.7)).margin(1e-6));
}

TEST_CASE("host pilot: no order, None and Coast leave the body alone", "[host][pilot]") {
    ReferencePilot pilot(reference_model);
    BodyState body;
    body.velocity = {1, 2, 3};
    Flight flight = fly(pilot, nullptr, school_ability(), body, 60);
    CHECK(body.velocity == Vec3{1, 2, 3});
    CHECK(body.position.x == Approx(1.0));
    CHECK(flight.peak_acceleration == 0.0);

    Guidance none;
    flight = fly(pilot, &none, school_ability(), body, 60);
    CHECK(body.velocity == Vec3{1, 2, 3});

    Guidance coast = velocity_order(body.velocity, {});
    coast.kind = OrderKind::Coast;
    coast.commit_time = 0;
    coast.valid_until_tick = coast.issued_tick + 1000;
    flight = fly(pilot, &coast, school_ability(), body, 60);
    CHECK(body.velocity == Vec3{1, 2, 3});
    CHECK(flight.peak_acceleration == 0.0);
}

TEST_CASE("host pilot: a Hold is kept with bounded effort", "[host][pilot]") {
    ReferencePilot pilot(reference_model);
    BodyState body;
    body.position = {0.4, -0.2, 0.1};  // inside the 0.5 m arrival tolerance
    body.velocity = {0, 0.08, 0};
    Guidance g;
    g.kind = OrderKind::Hold;
    g.issued_tick = 0;
    g.valid_until_tick = 100000;
    g.target_position = {0, 0, 0};
    g.position_tolerance = 0.5;
    g.velocity_tolerance = 0.10;
    g.speed_cap = 13.3;
    g.acceleration_cap = 1.8;
    g.fallback_brake = 1.7;
    const Flight flight = fly(pilot, &g, school_ability(), body, 60 * 40);
    CHECK(flight.peak_acceleration <= 1.8 + 1e-9);
    // Station keeping never itself breaks the arrival speed tolerance.
    CHECK(flight.peak_speed <= 0.10 + 1e-9);
    CHECK(length(body.position) < 0.01);
    CHECK(length(body.velocity) < 0.01);
    CHECK(flight.worst_integration_error < 1e-12);
}

TEST_CASE("host pilot: a clone carries on identically", "[host][pilot]") {
    ReferencePilot pilot(reference_model);
    BodyState body;
    body.velocity = {2, 0, 0};
    const Guidance g = velocity_order(body.velocity, {0, 1.5, 0});
    fly(pilot, &g, school_ability(), body, 2);
    const std::unique_ptr<Pilot> copy = pilot.clone();
    BodyState other = body;
    fly(pilot, &g, school_ability(), body, 20, 2);
    fly(*copy, &g, school_ability(), other, 20, 2);
    CHECK(body.position == other.position);
    CHECK(body.velocity == other.velocity);
}
