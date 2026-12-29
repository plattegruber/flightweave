// From an order to what a pilot in Unreal is told, every physics tick: the reference motion of
// flightweave::reference() in Unreal world units, and the single velocity that a pilot such as
// jetselect's flight computer component can be handed.
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <initializer_list>

#include "FlightweavePilot.h"
#include "fake_unreal.h"

using namespace flightweave;
using namespace flightweave_unreal;
using fake::FVector;

namespace {

bool close(Vec3 a, Vec3 b, double tolerance = 1e-9) { return length(a - b) <= tolerance; }

const double dt = 0.05;  // s, coordination period

// A frame that is neither at the world origin nor at rest, so that a forgotten offset shows.
const flightweave_unreal::WorldFrame frame{{1000, -2000, 50}, {30, 0, -4}, 2};

// 2 m/s along +x in the frame, speeding up at 1 m/s^2 for one period, valid for four.
Guidance velocity_order() {
    Guidance order;
    order.id = 7;
    order.kind = OrderKind::Velocity;
    order.status = Status::Valid;
    order.velocity = {2, 0, 0};
    order.acceleration = {1, 0, 0};
    order.commit_time = dt;
    order.speed_cap = 12;
    order.acceleration_cap = 3;
    order.rest_velocity = {0.5, 0, 0};
    order.fallback_brake = 3;
    order.issued_tick = 10;
    order.valid_until_tick = 14;
    return order;
}

Guidance hold_order() {
    Guidance order = velocity_order();
    order.kind = OrderKind::Hold;
    order.velocity = {};
    order.acceleration = {};
    order.commit_time = 0;
    order.target_position = {5, 6, 7};
    order.target_velocity = {0.5, 0, 0};
    order.target_acceleration = {0, 0.2, 0};
    order.control_point = {0.25, 0, -0.1};
    order.position_tolerance = 0.5;
    order.velocity_tolerance = 0.1;
    return order;
}

}  // namespace

TEST_CASE("No order to fly: the body is released, and nothing is asked of it") {
    Guidance order;  // OrderKind::None
    const PilotOrder<FVector> out = pilot_order<FVector>(frame, order, dt, 0.0);
    CHECK(out.mode == PilotMode::Release);
    CHECK(out.max_acceleration == 0);

    // The kind reserved for a later release is not flown by this boundary either.
    order = velocity_order();
    order.kind = OrderKind::Approach;
    CHECK(pilot_order<FVector>(frame, order, dt, 0.0).mode == PilotMode::Release);
}

TEST_CASE("A velocity order is the reference motion, in cm and in the Unreal world") {
    const Guidance order = velocity_order();
    for (const double seconds : {0.0, 0.02, 0.05, 0.1, 0.19}) {
        const Reference r = reference(order, dt, seconds);
        REQUIRE(r.thrust);
        REQUIRE(!r.expired);
        const PilotOrder<FVector> out = pilot_order<FVector>(frame, order, dt, seconds);
        CHECK(out.mode == PilotMode::Velocity);
        // World velocity = velocity in the frame + the frame's own, times 100.
        CHECK(close(plain(out.velocity), (r.velocity + frame.velocity) * 100.0));
        // An acceleration is a difference: scale only.
        CHECK(close(plain(out.acceleration), r.acceleration * 100.0));
        CHECK(!out.expired);
    }
    const PilotOrder<FVector> at_start = pilot_order<FVector>(frame, order, dt, 0.0);
    CHECK(close(plain(at_start.velocity), {3200, 0, -400}));
    CHECK(close(plain(at_start.acceleration), {100, 0, 0}));
    CHECK(at_start.max_speed == 1200);
    CHECK(at_start.max_acceleration == 300);
    // After the commit the velocity reached is held: 2 + 1 * 0.05 m/s.
    const PilotOrder<FVector> held = pilot_order<FVector>(frame, order, dt, 0.1);
    CHECK(close(plain(held.velocity), {3205, 0, -400}));
    CHECK(close(plain(held.acceleration), {0, 0, 0}));
}

TEST_CASE("A coast applies no force") {
    Guidance order = velocity_order();
    order.kind = OrderKind::Coast;
    order.acceleration = {};
    order.commit_time = 0;
    const PilotOrder<FVector> out = pilot_order<FVector>(frame, order, dt, 0.1);
    CHECK(out.mode == PilotMode::Free);
    CHECK(close(plain(out.velocity), {3200, 0, -400}));
    // Handed to a velocity-only pilot it is still the body's own velocity.
    CHECK(close(plain(tracking_velocity(out, FVector(0, 0, 0))), {3200, 0, -400}));
}

TEST_CASE("An order that is not replaced brakes to the rest velocity, never to zero in the world") {
    const Guidance order = velocity_order();
    // Expiry is (14 - 10) * 0.05 = 0.2 s after receipt.
    const PilotOrder<FVector> braking = pilot_order<FVector>(frame, order, dt, 0.3);
    CHECK(braking.mode == PilotMode::Velocity);
    CHECK(braking.expired);
    CHECK(!braking.at_rest);
    // From 2.05 m/s towards 0.5 m/s at 3 m/s^2 for 0.1 s: 1.75 m/s in the frame.
    CHECK(close(plain(braking.velocity), {3175, 0, -400}, 1e-7));
    CHECK(close(plain(braking.acceleration), {-300, 0, 0}, 1e-7));

    const PilotOrder<FVector> rest = pilot_order<FVector>(frame, order, dt, 5.0);
    CHECK(rest.expired);
    CHECK(rest.at_rest);
    // The group's rest velocity plus the frame's: 30.5 m/s along X in the world, not zero.
    CHECK(close(plain(rest.velocity), {3050, 0, -400}));

    Guidance stop = order;
    stop.kind = OrderKind::Stop;
    stop.acceleration = {};
    stop.commit_time = 0;
    const PilotOrder<FVector> stopping = pilot_order<FVector>(frame, stop, dt, 0.1);
    CHECK(stopping.mode == PilotMode::Velocity);
    CHECK(!stopping.expired);
    CHECK(close(plain(stopping.velocity), {3170, 0, -400}, 1e-7));
}

TEST_CASE("A hold is a station: a world location that moves, a control point, a gentle closing speed") {
    const Guidance order = hold_order();
    for (const double seconds : {0.0, 0.05, 0.15}) {
        const Reference r = reference(order, dt, seconds);
        REQUIRE(r.has_position);
        // `frame` is the frame at the instant asked for; the caller advances it.
        const flightweave_unreal::WorldFrame now = advance(frame, seconds);
        const PilotOrder<FVector> out = pilot_order<FVector>(now, order, dt, seconds);
        CHECK(out.mode == PilotMode::Station);
        CHECK(close(plain(out.location), (r.position + now.origin) * 100.0, 1e-7));
        CHECK(close(plain(out.velocity), (r.velocity + now.velocity) * 100.0));
        CHECK(close(plain(out.acceleration), r.acceleration * 100.0));
        CHECK(close(plain(out.control_point), {25, 0, -10}));
        // Half the velocity tolerance of 0.1 m/s, which is below the speed cap.
        CHECK(std::abs(out.closing_speed - 5.0) <= 1e-12);
    }
    const PilotOrder<FVector> at_start = pilot_order<FVector>(frame, order, dt, 0.0);
    CHECK(close(plain(at_start.location), {100500, -199400, 5700}, 1e-7));

    // The speed cap wins when it is the smaller of the two.
    Guidance slow = order;
    slow.speed_cap = 0.02;
    CHECK(std::abs(pilot_order<FVector>(frame, slow, dt, 0.0).closing_speed - 2.0) <= 1e-12);

    // Once expired a hold is a braking velocity order like any other.
    const PilotOrder<FVector> expired = pilot_order<FVector>(frame, order, dt, 1.0);
    CHECK(expired.mode == PilotMode::Velocity);
    CHECK(expired.expired);
}

TEST_CASE("The velocity for a velocity-only pilot closes on the station, capped") {
    const Guidance order = hold_order();
    const PilotOrder<FVector> out = pilot_order<FVector>(frame, order, dt, 0.0);
    const FVector station = out.location;

    // On the point: exactly the station's velocity.
    CHECK(close(plain(tracking_velocity(out, station)), plain(out.velocity)));

    // 2 cm short along X at frequency 2 rad/s: closing at 2 cm/s, under the 5 cm/s cap.
    const FVector near = station - FVector(2, 0, 0);
    CHECK(close(plain(tracking_velocity(out, near)), plain(out.velocity) + Vec3{2, 0, 0}));

    // 10 m away: the cap, along the line to the point, and not a centimetre per second more.
    const FVector far = station - FVector(0, 600, 800);
    const Vec3 closing = plain(tracking_velocity(out, far)) - plain(out.velocity);
    CHECK(std::abs(length(closing) - out.closing_speed) <= 1e-9);
    CHECK(close(closing, Vec3{0, 0.6, 0.8} * out.closing_speed));

    // A velocity order has no station; where the body is does not matter.
    const PilotOrder<FVector> cruise = pilot_order<FVector>(frame, velocity_order(), dt, 0.0);
    CHECK(close(plain(tracking_velocity(cruise, far)), plain(cruise.velocity)));
}

TEST_CASE("The reference velocity handed over never changes faster than the order's cap") {
    // jetselect has no acceleration limit of its own: what keeps the demand bounded is that
    // the velocity handed to it moves no faster than max_acceleration. Sample a whole order,
    // through its commit, its hold and its expiry, at a physics rate.
    const Guidance order = velocity_order();
    const double physics = 1.0 / 120.0;
    PilotOrder<FVector> before = pilot_order<FVector>(frame, order, dt, 0.0);
    for (int i = 1; i <= 240; ++i) {
        const PilotOrder<FVector> now = pilot_order<FVector>(frame, order, dt, i * physics);
        const double change = length(plain(now.velocity) - plain(before.velocity));
        CHECK(change <= now.max_acceleration * physics * (1 + 1e-9));
        before = now;
    }
    CHECK(before.at_rest);
}
