// A Hold on a moving frame, flown by a pilot with command latency.
//
// An order's timeline counts from the moment the pilot receives it. For Velocity, Coast and
// Stop the order allows for that: Guidance::velocity is the velocity once the orders still in
// flight have had their effect. The point of a Hold was the slot at the snapshot instant, so a
// pilot that received it L seconds later and advanced it from receipt, as reference() does,
// kept station on a point frame speed * L behind the slot: 0.4 m at 2 m/s with 0.2 s, and on
// a frame at 8 m/s with 0.1 s the hold broke at its allowance and was re-acquired for ever
// (worst 0.76 m, 186 of 800 orders not a Hold). The library meanwhile certified the body as
// riding the slot itself.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>

#include "flight_mini.h"
#include "lagged_pilot.h"

using namespace flightweave;

namespace {

struct HoldFlight {
    double worst = 0;             // m, body to slot, from 20 s on
    std::uint64_t not_hold = 0;   // orders from 20 s on that are not a Hold
};

// One member on slot (0, 0, 0) of a Formation frame, starting on it at the frame's velocity.
HoldFlight fly_hold(double latency, Vec3 frame_velocity, Vec3 frame_acceleration) {
    mini::World w;
    Group g;
    g.id = 7;
    g.mode = GroupMode::Formation;
    g.frame.velocity = frame_velocity;
    g.frame.acceleration = frame_acceleration;
    w.groups.push_back(g);
    Agent a = mini::drone(1, Vec3{}, Vec3{});
    a.has_destination = false;
    a.group = 7;
    a.has_slot = true;
    a.slot = Vec3{};
    a.velocity = frame_velocity;
    a.ability.command_latency = latency;
    w.agents.push_back(a);
    w.pilot_factory = [latency](std::size_t) -> std::unique_ptr<fwhost::Pilot> {
        if (latency > 0) {
            return std::make_unique<flight_test::LaggedPilot>(latency, 0.0);
        }
        return std::make_unique<fwhost::ReferencePilot>();
    };
    w.start();
    HoldFlight out;
    const auto frame_at = [&](double t) {
        return frame_velocity * t + frame_acceleration * (0.5 * t * t);
    };
    for (int tick = 0; tick < 60 * mini::World::physics_hz; ++tick) {
        const double t = w.time();
        w.groups[0].frame.position = frame_at(t);
        w.groups[0].frame.velocity = frame_velocity + frame_acceleration * t;
        w.step();
        if (w.time() > 20.0) {
            const double error = length(w.frames.back()[0].position - frame_at(w.time()));
            if (error > out.worst) {
                out.worst = error;
            }
        }
    }
    REQUIRE(w.rejected == 0);
    for (std::size_t k = 20 * mini::World::coordination_hz; k < w.orders.size(); ++k) {
        if (w.orders[k][0].kind != OrderKind::Hold) {
            ++out.not_hold;
        }
    }
    return out;
}

}  // namespace

TEST_CASE("latency: a Hold on a frame at constant velocity is kept on the slot",
          "[latency][hold][flight]") {
    for (const double latency : {0.0, 0.05, 0.1, 0.2}) {
        for (const double speed : {2.0, 8.0}) {
            const HoldFlight f = fly_hold(latency, {0, speed, 0}, {});
            INFO("latency " << latency << " s, frame at " << speed << " m/s: worst slot error "
                            << f.worst << " m, " << f.not_hold << " orders not a Hold");
            CHECK(f.worst < 0.01);
            CHECK(f.not_hold == 0);
        }
    }
}

TEST_CASE("latency: a Hold on an accelerating frame is kept on the slot",
          "[latency][hold][flight]") {
    // 0.1 m/s^2 for a minute: the point of the order is advanced with the frame's
    // acceleration as well, 0.5 a L^2 and a L.
    for (const double latency : {0.0, 0.2}) {
        const HoldFlight f = fly_hold(latency, {0, 1, 0}, {0, 0.1, 0});
        INFO("latency " << latency << " s: worst slot error " << f.worst << " m, " << f.not_hold
                        << " orders not a Hold");
        CHECK(f.worst < 0.01);
        CHECK(f.not_hold == 0);
    }
}

TEST_CASE("latency: the target of an order is where the point is when the order takes hold",
          "[latency][hold][orders]") {
    // Read off the orders: with L ticks the point is the slot of the snapshot advanced by
    // L * dt, and without latency it is the slot of the snapshot.
    for (const double latency : {0.0, 0.1}) {
        mini::World w;
        Group g;
        g.id = 7;
        g.mode = GroupMode::Formation;
        g.frame.velocity = {0, 2, 0};
        w.groups.push_back(g);
        Agent a = mini::drone(1, Vec3{}, Vec3{});
        a.has_destination = false;
        a.group = 7;
        a.has_slot = true;
        a.slot = Vec3{};
        a.velocity = {0, 2, 0};
        a.ability.command_latency = latency;
        w.agents.push_back(a);
        w.start();
        w.groups[0].frame.position = {0, 0, 0};
        w.step();
        REQUIRE(w.orders.size() == 1);
        const Guidance& order = w.orders[0][0];
        CHECK(order.target_velocity == Vec3{0, 2, 0});
        CHECK(length(order.target_position - Vec3{0, 2 * latency, 0}) < 1e-12);
    }
}
