// A drop of Ability::authority between two ticks, with a plan in Memory.
//
// The plan in Memory brakes out at the fallback_brake it was certified with. The keep
// candidate, the remainder of the plan that every other agent plans against, and the order
// that keep issues all took that brake from Memory, whatever the body could do by now. After
// a drop of authority from 1.0 to 0.3 on the way to a berth 3 m in front of an obstacle,
// 231 orders carried fallback_brake 1.7 m/s^2 for a body that brakes at 0.6 m/s^2 at most
// (and acceleration_cap raised to 1.7 to fit it), 148 of them certified on a stop the body
// could not make, and UnavoidableConflict came 7.4 s after the drop, 0.9 s before the
// clearance was gone.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/pilot.h"

using namespace flightweave;

namespace {

struct Outcome {
    int brake_above_ability = 0;     // orders whose fallback_brake the body cannot fly
    int cap_above_ability = 0;       // orders whose acceleration_cap is above the body's limits
    int penetration_unreported = 0;  // closest_gap < 0 with a status other than conflict
    double first_conflict = -1;      // s
    double first_violation = -1;     // s
    double min_gap = infinity;       // m, swept, surface to surface
    Status last_status = Status::Valid;
};

// One agent flies at a berth 3 m in front of a 10 m obstacle (or with nothing there); at
// `drop` seconds its authority falls to `authority`.
Outcome fly(double drop, double authority_after, bool with_obstacle) {
    const double h = 1.0 / 60;
    const double dt = 0.05;
    const Limits limits{1, 0, 1, 0};
    std::vector<std::byte> storage(workspace_bytes(limits));
    Workspace workspace;
    REQUIRE(workspace.bind(storage, limits));
    auto previous = std::make_unique<Memory>();
    auto next = std::make_unique<Memory>();
    Ability ability;
    ability.max_speed = 14;
    ability.max_acceleration = 2;
    ability.max_braking = 2;
    fwhost::BodyState body;
    body.position = {-100, 0, 0};
    fwhost::ReferencePilot pilot;
    Guidance order;
    bool has_order = false;
    bool saturated = false;
    std::uint64_t issued = 0;
    Vec3 velocity_at_order{};
    const Vec3 obstacle{14, 0, 0};
    Outcome out;
    for (std::uint64_t tick = 0; tick < 60 * 40; ++tick) {
        const double time = static_cast<double>(tick) * h;
        const double authority = time >= drop - 1e-9 ? authority_after : 1.0;
        if (tick % 3 == 0) {
            Agent a;
            a.id = 1;
            a.position = body.position;
            a.velocity = body.velocity;
            a.proxy.radius = 1;
            a.ability = ability;
            a.ability.authority = authority;
            a.has_destination = true;
            a.destination = {0, 0, 0};
            if (has_order) {
                a.feedback.has_achieved_acceleration = true;
                a.feedback.achieved_acceleration = (body.velocity - velocity_at_order) * 20.0;
                a.feedback.status = saturated ? PilotStatus::Saturated : PilotStatus::Tracking;
            }
            Contact c;
            c.id = 9;
            c.kind = ContactKind::Obstacle;
            c.position = obstacle;
            c.proxy.radius = 10;
            Snapshot snapshot;
            snapshot.clock.tick = tick / 3;
            snapshot.clock.dt = dt;
            snapshot.clock.seed = 1;
            snapshot.agents = {&a, 1};
            if (with_obstacle) {
                snapshot.contacts = {&c, 1};
            }
            Guidance orders[1];
            REQUIRE(step(snapshot, Config{}, *previous, *next, workspace, orders).committed);
            std::swap(previous, next);
            order = orders[0];
            has_order = true;
            issued = tick;
            velocity_at_order = body.velocity;
            saturated = false;
            const double able = ability.max_braking * authority * (1 + 1e-9);
            if (order.kind != OrderKind::None && order.fallback_brake > able) {
                ++out.brake_above_ability;
            }
            if (order.kind != OrderKind::None && order.acceleration_cap > able) {
                ++out.cap_above_ability;
            }
            if (order.status == Status::UnavoidableConflict && out.first_conflict < 0) {
                out.first_conflict = time;
            }
            if (order.closest_gap < 0 && order.status != Status::UnavoidableConflict) {
                ++out.penetration_unreported;
            }
            out.last_status = order.status;
        }
        fwhost::PilotInput in;
        in.order = &order;
        in.coordination_dt = dt;
        in.seconds = static_cast<double>(tick - issued) * h;
        in.dt = h;
        in.ability = ability;
        in.ability.authority = authority;
        const Vec3 r0 = body.position - obstacle;
        const Vec3 v0 = body.velocity;
        if (pilot.advance(in, body).saturated) {
            saturated = true;
        }
        if (with_obstacle) {
            const double gap = fwhost::swept_min_distance(r0, v0, body.position - obstacle,
                                                          body.velocity, h)
                                       .distance -
                               11.0;
            if (gap < out.min_gap) {
                out.min_gap = gap;
            }
            if (gap < 1.0 && out.first_violation < 0) {
                out.first_violation = time + h;
            }
        }
    }
    return out;
}

}  // namespace

TEST_CASE("authority drop: no order asks for a brake the body no longer has",
          "[authority][flight]") {
    // With nothing in the way, and at several instants of the approach: cruising (keep is
    // rare), and braking for the berth.
    for (const double drop : {5.0, 9.0, 11.5, 13.0, 15.0}) {
        for (const double authority : {0.3, 0.6}) {
            for (const bool with_obstacle : {false, true}) {
                const Outcome out = fly(drop, authority, with_obstacle);
                INFO("drop to " << authority << " at " << drop << " s, "
                                << (with_obstacle ? "obstacle behind the berth" : "open space")
                                << ": " << out.brake_above_ability
                                << " orders with fallback_brake above max_braking * authority, "
                                << out.cap_above_ability
                                << " with acceleration_cap above it");
                CHECK(out.brake_above_ability == 0);
                CHECK(out.cap_above_ability == 0);
            }
        }
    }
}

TEST_CASE("authority drop: a stop that can no longer be made is reported at the drop",
          "[authority][flight]") {
    const double drop = 11.5;
    const Outcome out = fly(drop, 0.3, true);
    INFO("UnavoidableConflict first at t=" << out.first_conflict << " s, clearance lost at t="
                                           << out.first_violation << " s, smallest swept gap "
                                           << out.min_gap << " m; orders with closest_gap < 0 "
                                           << "and another status: "
                                           << out.penetration_unreported);
    CAPTURE(out.first_conflict, out.first_violation, out.min_gap);
    CHECK(out.penetration_unreported == 0);
    // The body cannot stop short of the obstacle any more. That is known at the tick that
    // sees the drop, not when the gap has gone.
    REQUIRE(out.first_violation > 0);
    CHECK(out.first_conflict >= 0);
    CHECK(out.first_conflict <= drop + 0.05 + 1e-9);

    // The same approach without the drop is clean.
    const Outcome clean = fly(1e9, 1.0, true);
    CHECK(clean.first_conflict < 0);
    CHECK(clean.min_gap >= 1.0);
}
