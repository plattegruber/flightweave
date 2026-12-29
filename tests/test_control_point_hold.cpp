// The reference pilot holds the control point on the point of a Hold, not the body origin.
//
// Guidance::target_position is where the agent's control point belongs (guidance.h), and
// the library certifies a holding agent with its origin at target_position - R * control_point.
// fwhost::ReferencePilot closed its Hold loop on BodyState::position, the body origin, and
// never read Guidance::control_point. With an arm of 0.4 m it parked the origin on the
// destination (control point 0.4 m off); with 1 m the library and the pilot pulled the body
// between two points: the control point ended 0.676 m from the destination and 81 orders
// after t = 40 s were not Hold orders.
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>

#include "flight_mini.h"
#include "flightweave/flightweave.h"
#include "flightweave_host/pilot.h"

using namespace flightweave;

namespace {

struct Outcome {
    double error = 0;         // m, control point from the destination at the end
    int late_not_hold = 0;    // orders after t = 40 s that are not Hold
    int late = 0;
};

Outcome fly(Vec3 arm, Quat orientation) {
    const Vec3 destination{0, 60, 0};
    mini::World w;
    w.agents.push_back(mini::drone(1, {0, 0, 0}, destination));
    w.agents[0].control_point = arm;
    w.agents[0].orientation = orientation;
    w.start();
    w.run_until(60.0);
    Outcome out;
    const Vec3 origin = w.frames.back()[0].position;
    out.error = length(origin + rotate(orientation, arm) - destination);
    for (std::size_t k = 40 * mini::World::coordination_hz; k < w.orders.size(); ++k) {
        ++out.late;
        out.late_not_hold += w.orders[k][0].kind != OrderKind::Hold;
    }
    return out;
}

}  // namespace

TEST_CASE("control point: the reference pilot parks the control point on the destination",
          "[host][pilot]") {
    const double s = std::sqrt(0.5);
    const Quat level{};
    const Quat yawed{s, 0, 0, s};  // 90 degrees about z: body x points along reference y
    struct Case {
        Vec3 arm;
        Quat orientation;
    };
    const Case cases[] = {{{0, 0, 0}, level},
                          {{0.4, 0, 0}, level},
                          {{1.0, 0, 0}, level},
                          {{1.0, 0, 0}, yawed},
                          {{0.3, -0.8, 0.5}, yawed}};
    for (const Case& c : cases) {
        const Outcome out = fly(c.arm, c.orientation);
        INFO("arm (" << c.arm.x << ", " << c.arm.y << ", " << c.arm.z << "), orientation w "
                     << c.orientation.w << ": control point " << out.error << " m off, "
                     << out.late_not_hold << " of " << out.late << " late orders not Hold");
        CHECK(out.error < 0.05);
        CHECK(out.late > 0);
        CHECK(out.late_not_hold == 0);
    }
}

TEST_CASE("control point: the Hold loop and its tracking error are about the control point",
          "[host][pilot]") {
    const double s = std::sqrt(0.5);
    fwhost::ReferencePilot pilot;
    fwhost::BodyState body;
    body.orientation = {s, 0, 0, s};
    body.position = {0.2, 0.1, 0};
    Guidance g;
    g.kind = OrderKind::Hold;
    g.valid_until_tick = 100000;
    g.target_position = {0.5, 0.9, 0.1};  // 0.3, 0.2 and 0.1 m from the control point
    g.control_point = {1, 0, 0};  // at body.position + (0, 1, 0) in reference axes
    g.position_tolerance = 0.5;
    g.velocity_tolerance = 0.10;
    g.speed_cap = 13.3;
    g.acceleration_cap = 1.8;
    g.fallback_brake = 1.7;
    fwhost::PilotInput in;
    in.order = &g;
    in.coordination_dt = 0.05;
    in.dt = 1.0 / 60;
    in.ability.max_speed = 14;
    in.ability.max_acceleration = 2;
    in.ability.max_braking = 2;
    const Vec3 point = body.position + Vec3{0, 1, 0};
    const fwhost::PilotOutput first = pilot.advance(in, body);
    CHECK(std::abs(first.tracking_error - length(g.target_position - point)) < 1e-12);
    for (int k = 1; k < 60 * 120; ++k) {
        in.seconds = k * in.dt;
        pilot.advance(in, body);
    }
    CHECK(length(body.position + Vec3{0, 1, 0} - g.target_position) < 0.01);
    CHECK(length(body.velocity) < 0.01);
}
