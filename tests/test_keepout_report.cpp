// A berth near an obstacle: what the group report and the orders say about it.
//
// "Goal inside a keep-out" was judged against the detour radius (required separation plus
// Routing::detour_margin, 3 m), not against what an agent parked on the berth must keep. A
// berth 3 m clear of an obstacle, where 1.25 m is required (2 m with the hold allowance), was
// flown to, held and reported ready, and all the while GroupReport::needs_new_route told the
// host to supply a new route or target (1200 of 1200 ticks, 661 of them with ready), and the
// orders carried Reason::GoalInsideKeepOut, 701 of them Hold orders.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/pilot.h"

using namespace flightweave;

namespace {

struct Flight {
    int ticks = 0;
    int new_route = 0;            // ticks with GroupReport::needs_new_route
    int ready = 0;                // ticks with GroupReport::ready
    int ready_and_new_route = 0;
    int keep_out_reason = 0;      // orders with Reason::GoalInsideKeepOut
    int keep_out_valid = 0;       // of those, with Status::Valid
    int hold_with_keep_out = 0;   // of those, Hold orders
    bool new_route_at_end = false;
    Status last_status = Status::Valid;
    Reason last_reason = Reason::None;
    double distance = 0;          // m from the berth at the end
    double min_gap = infinity;    // m, surface to surface, sampled at the physics rate
};

// One agent of a School (radius 1) flies to its berth at the origin from `start`. An obstacle
// of radius 10 stands at (centre_x, 0, 0): centre_x - 11 m of surface gap at the berth.
Flight fly(double centre_x, Vec3 start, int seconds = 60) {
    const double h = 1.0 / 60, dt = 0.05;
    Limits limits{1, 1, 1, 0};
    std::vector<std::byte> storage(workspace_bytes(limits));
    Workspace ws;
    REQUIRE(ws.bind(storage, limits));
    auto prev = std::make_unique<Memory>(), next = std::make_unique<Memory>();
    Ability ability;
    ability.max_speed = 14;
    ability.max_acceleration = 2;
    ability.max_braking = 2;
    fwhost::BodyState body;
    body.position = start;
    fwhost::ReferencePilot pilot;
    Guidance order;
    std::uint64_t issued = 0;
    Flight f;
    for (std::uint64_t tick = 0; tick < static_cast<std::uint64_t>(seconds) * 60; ++tick) {
        if (tick % 3 == 0) {
            Group g;
            g.id = 7;
            Agent a;
            a.id = 1;
            a.group = 7;
            a.position = body.position;
            a.velocity = body.velocity;
            a.proxy.radius = 1;
            a.ability = ability;
            a.has_slot = true;
            Contact c;
            c.id = 9;
            c.position = {centre_x, 0, 0};
            c.proxy.radius = 10;
            Snapshot snap;
            snap.clock.tick = tick / 3;
            snap.clock.dt = dt;
            snap.clock.seed = 1;
            snap.agents = {&a, 1};
            snap.groups = {&g, 1};
            snap.contacts = {&c, 1};
            Guidance out[1];
            REQUIRE(step(snap, Config{}, *prev, *next, ws, out).committed);
            std::swap(prev, next);
            order = out[0];
            issued = tick;
            ++f.ticks;
            const GroupReport& report = ws.group_reports()[0];
            const bool keep_out = order.reason == Reason::GoalInsideKeepOut;
            f.new_route += report.needs_new_route;
            f.ready += report.ready;
            f.ready_and_new_route += report.ready && report.needs_new_route;
            f.keep_out_reason += keep_out;
            f.keep_out_valid += keep_out && order.status == Status::Valid;
            f.hold_with_keep_out += keep_out && order.kind == OrderKind::Hold;
            f.new_route_at_end = report.needs_new_route;
            f.last_status = order.status;
            f.last_reason = order.reason;
        }
        fwhost::PilotInput in;
        in.order = &order;
        in.coordination_dt = dt;
        in.seconds = static_cast<double>(tick - issued) * h;
        in.dt = h;
        in.ability = ability;
        pilot.advance(in, body);
        const double gap = length(body.position - Vec3{centre_x, 0, 0}) - 11;
        if (gap < f.min_gap) f.min_gap = gap;
    }
    f.distance = length(body.position);
    return f;
}

void describe(const Flight& f) {
    UNSCOPED_INFO("of " << f.ticks << " ticks: needs_new_route " << f.new_route << ", ready "
                        << f.ready << ", both " << f.ready_and_new_route
                        << ", reason GoalInsideKeepOut " << f.keep_out_reason << " (Valid "
                        << f.keep_out_valid << ", on a Hold " << f.hold_with_keep_out
                        << "); final distance to the berth " << f.distance << " m, smallest gap "
                        << f.min_gap << " m");
}

}  // namespace

TEST_CASE("a berth an agent can hold is not reported as a goal inside a keep-out",
          "[flight][diagnostics]") {
    // 3 m and 4 m clear: inside the detour radius (5.25 m), outside what holding needs.
    for (const double centre : {14.0, 15.0}) {
        const Flight f = fly(centre, {-100, 0, 0});
        describe(f);
        CHECK(f.distance < 0.5);  // it does arrive
        CHECK(f.ready > 0);
        CHECK(f.ready_and_new_route == 0);
        CHECK(f.new_route == 0);
        CHECK(f.keep_out_reason == 0);
        CHECK(f.min_gap >= 1.0);
    }
}

TEST_CASE("a berth too close to an obstacle to hold is reported from the first tick",
          "[flight][diagnostics]") {
    // 1.5 m clear, where a holding agent needs 2 m: it stops short and says why.
    const Flight f = fly(12.5, {-100, 0, 0});
    describe(f);
    CHECK(f.ready == 0);
    CHECK(f.new_route == f.ticks);
    CHECK(f.new_route_at_end);
    CHECK(f.last_reason == Reason::GoalInsideKeepOut);
    CHECK(f.hold_with_keep_out == 0);
    CHECK(f.min_gap >= 1.0);
}

TEST_CASE("a holdable berth behind its obstacle: the report comes when the agent stalls",
          "[flight][diagnostics]") {
    // The berth is 3 m clear of the far side. Nothing is routed round an obstacle whose
    // detour radius contains the aim, so the agent comes to a stop in front of it.
    const Flight f = fly(-14.0, {-100, 0, 0}, 90);
    describe(f);
    CHECK(f.min_gap >= 1.0);
    CHECK(f.ready_and_new_route == 0);
    CHECK(f.keep_out_valid == 0);
    if (f.ready == 0) {
        CHECK(f.new_route > 0);
        CHECK(f.new_route < f.ticks);  // not while it was still flying in
        CHECK(f.new_route_at_end);
        CHECK(f.last_reason == Reason::GoalInsideKeepOut);
        CHECK((f.last_status == Status::Waiting || f.last_status == Status::Blocked));
    }
}

TEST_CASE("ready and needs_new_route are never reported together", "[flight][diagnostics]") {
    // Across the switch from "cannot be held" to "held": surface gaps of 1.7 m to 2.6 m.
    for (int k = 0; k < 10; ++k) {
        const double centre = 12.7 + 0.1 * k;
        const Flight f = fly(centre, {-100, 0, 0});
        UNSCOPED_INFO("obstacle centre at " << centre);
        describe(f);
        CHECK(f.ready_and_new_route == 0);
        CHECK(f.hold_with_keep_out == 0);
        CHECK(f.min_gap >= 1.0);
        // One or the other by the end: arrived, or told to re-plan.
        CHECK((f.ready > 0) != f.new_route_at_end);
    }
}
