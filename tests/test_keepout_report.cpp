// A berth near an obstacle: what the group report and the orders say about it.
//
// "Goal inside a keep-out" was judged against the detour radius (required separation plus
// Routing::detour_margin, 3 m), not against what an agent parked on the berth must keep. A
// berth 3 m clear of an obstacle, where 1.25 m is required (2 m with the hold allowance), was
// flown to, held and reported ready, and all the while GroupReport::needs_new_route told the
// host to supply a new route or target (1200 of 1200 ticks, 661 of them with ready), and the
// orders carried Reason::GoalInsideKeepOut, 701 of them Hold orders.
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "flight_mini.h"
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

// A berth inside the detour radius of an obstacle but holdable used to switch the detour
// off altogether: nothing was routed round an obstacle whose detour radius contained the
// aim. An agent coming from the far side flew straight at the obstacle's centre and was
// turned by the selection alone, its phase changing between avoid and transit some forty
// times on the way in. It is now led round the sphere through the berth.
TEST_CASE("a holdable berth behind its obstacle is flown to round the obstacle",
          "[flight][diagnostics]") {
    // 3 m and 4 m clear of the far side, approached head-on through the centre.
    for (const double centre : {-14.0, -15.0}) {
        const Flight f = fly(centre, {-100, 0, 0}, 90);
        describe(f);
        CHECK(f.distance < 0.5);
        CHECK(f.ready > 0);
        CHECK(f.new_route == 0);
        CHECK(f.keep_out_reason == 0);
        CHECK(f.min_gap >= 1.25);
    }
}

TEST_CASE("a lone agent bound for a point close behind an obstacle flies a detour",
          "[flight][diagnostics]") {
    // Obstacle of radius 10 at the origin, destination 4 m clear of its far side, 3.3 m
    // drone: the detour radius (R + r + 1.25 + 3 * trait) contains the destination.
    for (const double offset : {0.0, 3.0}) {
        mini::World w;
        w.agents.push_back(mini::drone(1, {-100, offset, 0}, {17.3, 0, 0}));
        Contact rock;
        rock.id = 5;
        rock.proxy.radius = 10;
        w.contacts.push_back(rock);
        w.start();
        w.run_until(60.0);
        int detour = 0, changes = 0, keep_out = 0, not_valid = 0;
        Phase last = Phase::Inactive;
        for (const auto& tick : w.orders) {
            const Guidance& o = tick[0];
            detour += o.phase == Phase::Detour;
            changes += o.phase != last;
            last = o.phase;
            keep_out += o.reason == Reason::GoalInsideKeepOut;
            not_valid += o.status != Status::Valid;
        }
        const Vec3 end = w.frames.back()[0].position;
        const mini::Gap gap = w.smallest_gap();
        INFO("start offset " << offset << ": " << detour << " Detour orders, " << changes
                             << " phase changes, " << not_valid << " orders not Valid, "
                             << length(end - Vec3{17.3, 0, 0}) << " m from the destination, "
                             << "smallest gap " << gap.gap << " m");
        CHECK(detour > 100);
        CHECK(changes <= 8);
        CHECK(keep_out == 0);
        CHECK(not_valid == 0);
        CHECK(length(end - Vec3{17.3, 0, 0}) < 0.5);
        CHECK(w.orders.back()[0].kind == OrderKind::Hold);
        CHECK(gap.gap >= 1.25);
    }
}

TEST_CASE("berths behind an obstacle, from the holdable limit to past the detour radius",
          "[flight][diagnostics]") {
    // Surface gaps of 2.3 m to 5.5 m on the far side of the obstacle, flown head-on and
    // from 20 m to the side; the detour radius ends at 4.25 m. Every one is reached, round
    // the obstacle, and the agent is never nearer to the obstacle than its berth is (less
    // the detour margin for the berths outside the detour radius). The berth 4.3 m clear,
    // 0.05 m outside the detour radius, was never reached: the agent came round a few
    // centimetres wide of it, was turned along the tangent again and flew past, into
    // Blocked. Within 0.7 m of the holdable limit (2 m) an agent still waits for up to
    // 1.5 s close to its berth, and says why while it does.
    for (const double start_y : {0.0, 20.0}) {
        for (int k = 0; k <= 16; ++k) {
            const double gap = 2.3 + 0.2 * k;
            const Flight f = fly(-(11.0 + gap), {-100, start_y, 0}, 90);
            UNSCOPED_INFO("berth " << gap << " m clear, start " << start_y << " m to the side");
            describe(f);
            CHECK(f.distance < 0.01);
            CHECK(f.ready > 1000);
            CHECK(f.ready_and_new_route == 0);
            CHECK(f.keep_out_valid == 0);
            CHECK(f.new_route <= (gap < 2.8 ? 40 : 0));
            CHECK(f.keep_out_reason == f.new_route);
            CHECK(f.min_gap >= (gap < 4.4 ? gap - 0.01 : 4.4));
        }
    }
}

TEST_CASE("a school with berths 4 m behind an obstacle arrives and asks for nothing",
          "[flight][diagnostics]") {
    // Three members from the far side, slots 15 m from the centre of an obstacle of radius
    // 10. needs_new_route was true on every tick, together with ready, and the orders said
    // "goal inside keep-out" down to the final Hold.
    mini::World w;
    Contact rock;
    rock.id = 5;
    rock.proxy.radius = 10;
    w.contacts.push_back(rock);
    Group g;
    g.id = 1;
    g.mode = GroupMode::School;
    w.groups.push_back(g);
    for (int i = 0; i < 3; ++i) {
        Agent a = mini::drone(10 + static_cast<Id>(i), {-100, -20.0 + 20 * i, 0}, {}, 1.0);
        a.has_destination = false;
        a.group = 1;
        a.has_slot = true;
        const double t = (i - 1) * 0.9;
        a.slot = Vec3{std::cos(t), std::sin(t), 0} * 15.0;
        w.agents.push_back(a);
    }
    w.start();
    int new_route = 0, ready = 0, keep_out = 0, detour = 0, ticks = 0;
    std::size_t seen = 0;
    while (w.time() < 80.0) {
        w.step();
        if (w.orders.size() == seen) {
            continue;
        }
        seen = w.orders.size();
        ++ticks;
        const GroupReport report = w.workspace().group_reports()[0];
        new_route += report.needs_new_route;
        ready += report.ready;
        for (const Guidance& o : w.orders.back()) {
            keep_out += o.reason == Reason::GoalInsideKeepOut;
            detour += o.phase == Phase::Detour;
        }
    }
    INFO("of " << ticks << " ticks: needs_new_route " << new_route << ", ready " << ready
               << ", GoalInsideKeepOut orders " << keep_out << ", Detour orders " << detour
               << ", smallest gap " << w.smallest_gap().gap << " m");
    CHECK(ready > 400);
    CHECK(w.workspace().group_reports()[0].ready);
    CHECK(new_route == 0);
    CHECK(keep_out == 0);
    CHECK(detour > 100);
    CHECK(w.smallest_gap().gap >= 1.25);
}
