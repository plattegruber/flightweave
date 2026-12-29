// Routes flown in a whole flight: waypoints, turns and corridors (the unit tests of the route
// module are in test_preference.cpp).
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "flight_mini.h"

using namespace flightweave;

namespace {

struct RouteFlight {
    std::uint32_t waiting = 0;           // coordination ticks, the one agent
    std::uint32_t blocked = 0;
    std::uint32_t assist = 0;
    std::uint32_t not_valid = 0;         // any status but Valid
    std::uint32_t corridor_blocked = 0;  // ticks with GroupReport::corridor_blocked
    std::uint32_t needs_new_route = 0;
    bool ready = false;                  // the group, at the end
    double arrived_at = 0;               // s, first Hold order
    // Largest distance from the axis of each run while it was the run in progress (index 0:
    // the run to waypoint 0, whose corridor does not bind), and the ticks spent outside the
    // corridor of that run.
    std::vector<double> worst_off_axis;
    std::vector<std::uint32_t> outside;
    std::uint32_t corridor_reason_outside = 0;  // Reason::CorridorLimit while outside
};

double off_segment(Vec3 from, Vec3 to, Vec3 point) {
    const Vec3 axis = to - from;
    const Vec3 rel = point - from;
    const double axis2 = dot(axis, axis);
    double t = axis2 > 0 ? dot(rel, axis) / axis2 : 0.0;
    t = t < 0 ? 0.0 : (t > 1 ? 1.0 : t);
    return length(rel - axis * t);
}

// One member of group 1 on a route, flown for `seconds`.
RouteFlight fly_route(mini::World& w, double seconds) {
    RouteFlight out;
    const std::size_t runs = w.waypoints.size();
    out.worst_off_axis.assign(runs, 0.0);
    out.outside.assign(runs, 0);
    w.start();
    std::vector<AgentDebug> debug(w.agents.size());
    w.workspace().set_debug_sink(debug, no_id);
    const auto ticks = static_cast<std::uint64_t>(seconds * mini::World::coordination_hz);
    for (std::uint64_t k = 0; k < ticks; ++k) {
        const Vec3 at = w.frames.back()[0].position;
        w.run_until(static_cast<double>(k + 1) / mini::World::coordination_hz);
        const Guidance& order = w.orders.back()[0];
        out.waiting += order.status == Status::Waiting;
        out.blocked += order.status == Status::Blocked;
        out.assist += order.host_assist;
        out.not_valid += order.status != Status::Valid;
        if (out.arrived_at == 0 && order.kind == OrderKind::Hold) {
            out.arrived_at = static_cast<double>(k) / mini::World::coordination_hz;
        }
        const GroupReport& report = w.workspace().group_reports()[0];
        out.corridor_blocked += report.corridor_blocked;
        out.needs_new_route += report.needs_new_route;
        out.ready = report.ready;
        // The run the order of this tick was made for, and where the agent was then.
        const std::uint32_t run = w.workspace().debug()[0].waypoint_index;
        if (run >= 1 && run < runs) {
            const Waypoint& to = w.waypoints[run];
            const double off = off_segment(w.waypoints[run - 1].position, to.position, at);
            if (off > out.worst_off_axis[run]) {
                out.worst_off_axis[run] = off;
            }
            if (off > to.corridor_radius) {
                ++out.outside[run];
                out.corridor_reason_outside += order.reason == Reason::CorridorLimit;
            }
        }
    }
    REQUIRE(w.rejected == 0);
    return out;
}

Agent member(Id id, Vec3 position, Vec3 slot) {
    Agent a = mini::drone(id, position, Vec3{}, 1.0);
    a.has_destination = false;
    a.group = 1;
    a.has_slot = true;
    a.slot = slot;
    return a;
}

Group routed_group(Vec3 frame, std::uint32_t waypoints) {
    Group g;
    g.id = 1;
    g.mode = GroupMode::School;
    g.frame.position = frame;
    g.first_waypoint = 0;
    g.waypoint_count = waypoints;
    return g;
}

}  // namespace

TEST_CASE("route: a run that leads away from the target is not a stall", "[route][flight]") {
    // The stall ladder measured what is left to fly to the group's FINAL target. A run of the
    // route that does not bring the agent nearer to it counted as no progress, however fast
    // it was flown: Waiting after 2 s, a flipped side at 8 s, Blocked with host_assist at
    // 15 s, GroupReport::corridor_blocked with it, while the agent did exactly what the
    // route asks.
    SECTION("out to (100, 0, 0), back to (-50, 0, 0), then to the frame at (200, 0, 0)") {
        mini::World w;
        w.waypoints = {{{100, 0, 0}, infinity, infinity}, {{-50, 0, 0}, infinity, infinity}};
        w.groups.push_back(routed_group({200, 0, 0}, 2));
        w.agents.push_back(member(10, {0, -12, 0}, {0, -12, 0}));
        const RouteFlight f = fly_route(w, 85.0);
        INFO("waiting " << f.waiting << ", blocked " << f.blocked << ", host_assist "
                        << f.assist << ", corridor_blocked " << f.corridor_blocked
                        << " ticks; first Hold at " << f.arrived_at << " s");
        CHECK(f.ready);
        CHECK(f.waiting == 0);
        CHECK(f.blocked == 0);
        CHECK(f.assist == 0);
        CHECK(f.corridor_blocked == 0);
    }
    SECTION("a second run at 90, 120 and 180 degrees to the first") {
        const double pi = 3.14159265358979323846;
        for (const double degrees : {90.0, 120.0, 180.0}) {
            const double turn = degrees * pi / 180.0;
            const Vec3 dir{std::cos(turn), std::sin(turn), 0};
            const Vec3 w0{150, 0, 0};
            const Vec3 w1 = w0 + dir * 150.0;
            mini::World w;
            w.waypoints = {{w0, infinity, infinity}, {w1, infinity, infinity}};
            w.groups.push_back(routed_group(w1 + dir * 100.0, 2));
            w.agents.push_back(member(10, {0, 0, 0}, {0, 0, 0}));
            const RouteFlight f = fly_route(w, 90.0);
            INFO("turn of " << degrees << " degrees: waiting " << f.waiting << ", blocked "
                            << f.blocked << ", host_assist " << f.assist << " ticks; first Hold at "
                            << f.arrived_at << " s");
            CHECK(f.ready);
            CHECK(f.waiting == 0);
            CHECK(f.blocked == 0);
            CHECK(f.assist == 0);
            CHECK(f.corridor_blocked == 0);
        }
    }
}

TEST_CASE("route: an agent that cannot get on along its run is still called stalled",
          "[route][flight]") {
    // The other half: the ladder has to go on working on a route. The first run ends inside
    // an obstacle; the agent stops in front of it and must say so.
    mini::World w;
    w.waypoints = {{{100, 0, 0}, infinity, infinity}, {{100, 100, 0}, infinity, infinity}};
    w.groups.push_back(routed_group({200, 100, 0}, 2));
    w.agents.push_back(member(10, {0, 0, 0}, {0, 0, 0}));
    Contact rock;
    rock.id = 900;
    rock.position = {100, 0, 0};
    rock.proxy.radius = 30.0;
    w.contacts.push_back(rock);
    const RouteFlight f = fly_route(w, 60.0);
    INFO("waiting " << f.waiting << ", blocked " << f.blocked << " ticks");
    CHECK(!f.ready);
    CHECK(f.waiting + f.blocked > 0);
    CHECK(f.assist > 0);
    CHECK(w.gap_to_contact(0, 0).gap >= 1.25 - 1e-3);
}

TEST_CASE("route: a corridor is kept through the turn onto its run", "[route][corridor][flight]") {
    // On a run that ends at a waypoint the preference was full cruise straight at the
    // waypoint. Nothing slowed the agent for the turn onto the next run, and the corridor is
    // only a pull back toward its axis: at 10 m/s with 1.8 m/s^2 the agent swung out of the
    // next corridor by several radii (8.97 m from the axis of a 5 m corridor after a turn of
    // 30 degrees, 40.87 m with 3 m and 90 degrees), Valid on every tick, the group never
    // asking for a new route, and the reason reading "held inside a corridor".
    const double pi = 3.14159265358979323846;
    struct Case {
        double degrees;
        double radius;
    };
    for (const Case c : {Case{30, 5}, Case{45, 8}, Case{90, 3}, Case{90, 10}, Case{150, 4}}) {
        const double turn = c.degrees * pi / 180.0;
        const Vec3 dir{std::cos(turn), std::sin(turn), 0};
        const Vec3 w0{150, 0, 0};
        const Vec3 w1 = w0 + dir * 150.0;
        mini::World w;
        w.waypoints = {{w0, c.radius, infinity}, {w1, c.radius, infinity}};
        w.groups.push_back(routed_group(w1 + dir * 100.0, 2));
        w.agents.push_back(member(10, {0, 0, 0}, {0, 0, 0}));
        const RouteFlight f = fly_route(w, 120.0);
        INFO("turn of " << c.degrees << " degrees into a corridor of " << c.radius
                        << " m: worst " << f.worst_off_axis[1] << " m from its axis, outside on "
                        << f.outside[1] << " ticks; first Hold at " << f.arrived_at
                        << " s; not Valid on " << f.not_valid << " ticks, needs_new_route on "
                        << f.needs_new_route);
        CHECK(f.worst_off_axis[1] <= c.radius);
        CHECK(f.outside[1] == 0);
        CHECK(f.ready);
        CHECK(f.not_valid == 0);
        CHECK(f.needs_new_route == 0);
        CHECK(f.corridor_blocked == 0);
    }
}

// Past the start of the run from `from` to `to` and further than `radius` from its axis: what
// the library calls outside the corridor.
bool outside_run(Vec3 from, Vec3 to, double radius, Vec3 point) {
    return dot(point - from, to - from) > 0 && off_segment(from, to, point) > radius;
}

TEST_CASE("route: members side by side keep the corridor through a turn",
          "[route][corridor][flight]") {
    // Three members abreast across the run, 6 m apart, in a corridor of 10 m: the outer ones
    // fly 6 m and more from the axis and have a third of the room of the one in the middle.
    const Vec3 w0{150, 0, 0};
    const Vec3 w1{150, 150, 0};
    mini::World w;
    w.waypoints = {{w0, 10.0, infinity}, {w1, 10.0, infinity}};
    Group g = routed_group({150, 260, 0}, 2);
    g.mode = GroupMode::Formation;
    w.groups.push_back(g);
    for (int k = 0; k < 3; ++k) {
        const double z = 6.0 * (k - 1);
        w.agents.push_back(member(static_cast<Id>(10 + k), {0, 0, z}, {0, 0, z}));
    }
    w.start();
    std::vector<AgentDebug> debug(w.agents.size());
    w.workspace().set_debug_sink(debug, no_id);
    std::uint32_t outside = 0;
    std::uint32_t not_valid = 0;
    std::uint32_t needs_new_route = 0;
    bool ready = false;
    for (int k = 0; k < 120 * mini::World::coordination_hz; ++k) {
        const std::vector<mini::Sample> at = w.frames.back();
        w.run_until(static_cast<double>(k + 1) / mini::World::coordination_hz);
        for (std::size_t i = 0; i < 3; ++i) {
            not_valid += w.orders.back()[i].status != Status::Valid;
            if (w.workspace().debug()[i].waypoint_index == 1) {
                outside += outside_run(w0, w1, 10.0, at[i].position);
            }
        }
        needs_new_route += w.workspace().group_reports()[0].needs_new_route;
        ready = w.workspace().group_reports()[0].ready;
    }
    INFO("outside the 10 m corridor on " << outside << " agent-ticks; not Valid on "
                                         << not_valid << "; needs_new_route on "
                                         << needs_new_route << " ticks; smallest gap "
                                         << w.smallest_gap().gap << " m");
    CHECK(outside == 0);
    CHECK(ready);
    CHECK(not_valid == 0);
    CHECK(needs_new_route == 0);
    CHECK(w.smallest_gap().gap >= 1.5);
}

TEST_CASE("route: an agent outside its corridor says so", "[route][corridor][flight]") {
    // It cannot always be kept. This agent comes up to the waypoint at 12 m/s with 25 m to
    // go and a turn of 90 degrees into a corridor of 3 m: there is no room to slow down in.
    // While it is outside, the order does not read "held inside a corridor" and the group
    // asks for a new route; once it is back inside, both stop.
    const Vec3 w0{25, 0, 0};
    const Vec3 w1{25, 300, 0};
    mini::World w;
    w.waypoints = {{w0, 3.0, infinity}, {w1, 3.0, infinity}};
    w.groups.push_back(routed_group({25, 400, 0}, 2));
    w.agents.push_back(member(10, {0, 0, 0}, {0, 0, 0}));
    w.agents[0].velocity = {12, 0, 0};
    w.start();
    std::vector<AgentDebug> debug(1);
    w.workspace().set_debug_sink(debug, no_id);
    std::uint32_t outside = 0;
    std::uint32_t outside_unreported = 0;
    std::uint32_t outside_corridor_reason = 0;
    std::uint32_t inside_reported = 0;
    for (int k = 0; k < 80 * mini::World::coordination_hz; ++k) {
        const Vec3 at = w.frames.back()[0].position;
        w.run_until(static_cast<double>(k + 1) / mini::World::coordination_hz);
        if (w.workspace().debug()[0].waypoint_index != 1) {
            continue;
        }
        const bool out = outside_run(w0, w1, 3.0, at);
        const bool reported = w.workspace().group_reports()[0].needs_new_route;
        outside += out;
        outside_unreported += out && !reported;
        outside_corridor_reason += out && w.orders.back()[0].reason == Reason::CorridorLimit;
        inside_reported += !out && reported;
    }
    INFO("outside on " << outside << " ticks, of which not reported " << outside_unreported
                       << ", reason CorridorLimit on " << outside_corridor_reason
                       << "; reported while inside on " << inside_reported);
    CHECK(outside > 0);
    CHECK(outside_unreported == 0);
    CHECK(outside_corridor_reason == 0);
    CHECK(inside_reported == 0);
    CHECK(w.workspace().group_reports()[0].ready);
}

TEST_CASE("route: a detour that leaves the corridor is reported for as long as the agent is "
          "outside",
          "[route][corridor][detour][flight]") {
    // An obstacle of radius 8 stands on the axis of a corridor of radius 8 (and of 12): the
    // way round it lies outside the corridor. A corridor is not a constraint of the check,
    // so the agent does go round, up to 16 m from the axis. What the host is owed is the
    // signal: from before the agent leaves the corridor until it is back inside, its group
    // asks for a new route, and the order does not read "held inside a corridor". The
    // request used to end as the agent passed the obstacle, at its furthest outside.
    for (const double radius : {8.0, 12.0}) {
        const Vec3 w0{0, 50, 0};
        const Vec3 w1{0, 300, 0};
        mini::World w;
        w.waypoints = {{w0, radius, infinity}, {w1, radius, infinity}};
        w.groups.push_back(routed_group({0, 400, 0}, 2));
        Agent a = mini::drone(10, {0, 0, 0}, Vec3{}, 3.3);
        a.has_destination = false;
        a.group = 1;
        a.has_slot = true;
        a.slot = {0, 0, 0};
        w.agents.push_back(a);
        Contact rock;
        rock.id = 900;
        rock.position = {0.3, 200, 0};
        rock.proxy.radius = 8.0;
        w.contacts.push_back(rock);
        w.start();
        std::uint32_t outside = 0;
        std::uint32_t outside_unreported = 0;
        std::uint32_t outside_other_reason = 0;
        std::uint32_t reported_before_leaving = 0;
        double furthest = 0;
        for (int k = 0; k < 75 * mini::World::coordination_hz; ++k) {
            const Vec3 at = w.frames.back()[0].position;
            w.run_until(static_cast<double>(k + 1) / mini::World::coordination_hz);
            const bool reported = w.workspace().group_reports()[0].needs_new_route;
            const double off = std::hypot(at.x, at.z);
            if (at.y > w0.y && at.y < w1.y && off > radius) {
                ++outside;
                outside_unreported += !reported;
                outside_other_reason += w.orders.back()[0].reason != Reason::RouteBlocked;
                furthest = std::max(furthest, off);
            } else if (outside == 0) {
                reported_before_leaving += reported;
            }
        }
        INFO("corridor " << radius << " m: outside on " << outside << " ticks, furthest "
                         << furthest << " m from the axis; not reported on "
                         << outside_unreported << ", another reason than RouteBlocked on "
                         << outside_other_reason << "; asked for a new route on "
                         << reported_before_leaving << " ticks before leaving");
        // It does leave: this pins that a corridor is advisory under a detour.
        CHECK(outside > 0);
        CHECK(furthest < 8.0 + 3.3 + 6.0);
        CHECK(outside_unreported == 0);
        CHECK(outside_other_reason == 0);
        // The host has several seconds of warning before the agent is outside.
        CHECK(reported_before_leaving >= 5 * mini::World::coordination_hz);
        CHECK(w.rejected == 0);
        CHECK(w.gap_to_contact(0, 0).gap >= 1.25);
        CHECK(w.workspace().group_reports()[0].ready);
        CHECK_FALSE(w.workspace().group_reports()[0].needs_new_route);
    }
}
