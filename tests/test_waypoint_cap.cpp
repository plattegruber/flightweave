// Waypoint::speed_cap holds until the member has passed the waypoint.
//
// A waypoint counts as reached, for where a member aims next, a spacing short of it (and on
// the first run when the member's frame origin is that near, a slot offset earlier still: a
// member turns with its group, not at its own plane). The cap went with the aim: from the
// tick the aim moved on, the cap of the next run applied. Four members on a run capped at
// 5 m/s were let go at 12 m and 23 m short of the waypoint and came through it at 10.5 m/s.
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <vector>

#include "flight_mini.h"

using namespace flightweave;

namespace {

// Four members of a school, two abreast and two 12 m behind, at the origin and flying +y.
mini::World four(Vec3 frame, std::vector<Waypoint> waypoints) {
    mini::World w;
    Group g;
    g.id = 1;
    g.mode = GroupMode::School;
    g.frame.position = frame;
    g.waypoint_count = static_cast<std::uint32_t>(waypoints.size());
    w.groups.push_back(g);
    w.waypoints = std::move(waypoints);
    Id id = 10;
    for (const Vec3 at : {Vec3{-6, 0, 0}, Vec3{6, 0, 0}, Vec3{-6, -12, 0}, Vec3{6, -12, 0}}) {
        Agent a = mini::drone(id++, at, Vec3{}, 1.0);
        a.has_destination = false;
        a.group = 1;
        a.has_slot = true;
        a.slot = at;
        w.agents.push_back(a);
    }
    return w;
}

// What a pilot tracking a 5 m/s preference overshoots by is centimetres per second.
constexpr double allowance = 0.1;

}  // namespace

TEST_CASE("waypoint cap: it holds up to the waypoint on a straight route",
          "[route][preference][flight]") {
    mini::World w = four({0, 400, 0}, {{{0, 100, 0}, 20.0, 5.0}, {{0, 300, 0}, 20.0, infinity}});
    w.start();
    double before = 0;  // m/s, fastest any member was short of the capped waypoint
    double after = 0;   // m/s, fastest any member was beyond it
    while (w.time() < 90.0) {
        w.step();
        for (const Agent& a : w.agents) {
            const double speed = length(a.velocity);
            if (a.position.y < 100.0 - 1e-6) {
                before = std::max(before, speed);
            } else {
                after = std::max(after, speed);
            }
        }
    }
    INFO("fastest short of the waypoint " << before << " m/s, beyond it " << after << " m/s");
    REQUIRE(w.rejected == 0);
    CHECK(before <= 5.0 + allowance);  // was 10.46 m/s
    CHECK(before > 4.5);               // and the run is flown at its cap
    CHECK(after > 9.0);                // the cap ends at the waypoint
    for (std::size_t i = 0; i < w.agents.size(); ++i) {
        CHECK(w.settled(i, Vec3{0, 400, 0} + w.agents[i].slot));
    }
}

TEST_CASE("waypoint cap: the cap of the last waypoint holds up to it, then the final leg is free",
          "[route][preference][flight]") {
    mini::World w = four({0, 400, 0}, {{{0, 100, 0}, infinity, 5.0}});
    w.start();
    double before = 0;
    double after = 0;
    while (w.time() < 90.0) {
        w.step();
        for (const Agent& a : w.agents) {
            const double speed = length(a.velocity);
            if (a.position.y < 100.0 - 1e-6) {
                before = std::max(before, speed);
            } else {
                after = std::max(after, speed);
            }
        }
    }
    INFO("fastest short of the waypoint " << before << " m/s, beyond it " << after << " m/s");
    REQUIRE(w.rejected == 0);
    CHECK(before <= 5.0 + allowance);
    CHECK(after > 9.0);
}

TEST_CASE("waypoint cap: at a turn it holds up to the plane that halves the turn",
          "[route][preference][flight]") {
    // Straight on through (0, 100, 0), then a right angle at (0, 300, 0), capped, then along
    // +x. The run to the corner ends for each member where its own lane turns: at the plane
    // through the corner along the bisector, x + (y - 300) = 0. The members on the inside of
    // the turn (x = +6) are through it 6 m before the corner, those outside 6 m after.
    mini::World w = four({300, 300, 0}, {{{0, 100, 0}, infinity, infinity},
                                         {{0, 300, 0}, infinity, 5.0},
                                         {{200, 300, 0}, infinity, infinity}});
    w.start();
    double before = 0;  // m/s, fastest on the capped run, from where a member has had room
                        // to slow down to its cap (13 m/s to 5 m/s takes 36 m) to the plane
    double after = 0;
    double inside_before = 0;  // the same for the two members on the inside of the turn
    while (w.time() < 150.0) {
        w.step();
        for (const Agent& a : w.agents) {
            const double speed = length(a.velocity);
            const bool short_of_plane = a.position.x + (a.position.y - 300.0) < -1e-6;
            if (a.position.y > 160.0 && short_of_plane) {
                before = std::max(before, speed);
                if (a.slot.x > 0) {
                    inside_before = std::max(inside_before, speed);
                }
            } else if (!short_of_plane) {
                after = std::max(after, speed);
            }
        }
    }
    INFO("fastest short of the plane " << before << " m/s (inside lane " << inside_before
                                       << " m/s), beyond it " << after << " m/s");
    REQUIRE(w.rejected == 0);
    CHECK(before <= 5.0 + allowance);
    CHECK(inside_before > 4.5);
    CHECK(after > 9.0);
    for (std::size_t i = 0; i < w.agents.size(); ++i) {
        CHECK(w.settled(i, Vec3{300, 300, 0} + w.agents[i].slot));
    }
}

TEST_CASE("waypoint cap: at a turn at the first waypoint it holds up to the next run",
          "[route][preference][flight]") {
    // A right angle at (0, 100, 0), the first waypoint, then along +x. The first run has no
    // start the library remembers and so no direction of its own; its cap holds until the
    // member is through the plane across the run that follows (x >= 0).
    mini::World w = four({300, 100, 0}, {{{0, 100, 0}, infinity, 5.0}, {{200, 100, 0}, infinity, infinity}});
    w.start();
    double before = 0;
    double after = 0;
    while (w.time() < 120.0) {
        w.step();
        for (const Agent& a : w.agents) {
            const double speed = length(a.velocity);
            if (a.position.x < -1e-6) {
                before = std::max(before, speed);
            } else if (a.position.x > 20.0) {
                after = std::max(after, speed);
            }
        }
    }
    INFO("fastest short of the next run " << before << " m/s, on it " << after << " m/s");
    REQUIRE(w.rejected == 0);
    CHECK(before <= 5.0 + allowance);
    CHECK(after > 9.0);
    for (std::size_t i = 0; i < w.agents.size(); ++i) {
        CHECK(w.settled(i, Vec3{300, 100, 0} + w.agents[i].slot));
    }
}

TEST_CASE("waypoint cap: a route that doubles back does not keep the cap for good",
          "[route][preference][flight]") {
    // The second run leads back the way the first came. A member turns short of the first
    // waypoint and never crosses the plane across the run it came on; it is on the next run
    // from where it turns, and flies that at the next run's speed.
    mini::World w = four({0, -200, 0}, {{{0, 100, 0}, infinity, 5.0}, {{0, -100, 0}, infinity, infinity}});
    w.start();
    double outbound = 0;  // m/s, fastest while flying +y
    double back = 0;      // m/s, fastest while flying -y
    while (w.time() < 120.0) {
        w.step();
        for (const Agent& a : w.agents) {
            (a.velocity.y > 0 ? outbound : back) =
                    std::max(a.velocity.y > 0 ? outbound : back, length(a.velocity));
        }
    }
    INFO("fastest outbound " << outbound << " m/s, on the way back " << back << " m/s");
    REQUIRE(w.rejected == 0);
    CHECK(outbound <= 5.0 + allowance);
    CHECK(back > 9.0);
}
