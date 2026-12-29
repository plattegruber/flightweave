// An agent that is Blocked in front of a wall comes to rest.
//
// The stall ladder adds a sidestep to the preference from its second stage on. It stayed in
// the preference after the last stage, so an agent that had reported Blocked with a blocked
// route went on being flown across the face of what blocked it: 66.6 m of path for 0.47 m of
// net displacement in the 68 s after the report, 26 reversals, a Velocity or a Stop order on
// every tick, at up to 2.3 m/s. The report was right and the motion was not: Blocked says the
// library has nothing left to try, and the host is asked to help.
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>

#include "flight_mini.h"
#include "flightweave/flightweave.h"

using namespace flightweave;

namespace {

// 49 obstacles of radius 6 on a 10 m grid in the plane x = 0: no gap a drone of radius 1
// passes with its clearance. One drone flies at the middle of it.
mini::World wall_scene() {
    mini::World w;
    w.agents.push_back(mini::drone(1, {-80, 0, 0}, {80, 0, 0}, 1.0));
    Id id = 100;
    for (int i = -3; i <= 3; ++i) {
        for (int j = -3; j <= 3; ++j) {
            Contact c;
            c.id = id++;
            c.kind = ContactKind::Obstacle;
            c.position = {0, 10.0 * i, 10.0 * j};
            c.proxy.radius = 6;
            w.contacts.push_back(c);
        }
    }
    return w;
}

struct Rest {
    std::size_t blocked = 0;  // coordination ticks with Status::Blocked
    std::size_t counted = 0;  // of them, after the five seconds allowed for settling
    std::size_t thrust = 0;   // of those, with a Velocity or Stop order
    double path = 0;          // m flown over the counted ticks
    double peak = 0;          // m/s, largest speed over the counted ticks
    bool assist = false;      // host_assist on the last order
    Reason reason = Reason::None;
};

// Flies `w` until `seconds` and measures what the agent does while it is Blocked.
Rest measure(mini::World& w, double seconds) {
    Rest r;
    std::size_t seen = w.orders.size();
    bool counting = false;
    while (w.time() < seconds) {
        const Vec3 before = w.agents[0].position;
        w.step();
        if (w.orders.size() != seen) {
            seen = w.orders.size();
            const Guidance& order = w.orders.back()[0];
            counting = false;
            if (order.status == Status::Blocked) {
                ++r.blocked;
                r.assist = order.host_assist;
                r.reason = order.reason;
                if (r.blocked > 100) {
                    counting = true;
                    ++r.counted;
                    r.thrust += order.kind == OrderKind::Velocity ||
                                order.kind == OrderKind::Stop;
                }
            }
        }
        if (counting) {
            r.path += length(w.agents[0].position - before);
            r.peak = std::max(r.peak, length(w.agents[0].velocity));
        }
    }
    return r;
}

}  // namespace

TEST_CASE("blocked: an agent in front of a wall it cannot pass comes to rest",
          "[progress][preference][flight]") {
    mini::World w = wall_scene();
    w.start();
    const Rest r = measure(w, 120.0);
    INFO(r.blocked << " Blocked ticks, " << r.counted << " counted, " << r.thrust
                   << " with thrust, path " << r.path << " m, peak " << r.peak << " m/s");
    REQUIRE(w.rejected == 0);
    REQUIRE(r.counted > 1000);
    CHECK(r.assist);
    CHECK(r.reason == Reason::RouteBlocked);
    CHECK(r.peak < 0.15);  // was 2.30 m/s
    CHECK(r.path < 0.5);   // was 62.3 m
    CHECK(r.thrust * 10 < r.counted);  // was every tick
    CHECK(w.smallest_gap().gap >= w.config.safety.min_surface_gap);
}

TEST_CASE("blocked: the agent flies on when what blocked it is taken away",
          "[progress][preference][flight]") {
    mini::World w = wall_scene();
    w.start();
    w.run_until(90.0);
    REQUIRE(w.orders.back()[0].status == Status::Blocked);
    // The host opens the wall: the obstacles near the axis go.
    for (Contact& c : w.contacts) {
        if (length(Vec3{0, c.position.y, c.position.z}) < 25.0) {
            c.position.x = 5000.0;
        }
    }
    w.run_until(150.0);
    CHECK(w.settled(0, {80, 0, 0}));
    CHECK(w.orders.back()[0].status == Status::Valid);
    REQUIRE(w.rejected == 0);
}
