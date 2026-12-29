// An agent that is already inside the required separation opens it.
//
// When the present gap is below the required one, no candidate can be certified: all of them
// are tier 4 (or 3), and tiers 3 and 4 were ordered by the smallest gap minus the required
// one, the time of the first loss, the closing speed at the minimum and then the candidate's
// index. At rest inside the gap the smallest gap of every candidate that does not close in is
// the present gap, the loss is at time 0 and the closing speed is 0. The candidates that move
// away were even ranked a few millimetres WORSE than standing still: their paths accelerate,
// and the sweep's lower bound on an accelerated piece lies under the true gap by its
// refinement error, while the bound of the coast is exact. So the coast won on every tick,
// for ever, 5 cm short of the requirement with the destination straight away from the
// obstacle.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>

#include "flight_mini.h"

using namespace flightweave;

namespace {

Agent small_drone(Id id, Vec3 position, Vec3 destination) {
    return mini::drone(id, position, destination, 1.0);
}

double surface_gap(const mini::World& w, std::size_t i, std::size_t j) {
    return length(w.frames.back()[i].position - w.frames.back()[j].position) -
           w.agents[i].proxy.radius - w.agents[j].proxy.radius;
}

}  // namespace

TEST_CASE("inside the gap: an agent at rest just inside the required gap of an obstacle "
          "opens it",
          "[select][conflict][flight]") {
    for (const double x : {-12.2, -11.5}) {
        mini::World w;
        Contact hull;
        hull.id = 100;
        hull.proxy.radius = 10.0;
        w.contacts.push_back(hull);
        w.agents.push_back(small_drone(1, {x, 0, 0}, {-80, 0, 0}));
        w.start();
        // It is in conflict as it starts, and says so.
        w.run_until(0.05);
        CHECK(w.orders[0][0].status == Status::UnavoidableConflict);
        CHECK(w.orders[0][0].host_assist);
        // The required gap is 1.25 m (min_surface_gap 1 + one tracking tolerance).
        w.run_until(5.0);
        INFO("started at x = " << x << ", after 5 s at x = " << w.frames.back()[0].position.x);
        CHECK(-w.frames.back()[0].position.x - 1.0 - 10.0 >= 1.25);
        CHECK(w.orders.back()[0].status != Status::UnavoidableConflict);
        w.run_until(40.0);
        CHECK(w.settled(0, {-80, 0, 0}));
        CHECK(w.orders.back()[0].kind == OrderKind::Hold);
    }
}

TEST_CASE("inside the gap: the way out is away from the body, wherever the goal lies",
          "[select][conflict][flight]") {
    // The destination is on the far side of the obstacle. The agent first backs out of the
    // required gap, and only then goes round.
    mini::World w;
    Contact hull;
    hull.id = 100;
    hull.proxy.radius = 10.0;
    w.contacts.push_back(hull);
    w.agents.push_back(small_drone(1, {-12.0, 0, 0}, {40, 0, 0}));
    w.start();
    w.run_until(5.0);
    const Vec3 at = w.frames.back()[0].position;
    INFO("after 5 s at (" << at.x << ", " << at.y << ", " << at.z << ")");
    CHECK(length(at) - 11.0 >= 1.25);
    CHECK(w.orders.back()[0].status != Status::UnavoidableConflict);
    // Never deeper than it began (to the checker's own chord bound, 0.06 mm).
    CHECK(w.gap_to_contact(0, 0).gap >= 1.0 - 1e-3);
}

TEST_CASE("inside the gap: two agents at rest inside the required gap separate",
          "[select][conflict][flight]") {
    // 1.0 m apart at the surfaces where 1.5 m is required.
    SECTION("destinations straight apart") {
        mini::World w;
        w.agents.push_back(small_drone(1, {-1.5, 0, 0}, {-50, 0, 0}));
        w.agents.push_back(small_drone(2, {1.5, 0, 0}, {50, 0, 0}));
        w.start();
        w.run_until(5.0);
        INFO("gap after 5 s " << surface_gap(w, 0, 1) << " m");
        CHECK(surface_gap(w, 0, 1) >= 1.5);
        CHECK(w.orders.back()[0].status != Status::UnavoidableConflict);
        CHECK(w.orders.back()[1].status != Status::UnavoidableConflict);
        w.run_until(40.0);
        CHECK(w.settled(0, {-50, 0, 0}));
        CHECK(w.settled(1, {50, 0, 0}));
    }
    SECTION("destinations where they stand") {
        mini::World w;
        w.agents.push_back(small_drone(1, {-1.5, 0, 0}, {-1.5, 0, 0}));
        w.agents.push_back(small_drone(2, {1.5, 0, 0}, {1.5, 0, 0}));
        w.start();
        w.run_until(10.0);
        INFO("gap after 10 s " << surface_gap(w, 0, 1) << " m");
        CHECK(surface_gap(w, 0, 1) >= 1.5);
        CHECK(w.orders.back()[0].status != Status::UnavoidableConflict);
        CHECK(w.orders.back()[1].status != Status::UnavoidableConflict);
        // The gap was never made smaller on the way.
        CHECK(w.gap_between(0, 1).gap >= 1.0 - 1e-3);
    }
}

TEST_CASE("inside the gap: a tightened clearance is opened", "[select][conflict][flight]") {
    // settings.h: a tightened clearance "can put agents into a reported conflict until they
    // have opened the new distance". At 10 s the surface gap asked for becomes 3.0 m, which
    // is 3.5 m with the tracking tolerances.
    const auto fly = [](double half, bool holding) {
        mini::World w;
        w.agents.push_back(small_drone(1, {-half, 0, 0}, {-half, 0, 0}));
        w.agents.push_back(small_drone(2, {half, 0, 0}, {half, 0, 0}));
        w.start();
        w.run_until(10.0);
        REQUIRE(w.count_status(Status::UnavoidableConflict) == 0);
        REQUIRE((w.orders.back()[0].kind == OrderKind::Hold) == holding);
        REQUIRE((w.orders.back()[1].kind == OrderKind::Hold) == holding);
        const double before = surface_gap(w, 0, 1);
        w.config.safety.min_surface_gap = 3.0;
        w.run_until(10.05);
        CHECK(w.orders.back()[0].status == Status::UnavoidableConflict);
        CHECK(w.orders.back()[0].host_assist);
        w.run_until(30.0);
        INFO("gap " << before << " m before the change, " << surface_gap(w, 0, 1)
                    << " m 20 s after it");
        CHECK(surface_gap(w, 0, 1) >= 3.5);
        CHECK(w.orders.back()[0].status != Status::UnavoidableConflict);
        CHECK(w.orders.back()[1].status != Status::UnavoidableConflict);
        CHECK(w.gap_between(0, 1).gap >= before - 1e-3);
    };
    SECTION("two agents parked 2.0 m apart") { fly(2.0, false); }
    SECTION("two agents holding 3.2 m apart") { fly(2.6, true); }
}

TEST_CASE("inside the gap: coincident centres still coast", "[select][conflict][flight]") {
    // No direction separates two bodies at one point (limitations). Bounded, reported.
    mini::World w;
    w.agents.push_back(small_drone(1, {0, 0, 0}, {-50, 0, 0}));
    w.agents.push_back(small_drone(2, {0, 0, 0}, {50, 0, 0}));
    w.start();
    w.run_until(2.0);
    REQUIRE(w.rejected == 0);
    for (std::size_t i = 0; i < 2; ++i) {
        CHECK(w.orders.front()[i].status == Status::UnavoidableConflict);
        CHECK(w.orders.front()[i].host_assist);
        CHECK(w.orders.front()[i].kind == OrderKind::Coast);
        CHECK(w.peak_acceleration(i) <= 2.0 + 1e-9);
    }
}
