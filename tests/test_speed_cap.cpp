// Guidance::speed_cap is a cap the order's own reference motion keeps.
//
// The field carried the cruise speed in force (style, waypoint and leg caps), while the
// manoeuvres an agent may choose from are limited by its Ability only. A school told to
// cruise at 1.5 m/s that had to get out of the way of traffic was given orders whose
// reference ran at 4.3 m/s under a speed_cap of 1.5 in the same Guidance: a pilot that
// enforced the cap as documented could not follow the reference it was certified on.
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>

#include "flight_mini.h"

using namespace flightweave;

namespace {

struct Caps {
    std::uint64_t over = 0;        // reference samples above the order's own speed_cap
    double worst_excess = 0;       // m/s
    double peak_reference = 0;     // m/s, relative to the rest velocity
    double least_cap = infinity;   // m/s, over every order
    std::uint64_t above_cruise = 0;  // orders whose cap is above the style's cruise speed
};

// Six members of a school with this cruise speed, on their way to berths 300 m ahead, and
// one vessel of traffic.
Caps fly(double cruise, Vec3 traffic_from, Vec3 traffic_velocity, double seconds) {
    mini::World w;
    Group g;
    g.id = 1;
    g.mode = GroupMode::School;
    g.frame.position = {0, 300, 0};
    g.style.cruise_speed = cruise;
    w.groups.push_back(g);
    for (int i = 0; i < 6; ++i) {
        const Vec3 at{(i % 3) * 12.0 - 12.0, (i / 3) * -12.0, 0};
        Agent a = mini::drone(static_cast<Id>(i + 1), at, Vec3{}, 3.3);
        a.has_destination = false;
        a.group = 1;
        a.has_slot = true;
        a.slot = at;
        w.agents.push_back(a);
    }
    Contact vessel;
    vessel.id = 900;
    vessel.kind = ContactKind::Traffic;
    vessel.position = traffic_from;
    vessel.velocity = traffic_velocity;
    vessel.proxy.radius = 8.0;
    w.contacts.push_back(vessel);
    w.start();

    Caps out;
    const double dt = 1.0 / mini::World::coordination_hz;
    const auto ticks = static_cast<std::uint64_t>(seconds * mini::World::coordination_hz);
    for (std::uint64_t k = 0; k < ticks; ++k) {
        w.run_until(static_cast<double>(k + 1) * dt);
        for (const Guidance& order : w.orders.back()) {
            out.least_cap = std::min(out.least_cap, order.speed_cap);
            if (order.kind != OrderKind::Velocity && order.kind != OrderKind::Coast &&
                order.kind != OrderKind::Stop) {
                continue;
            }
            out.above_cruise += order.speed_cap > cruise;
            // The physics instants of the commit, and the expiry branch after it.
            for (const double t : {0.0, dt / 3, 2 * dt / 3, dt, 2 * dt, 5 * dt}) {
                const double speed =
                        length(reference(order, dt, t).velocity - order.rest_velocity);
                out.peak_reference = std::max(out.peak_reference, speed);
                if (speed > order.speed_cap + 1e-9) {
                    ++out.over;
                    out.worst_excess = std::max(out.worst_excess, speed - order.speed_cap);
                }
            }
        }
    }
    REQUIRE(w.rejected == 0);
    CHECK(w.smallest_gap().gap >= 1.0);
    return out;
}

}  // namespace

TEST_CASE("speed cap: the reference of an order never runs above the order's speed_cap",
          "[orders][flight]") {
    // Overtaken from behind by a vessel at 9 m/s: the school has to move faster than its
    // cruise of 1.5 m/s to clear the track.
    const Caps slow = fly(1.5, {0, -200, 0}, {0, 9, 0}, 75.0);
    INFO("cruise 1.5: " << slow.over << " samples above the cap, worst by " << slow.worst_excess
                        << " m/s; reference peak " << slow.peak_reference << " m/s");
    CHECK(slow.over == 0);
    // The avoidance is still flown above the cruise speed (it is not what was taken away),
    // and the cap says so; it never reads below the cruise in force.
    CHECK(slow.peak_reference > 3.0);
    CHECK(slow.above_cruise > 0);
    CHECK(slow.least_cap >= 1.5);

    // Crossing traffic, cruise 4 m/s.
    const Caps crossing = fly(4.0, {-150, 100, 0}, {6, 0, 0}, 75.0);
    INFO("cruise 4: " << crossing.over << " samples above the cap, worst by "
                      << crossing.worst_excess << " m/s");
    CHECK(crossing.over == 0);
    CHECK(crossing.least_cap >= 4.0);
}

TEST_CASE("speed cap: without avoidance the cap is the cruise speed", "[orders][flight]") {
    // The same school with the vessel far away: nothing takes the reference above cruise,
    // and every order carries the cruise speed as before.
    const Caps calm = fly(1.5, {0, -5000, 0}, {0, -9, 0}, 30.0);
    CHECK(calm.over == 0);
    CHECK(calm.above_cruise == 0);
    CHECK(calm.least_cap == 1.5);
}

TEST_CASE("speed cap: an agent that starts faster than its cruise is not capped below itself",
          "[orders][flight]") {
    // One drone 30 m from its destination at 12 m/s: the leg's cruise is 3.8 m/s, and the
    // first orders brake from 12. They carried a speed_cap of 3.795 under a reference at
    // 12.000 (92 of 400 orders, worst by 8.205 m/s).
    mini::World w;
    w.agents.push_back(mini::drone(1, {0, 0, 0}, {0, 30, 0}));
    w.agents[0].velocity = {0, 12, 0};
    w.start();
    w.run_until(20.0);
    std::size_t moving = 0, over = 0, above_cruise = 0;
    double worst = 0;
    for (const auto& tick : w.orders) {
        const Guidance& o = tick[0];
        if (o.kind != OrderKind::Velocity && o.kind != OrderKind::Coast &&
            o.kind != OrderKind::Stop) {
            continue;
        }
        ++moving;
        for (const double t : {0.0, 0.025, 0.05}) {
            const double speed = length(reference(o, 0.05, t).velocity - o.rest_velocity);
            if (speed > o.speed_cap + 1e-9) {
                ++over;
                worst = std::max(worst, speed - o.speed_cap);
            }
        }
        above_cruise += o.speed_cap > 11.0;
    }
    INFO(over << " reference samples of " << moving << " moving orders above the cap, worst by "
              << worst << " m/s");
    CHECK(moving > 50);
    CHECK(over == 0);
    CHECK(above_cruise > 0);  // the first order says 12 m/s, which is what it starts from
}
