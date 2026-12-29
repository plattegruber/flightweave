// Modules "pilot" and "diagnostics": the reference motion of every order kind, the order
// hash, group reports and their latches, the tick tally and the debug record.
//
// Only pilot.cpp and diagnostics.cpp are exercised. Where another module's behaviour is
// needed (the contingency path of path.h, the working model of a tick) a small local fake
// stands in for it.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flightweave/pilot.h"

#include "diagnostics.h"
#include "hashing.h"
#include "model.h"

using namespace flightweave;
using Catch::Approx;

namespace {

constexpr double dt = 0.05;

bool near(Vec3 a, Vec3 b, double tolerance = 1e-12) {
    return length(a - b) <= tolerance;
}

Guidance velocity_order() {
    Guidance order;
    order.id = 7;
    order.kind = OrderKind::Velocity;
    order.status = Status::Valid;
    order.phase = Phase::Transit;
    order.velocity = {3.0, -1.0, 0.5};
    order.acceleration = {1.2, 0.9, -0.6};
    order.commit_time = dt;
    order.speed_cap = 13.3;
    order.acceleration_cap = 1.8;
    order.rest_velocity = {0.5, 0.25, 0.0};
    order.fallback_brake = 1.7;
    order.issued_tick = 100;
    order.valid_until_tick = 102;  // one period plus one grace tick
    return order;
}

// Local stand-in for detail::contingency_path with no latency and no response delay:
// velocity after the commit, the hold and the straight brake, integrated exactly.
struct FakeContingency {
    Vec3 v0, a;
    double commit, expiry;
    Vec3 rest;
    double brake;

    Vec3 velocity(double t) const {
        const Vec3 held = v0 + a * std::min(commit, expiry);
        if (t < expiry) return v0 + a * std::min(t, commit);
        const Vec3 error = held - rest;
        const double size = length(error);
        const double s = t - expiry;
        if (size == 0 || s >= size / brake) return rest;
        return held - error * (brake * s / size);
    }
};

}  // namespace

// --- reference(): one case per order kind ---------------------------------------------------

TEST_CASE("pilot: OrderKind::None is no thrust and all zero at any time", "[pilot]") {
    Guidance order;  // default kind None
    order.velocity = {5, 5, 5};
    order.rest_velocity = {1, 0, 0};
    order.fallback_brake = 2;
    for (double t : {0.0, 0.01, 1.0, 100.0}) {
        const Reference r = reference(order, dt, t);
        CHECK_FALSE(r.thrust);
        CHECK(r.velocity == Vec3{});
        CHECK(r.acceleration == Vec3{});
        CHECK_FALSE(r.has_position);
        CHECK_FALSE(r.expired);
        CHECK_FALSE(r.at_rest);
    }
}

TEST_CASE("pilot: Coast keeps its velocity without thrust until expiry", "[pilot]") {
    Guidance order = velocity_order();
    order.kind = OrderKind::Coast;
    order.acceleration = {};
    order.commit_time = 0;
    const double expiry = 2 * dt;

    for (double t : {0.0, 0.03, 0.0999}) {
        const Reference r = reference(order, dt, t);
        CHECK_FALSE(r.thrust);
        CHECK(r.velocity == order.velocity);
        CHECK(r.acceleration == Vec3{});
        CHECK_FALSE(r.expired);
        CHECK_FALSE(r.at_rest);
    }

    // After expiry: straight brake from the coasting velocity to the rest velocity.
    const Vec3 error = order.velocity - order.rest_velocity;
    const double stop_time = length(error) / order.fallback_brake;
    const double s = 0.4;
    REQUIRE(s < stop_time);
    const Reference r = reference(order, dt, expiry + s);
    CHECK(r.thrust);
    CHECK(r.expired);
    CHECK_FALSE(r.at_rest);
    CHECK(near(r.velocity, order.velocity - normalized(error) * (order.fallback_brake * s)));
    CHECK(near(r.acceleration, -(normalized(error) * order.fallback_brake)));
    CHECK(length(r.acceleration) == Approx(order.fallback_brake).epsilon(1e-12));
}

TEST_CASE("pilot: Velocity ramps for the commit, holds, then brakes to rest", "[pilot]") {
    const Guidance order = velocity_order();
    const double expiry = 2 * dt;

    SECTION("commit: velocity + acceleration * t") {
        for (double t : {0.0, 0.01, 0.025, 0.0499}) {
            const Reference r = reference(order, dt, t);
            CHECK(r.thrust);
            CHECK_FALSE(r.expired);
            CHECK_FALSE(r.has_position);
            CHECK(near(r.velocity, order.velocity + order.acceleration * t));
            CHECK(r.acceleration == order.acceleration);
        }
        CHECK(reference(order, dt, 0.0).velocity == order.velocity);
    }
    SECTION("hold: the velocity reached, zero acceleration") {
        const Vec3 held = order.velocity + order.acceleration * dt;
        for (double t : {dt, 0.06, 0.0999}) {
            const Reference r = reference(order, dt, t);
            CHECK(r.thrust);
            CHECK_FALSE(r.expired);
            CHECK(r.velocity == held);
            CHECK(r.acceleration == Vec3{});
        }
    }
    SECTION("expiry: brake at fallback_brake straight to rest_velocity, then keep it") {
        const Vec3 held = order.velocity + order.acceleration * dt;
        const Vec3 error = held - order.rest_velocity;
        const double stop_time = length(error) / order.fallback_brake;

        const Reference at = reference(order, dt, expiry);
        CHECK(at.expired);
        CHECK_FALSE(at.at_rest);
        CHECK(near(at.velocity, held));

        for (double fraction : {0.1, 0.5, 0.9}) {
            const double s = fraction * stop_time;
            const Reference r = reference(order, dt, expiry + s);
            CHECK(r.expired);
            CHECK_FALSE(r.at_rest);
            // The error shrinks along its own direction: no sideways component appears.
            const Vec3 now = r.velocity - order.rest_velocity;
            CHECK(length(cross(now, error)) <= 1e-12 * length_squared(error));
            CHECK(length(now) == Approx(length(error) - order.fallback_brake * s).margin(1e-12));
            CHECK(length(r.acceleration) == Approx(order.fallback_brake).epsilon(1e-12));
        }

        for (double after : {0.0, 1e-9, 1.0, 1000.0}) {
            const Reference r = reference(order, dt, expiry + stop_time + after);
            CHECK(r.thrust);
            CHECK(r.expired);
            CHECK(r.at_rest);
            CHECK(r.velocity == order.rest_velocity);  // exactly, not to rounding
            CHECK(r.acceleration == Vec3{});
        }
    }
    SECTION("agrees with the contingency it was certified as") {
        const FakeContingency path{order.velocity,      order.acceleration, order.commit_time,
                                   expiry,              order.rest_velocity,
                                   order.fallback_brake};
        for (int k = 0; k <= 400; ++k) {
            const double t = k * (1.0 / 60.0) * 0.25;
            CHECK(near(reference(order, dt, t).velocity, path.velocity(t), 1e-12));
        }
    }
}

TEST_CASE("pilot: Hold rides the target point until expiry", "[pilot]") {
    Guidance order;
    order.id = 3;
    order.kind = OrderKind::Hold;
    order.target_position = {10, 488, -6};
    order.target_velocity = {0.5, 0.0, -0.25};
    order.target_acceleration = {0.0, 0.2, 0.1};
    order.rest_velocity = {0.5, 0.0, 0.0};
    order.fallback_brake = 1.7;
    order.velocity = {99, 99, 99};  // not used by Hold
    order.issued_tick = 10;
    order.valid_until_tick = 12;
    const double expiry = 2 * dt;

    for (double t : {0.0, 0.02, 0.05, 0.0999}) {
        const Reference r = reference(order, dt, t);
        CHECK(r.thrust);
        CHECK(r.has_position);
        CHECK_FALSE(r.expired);
        CHECK(near(r.position, order.target_position + order.target_velocity * t +
                                   order.target_acceleration * (0.5 * t * t)));
        CHECK(near(r.velocity, order.target_velocity + order.target_acceleration * t));
        CHECK(r.acceleration == order.target_acceleration);
    }
    CHECK(reference(order, dt, 0.0).position == order.target_position);

    // Expired: no position any more; brake from the target's velocity at expiry.
    const Vec3 at_expiry = order.target_velocity + order.target_acceleration * expiry;
    const Vec3 error = at_expiry - order.rest_velocity;
    const double stop_time = length(error) / order.fallback_brake;
    const Reference r = reference(order, dt, expiry + 0.5 * stop_time);
    CHECK(r.expired);
    CHECK_FALSE(r.has_position);
    CHECK(r.position == Vec3{});
    CHECK(near(r.velocity, at_expiry - error * 0.5));
    const Reference rest = reference(order, dt, expiry + stop_time + 0.01);
    CHECK(rest.at_rest);
    CHECK(rest.velocity == order.rest_velocity);
}

TEST_CASE("pilot: Stop is the expiry branch from second 0", "[pilot]") {
    Guidance order = velocity_order();
    order.kind = OrderKind::Stop;
    order.acceleration = {};
    order.commit_time = 0;
    order.valid_until_tick = order.issued_tick + 3;  // validity does not delay the brake

    const Vec3 error = order.velocity - order.rest_velocity;
    const double stop_time = length(error) / order.fallback_brake;

    const Reference start = reference(order, dt, 0.0);
    CHECK(start.thrust);
    CHECK(start.velocity == order.velocity);
    CHECK(near(start.acceleration, -(normalized(error) * order.fallback_brake)));
    CHECK_FALSE(start.at_rest);
    CHECK_FALSE(start.expired);  // braking, but its validity has not run out yet

    const Reference mid = reference(order, dt, 0.5 * stop_time);
    CHECK(near(mid.velocity, order.rest_velocity + error * 0.5));

    const Reference late = reference(order, dt, 3 * dt);
    CHECK(late.expired);  // the same motion either side of the validity limit
    CHECK(near(late.velocity,
               order.velocity - normalized(error) * (order.fallback_brake * 3 * dt)));

    const Reference rest = reference(order, dt, stop_time);
    CHECK(rest.at_rest);
    CHECK(rest.velocity == order.rest_velocity);
    CHECK(rest.acceleration == Vec3{});
}

TEST_CASE("pilot: an expired order of any kind matches a Stop issued at expiry", "[pilot]") {
    // "An expired order is its certified contingency": after expiry, Coast, Velocity and
    // Hold are the Stop order whose velocity is the one the reference had at expiry.
    const double expiry = 2 * dt;
    std::array<Guidance, 3> orders{};
    orders[0] = velocity_order();
    orders[1] = velocity_order();
    orders[1].kind = OrderKind::Coast;
    orders[1].acceleration = {};
    orders[1].commit_time = 0;
    orders[2] = velocity_order();
    orders[2].kind = OrderKind::Hold;
    orders[2].target_velocity = {0.6, 0.2, 0.1};
    orders[2].target_acceleration = {0.1, 0.0, -0.3};

    for (const Guidance& order : orders) {
        Guidance stop = order;
        stop.kind = OrderKind::Stop;
        stop.velocity = reference(order, dt, expiry).velocity;
        for (double s : {0.0, 0.1, 0.7, 1.5, 5.0}) {
            const Reference a = reference(order, dt, expiry + s);
            const Reference b = reference(stop, dt, s);
            CHECK(near(a.velocity, b.velocity, 1e-12));
            CHECK(near(a.acceleration, b.acceleration, 1e-12));
            CHECK(a.at_rest == b.at_rest);
            CHECK(a.expired);
            CHECK_FALSE(a.has_position);
        }
    }
}

// --- reference(): joins, limits and edge cases ------------------------------------------------

TEST_CASE("pilot: the reference velocity is continuous at every segment join", "[pilot]") {
    std::array<Guidance, 4> orders{};
    orders[0] = velocity_order();
    orders[1] = velocity_order();
    orders[1].kind = OrderKind::Coast;
    orders[1].acceleration = {};
    orders[1].commit_time = 0;
    orders[2] = velocity_order();
    orders[2].kind = OrderKind::Hold;
    orders[2].target_velocity = {0.6, 0.2, 0.1};
    orders[2].target_acceleration = {0.1, 0.0, -0.3};
    orders[3] = velocity_order();
    orders[3].kind = OrderKind::Stop;

    const double eps = 1e-7;
    for (const Guidance& order : orders) {
        const double expiry = 2 * dt;
        const Vec3 at_expiry = reference(order, dt, expiry).velocity;
        const double stop_time =
            length((order.kind == OrderKind::Stop ? order.velocity : at_expiry) -
                   order.rest_velocity) / order.fallback_brake;
        const double brake_start = order.kind == OrderKind::Stop ? 0.0 : expiry;
        const std::array<double, 3> joins{order.commit_time, expiry, brake_start + stop_time};
        const double rate = std::max({length(order.acceleration), order.fallback_brake,
                                      length(order.target_acceleration)});
        for (double join : joins) {
            if (join <= eps) continue;
            const Reference before = reference(order, dt, join - eps);
            const Reference at = reference(order, dt, join);
            const Reference after = reference(order, dt, join + eps);
            // No jump: the change across the join is bounded by rate * time.
            CHECK(length(at.velocity - before.velocity) <= rate * eps * 1.001 + 1e-13);
            CHECK(length(after.velocity - at.velocity) <= rate * eps * 1.001 + 1e-13);
        }
    }
}

TEST_CASE("pilot: the reference never changes faster than the order's rates", "[pilot]") {
    // Sampled at 60 Hz as a physics host would: every finite difference of the reference
    // velocity stays within max(|acceleration|, fallback_brake), which is what lets a pilot
    // without an acceleration limit of its own follow it.
    const Guidance order = velocity_order();
    const double rate = std::max(length(order.acceleration), order.fallback_brake);
    const double h = 1.0 / 60.0;
    Vec3 last = reference(order, dt, 0.0).velocity;
    double last_error = infinity;
    bool reached = false;
    for (int k = 1; k <= 600; ++k) {
        const Reference r = reference(order, dt, k * h);
        CHECK(length(r.velocity - last) <= rate * h * (1 + 1e-9));
        CHECK(length(r.acceleration) <= rate * (1 + 1e-12));
        if (r.expired) {
            // Once braking, the error to the rest velocity never grows.
            const double error = length(r.velocity - order.rest_velocity);
            CHECK(error <= last_error);
            last_error = error;
        }
        if (reached) CHECK(r.at_rest);  // rest is absorbing
        reached = reached || r.at_rest;
        last = r.velocity;
    }
    CHECK(reached);
}

TEST_CASE("pilot: expiry edge cases", "[pilot]") {
    SECTION("validity that ends at or before the issue tick is expired from second 0") {
        for (Tick until : {Tick{100}, Tick{99}, Tick{0}}) {
            Guidance order = velocity_order();
            order.valid_until_tick = until;
            const Reference r = reference(order, dt, 0.0);
            CHECK(r.expired);
            CHECK(r.velocity == order.velocity);  // the ramp never started
            const Vec3 error = order.velocity - order.rest_velocity;
            CHECK(near(r.acceleration, -(normalized(error) * order.fallback_brake)));
        }
    }
    SECTION("expiry inside the commit brakes from the velocity the ramp had reached") {
        Guidance order = velocity_order();
        order.commit_time = 3 * dt;  // longer than its validity of 2 dt
        const double expiry = 2 * dt;
        const Vec3 reached = order.velocity + order.acceleration * expiry;
        CHECK(near(reference(order, dt, expiry).velocity, reached));
        const Reference before = reference(order, dt, expiry - 1e-9);
        CHECK(before.acceleration == order.acceleration);
        const Reference r = reference(order, dt, expiry + 0.1);
        const Vec3 error = reached - order.rest_velocity;
        CHECK(near(r.velocity, reached - normalized(error) * (order.fallback_brake * 0.1)));
    }
    SECTION("already at the rest velocity: at rest at once") {
        Guidance order = velocity_order();
        order.kind = OrderKind::Stop;
        order.velocity = order.rest_velocity;
        const Reference r = reference(order, dt, 0.0);
        CHECK(r.at_rest);
        CHECK(r.velocity == order.rest_velocity);
        CHECK(r.acceleration == Vec3{});
    }
    SECTION("rest velocity is the frame's, not zero") {
        Guidance order = velocity_order();
        order.kind = OrderKind::Stop;
        order.velocity = {};  // at rest in the reference frame, not in the group's
        order.rest_velocity = {0.0, 8.0, 0.0};
        const Reference r = reference(order, dt, 1.0);
        CHECK(near(r.velocity, Vec3{0.0, 1.7, 0.0}));  // speeding up to stay with the leader
        CHECK(reference(order, dt, 8.0 / 1.7 + 0.01).velocity == order.rest_velocity);
    }
    SECTION("a brake of zero never demands an impulse") {
        Guidance order = velocity_order();
        order.kind = OrderKind::Stop;
        order.fallback_brake = 0;
        const Reference r = reference(order, dt, 50.0);
        CHECK(r.velocity == order.velocity);
        CHECK(r.acceleration == Vec3{});
        CHECK_FALSE(r.at_rest);
        CHECK(is_finite(r.velocity));
    }
    SECTION("negative time reads as the moment of receipt") {
        const Guidance order = velocity_order();
        const Reference a = reference(order, dt, -1.0);
        const Reference b = reference(order, dt, 0.0);
        CHECK(a.velocity == b.velocity);
        CHECK(a.acceleration == b.acceleration);
        CHECK(a.expired == b.expired);
    }
    SECTION("the coordination period scales the validity") {
        const Guidance order = velocity_order();  // two ticks of validity
        CHECK_FALSE(reference(order, 0.1, 0.15).expired);
        CHECK(reference(order, 0.1, 0.2).expired);
        CHECK(reference(order, 0.05, 0.15).expired);
    }
}

// --- hash(span<Guidance>) -----------------------------------------------------------------------

namespace {

std::vector<Guidance> some_orders() {
    std::vector<Guidance> orders;
    for (std::uint64_t k = 0; k < 9; ++k) {
        Guidance order = velocity_order();
        order.id = 100 + k;
        order.velocity = {1.0 * static_cast<double>(k), -2.0, 0.25 * static_cast<double>(k)};
        order.kind = k % 3 == 0 ? OrderKind::Coast : OrderKind::Velocity;
        order.limiting_id = k % 2 == 0 ? no_id : 100 + k - 1;
        order.limiting_kind = k % 2 == 0 ? Entity::None : Entity::Agent;
        orders.push_back(order);
    }
    return orders;
}

}  // namespace

TEST_CASE("pilot: the order hash does not depend on the order of the span", "[pilot][hash]") {
    const std::vector<Guidance> orders = some_orders();
    const std::uint64_t expected = hash(orders);
    CHECK(hash(orders) == expected);  // pure

    std::vector<Guidance> shuffled = orders;
    std::reverse(shuffled.begin(), shuffled.end());
    CHECK(hash(shuffled) == expected);
    for (int k = 0; k < 20; ++k) {
        std::next_permutation(shuffled.begin(), shuffled.end(),
                              [](const Guidance& a, const Guidance& b) { return a.id < b.id; });
        CHECK(hash(shuffled) == expected);
    }
    std::rotate(shuffled.begin(), shuffled.begin() + 4, shuffled.end());
    CHECK(hash(shuffled) == expected);

    CHECK(hash(std::span<const Guidance>{}) == 0);
}

TEST_CASE("pilot: the order hash sees every field", "[pilot][hash]") {
    const std::vector<Guidance> orders = some_orders();
    const std::uint64_t base = hash(orders);

    const auto differs = [&](auto&& change) {
        std::vector<Guidance> other = orders;
        change(other[4]);
        return hash(other) != base;
    };
    CHECK(differs([](Guidance& o) { o.id = 999; }));
    CHECK(differs([](Guidance& o) { o.kind = OrderKind::Stop; }));
    CHECK(differs([](Guidance& o) { o.status = Status::Waiting; }));
    CHECK(differs([](Guidance& o) { o.reason = Reason::Detour; }));
    CHECK(differs([](Guidance& o) { o.phase = Phase::Avoid; }));
    CHECK(differs([](Guidance& o) { o.host_assist = true; }));
    CHECK(differs([](Guidance& o) { o.velocity.z += 1e-9; }));
    CHECK(differs([](Guidance& o) { o.acceleration.x += 1e-9; }));
    CHECK(differs([](Guidance& o) { o.commit_time = 0.1; }));
    CHECK(differs([](Guidance& o) { o.target_position.y = 1; }));
    CHECK(differs([](Guidance& o) { o.target_velocity.y = 1; }));
    CHECK(differs([](Guidance& o) { o.target_acceleration.y = 1; }));
    CHECK(differs([](Guidance& o) { o.target_offset.y = 1; }));
    CHECK(differs([](Guidance& o) { o.position_tolerance = 0.5; }));
    CHECK(differs([](Guidance& o) { o.velocity_tolerance = 0.1; }));
    CHECK(differs([](Guidance& o) { o.group = 5; }));
    CHECK(differs([](Guidance& o) { o.anchor_kind = Entity::Contact; }));
    CHECK(differs([](Guidance& o) { o.anchor = 5; }));
    CHECK(differs([](Guidance& o) { o.control_point.x = 0.1; }));
    CHECK(differs([](Guidance& o) { o.speed_cap = 1; }));
    CHECK(differs([](Guidance& o) { o.acceleration_cap = 1; }));
    CHECK(differs([](Guidance& o) { o.rest_velocity.x = 9; }));
    CHECK(differs([](Guidance& o) { o.fallback_brake = 1; }));
    CHECK(differs([](Guidance& o) { o.issued_tick += 1; }));
    CHECK(differs([](Guidance& o) { o.valid_until_tick += 1; }));
    CHECK(differs([](Guidance& o) { o.has_orientation = true; }));
    CHECK(differs([](Guidance& o) { o.orientation = Quat{0, 1, 0, 0}; }));
    CHECK(differs([](Guidance& o) { o.limiting_kind = Entity::Contact; }));
    CHECK(differs([](Guidance& o) { o.limiting_id = 77; }));
    CHECK(differs([](Guidance& o) { o.time_to_closest = 1; }));
    CHECK(differs([](Guidance& o) { o.closest_gap = 1; }));
    CHECK(differs([](Guidance& o) { o.time_to_violation = 1; }));

    // A repeated order does not cancel, and a dropped one is noticed.
    std::vector<Guidance> twice = orders;
    twice.push_back(orders[0]);
    twice.push_back(orders[0]);
    CHECK(hash(twice) != base);
    std::vector<Guidance> fewer(orders.begin(), orders.end() - 1);
    CHECK(hash(fewer) != base);

    // Negative zero is zero.
    std::vector<Guidance> signed_zero = orders;
    signed_zero[4].target_position = {-0.0, 0.0, -0.0};
    std::vector<Guidance> plain_zero = orders;
    plain_zero[4].target_position = {};
    CHECK(hash(signed_zero) == hash(plain_zero));
}

// --- tally ----------------------------------------------------------------------------------

namespace {

Guidance order_with(Id id, OrderKind kind, Status status) {
    Guidance order;
    order.id = id;
    order.kind = kind;
    order.status = status;
    return order;
}

}  // namespace

TEST_CASE("diagnostics: tally counts statuses among guided agents", "[diagnostics]") {
    Result result;
    result.side_evictions = 3;  // owned by other steps: must survive
    result.candidates_evaluated = 11;
    result.pair_checks = 13;
    result.guided = 99;  // stale values are overwritten, not added to

    SECTION("all valid is Ok") {
        const std::array<Guidance, 3> orders{order_with(1, OrderKind::Velocity, Status::Valid),
                                             order_with(2, OrderKind::Coast, Status::Valid),
                                             order_with(3, OrderKind::Hold, Status::Valid)};
        detail::tally(orders, result);
        CHECK(result.status == TickStatus::Ok);
        CHECK(result.committed);
        CHECK(result.guided == 3);
        CHECK(result.worst == Status::Valid);
        CHECK(result.waiting + result.limited + result.without_target + result.blocked +
                  result.conflicts == 0);
    }
    SECTION("each status is counted once, the worst is reported") {
        const std::array<Guidance, 9> orders{
            order_with(1, OrderKind::Velocity, Status::Valid),
            order_with(2, OrderKind::Velocity, Status::Waiting),
            order_with(3, OrderKind::Velocity, Status::Waiting),
            order_with(4, OrderKind::Velocity, Status::LimitedAuthority),
            order_with(5, OrderKind::Coast, Status::StaleTarget),
            order_with(6, OrderKind::Coast, Status::MissingTarget),
            order_with(7, OrderKind::Stop, Status::Blocked),
            order_with(8, OrderKind::Velocity, Status::UnavoidableConflict),
            order_with(9, OrderKind::None, Status::NoControl)};
        detail::tally(orders, result);
        CHECK(result.status == TickStatus::Degraded);
        CHECK(result.committed);
        CHECK(result.guided == 8);
        CHECK(result.waiting == 2);
        CHECK(result.limited == 1);
        CHECK(result.without_target == 2);
        CHECK(result.blocked == 1);
        CHECK(result.conflicts == 1);
        CHECK(result.worst == Status::UnavoidableConflict);
    }
    SECTION("a body nobody flies does not degrade the tick") {
        const std::array<Guidance, 2> orders{order_with(1, OrderKind::Velocity, Status::Valid),
                                             order_with(2, OrderKind::None, Status::NoControl)};
        detail::tally(orders, result);
        CHECK(result.status == TickStatus::Ok);
        CHECK(result.guided == 1);
        CHECK(result.worst == Status::NoControl);
    }
    SECTION("no agents at all") {
        detail::tally({}, result);
        CHECK(result.status == TickStatus::Ok);
        CHECK(result.guided == 0);
        CHECK(result.worst == Status::Valid);
    }
    CHECK(result.side_evictions == 3);
    CHECK(result.candidates_evaluated == 11);
    CHECK(result.pair_checks == 13);
}

// --- group reports ----------------------------------------------------------------------------

namespace {

// A hand-built tick: what resolve, membership, preferred and orders would have left behind.
struct Scene {
    Config config{};
    std::vector<Agent> agents_in;
    std::vector<Group> groups_in;
    std::vector<Contact> contacts_in;
    std::vector<detail::AgentView> agents;
    std::vector<detail::GroupView> groups;
    std::vector<detail::ContactView> contacts;
    std::vector<AgentMemory> memory;
    std::vector<detail::Preference> preferences;
    std::vector<Guidance> orders;
    std::vector<GroupMemory> group_memory;
    std::vector<GroupReport> reports;
    detail::World world{};

    void add_group(Id id) {
        Group group;
        group.id = id;
        groups_in.push_back(group);
        GroupMemory latch;
        latch.id = id;
        group_memory.push_back(latch);
    }
    void add_contact(Id id) {
        Contact contact;
        contact.id = id;
        contacts_in.push_back(contact);
    }
    // Agents must be added in ascending id. `group` is an index into the groups, or npos.
    void add_agent(Id id, std::uint32_t group, Vec3 position, Vec3 target, double leg) {
        Agent agent;
        agent.id = id;
        agent.group = group == detail::npos ? no_id : groups_in[group].id;
        agent.position = position;
        agents_in.push_back(agent);

        detail::AgentView view;
        view.group = group;
        view.guided = true;
        view.body = true;
        view.position = position;
        view.point = position;
        view.target.status = Status::Valid;
        view.target.has_goal = true;
        view.target.position = target;
        agents.push_back(view);

        AgentMemory m;
        m.id = id;
        m.group = agent.group;
        m.guided = true;
        m.leg_length = leg;
        memory.push_back(m);

        detail::Preference preference;
        preference.distance = length(target - position);
        preferences.push_back(preference);

        Guidance order;
        order.id = id;
        order.kind = OrderKind::Velocity;
        order.status = Status::Valid;
        orders.push_back(order);
    }
    // Call once everything is added (pointers into the vectors are taken here).
    void bind(Tick tick) {
        groups.resize(groups_in.size());
        for (std::size_t g = 0; g < groups_in.size(); ++g) {
            groups[g].in = &groups_in[g];
            groups[g].target_status = Status::Valid;
            Vec3 sum{};
            std::uint32_t count = 0;
            for (std::size_t i = 0; i < agents.size(); ++i) {
                if (agents[i].group == g && agents[i].body) {
                    sum = sum + agents[i].position;
                    ++count;
                }
            }
            groups[g].members = count;
            groups[g].centroid = count > 0 ? sum * (1.0 / count) : Vec3{};
        }
        contacts.resize(contacts_in.size());
        for (std::size_t c = 0; c < contacts_in.size(); ++c) contacts[c].in = &contacts_in[c];
        for (std::size_t i = 0; i < agents.size(); ++i) agents[i].in = &agents_in[i];
        reports.assign(groups.size(), GroupReport{});
        world.config = &config;
        world.tick = tick;
        world.dt = dt;
        world.agents = agents;
        world.groups = groups;
        world.contacts = contacts;
        world.memory = memory;
    }
    void fill() {
        detail::fill_group_reports(world, preferences, orders, group_memory, reports);
    }
};

}  // namespace

TEST_CASE("diagnostics: group report counts, progress and spread", "[diagnostics]") {
    Scene scene;
    scene.add_group(10);
    scene.add_group(20);
    scene.add_group(30);  // empty
    // Group 10: four members on a line, 100 m legs, at 100, 60, 20 and 0 m to go.
    scene.add_agent(1, 0, {0, 0, 0}, {0, 100, 0}, 100);
    scene.add_agent(2, 0, {12, 40, 0}, {12, 100, 0}, 100);
    scene.add_agent(3, 1, {500, 0, 0}, {500, 10, 0}, 40);
    scene.add_agent(4, 0, {24, 80, 0}, {24, 100, 0}, 100);
    scene.add_agent(5, 0, {36, 100, 0}, {36, 100, 0}, 100);
    scene.add_agent(6, detail::npos, {900, 0, 0}, {900, 50, 0}, 50);  // ungrouped
    scene.add_agent(7, 0, {48, 0, 0}, {48, 100, 0}, 0);               // uncontrolled member

    scene.orders[1].status = Status::Waiting;
    scene.orders[3].status = Status::UnavoidableConflict;
    scene.memory[4].arrived = true;
    scene.memory[0].waypoint_index = 2;
    scene.memory[1].waypoint_index = 1;
    scene.memory[3].waypoint_index = 3;
    scene.memory[4].waypoint_index = 3;
    scene.memory[6].waypoint_index = 0;  // not guided: does not hold the group back
    scene.agents[6].guided = false;
    scene.orders[6] = order_with(7, OrderKind::None, Status::NoControl);
    scene.bind(50);
    scene.groups[1].target_status = Status::StaleTarget;
    scene.groups[2].target_status = Status::MissingTarget;

    const std::vector<AgentMemory> memory_before = scene.memory;
    const std::vector<Guidance> orders_before = scene.orders;
    scene.fill();

    const GroupReport& a = scene.reports[0];
    CHECK(a.id == 10);
    CHECK(a.members == 5);
    CHECK(a.guided == 4);
    CHECK(a.arrived == 1);
    CHECK(a.waiting == 1);
    CHECK(a.blocked == 0);
    CHECK(a.conflicts == 1);
    CHECK_FALSE(a.ready);
    CHECK_FALSE(a.target_missing);
    CHECK_FALSE(a.target_stale);
    CHECK_FALSE(a.corridor_blocked);
    CHECK_FALSE(a.needs_new_route);
    CHECK(a.blocking_kind == Entity::None);
    CHECK(a.blocking_id == no_id);
    CHECK(a.remaining == Approx((100.0 + 60.0 + 20.0 + 0.0) / 4));
    CHECK(a.progress == Approx(1.0 - 180.0 / 400.0));
    CHECK(a.waypoint_index == 1);
    CHECK(a.unmatched == 0);
    // Centroid of the five bodies is (24, 44, 0); the farthest is agent 5 at (36, 100, 0).
    CHECK(a.spread == Approx(std::sqrt(12.0 * 12.0 + 56.0 * 56.0)));

    const GroupReport& b = scene.reports[1];
    CHECK(b.id == 20);
    CHECK(b.members == 1);
    CHECK(b.guided == 1);
    CHECK(b.target_stale);
    CHECK(b.remaining == Approx(10.0));
    CHECK(b.progress == Approx(0.75));
    CHECK(b.spread == 0.0);

    const GroupReport& c = scene.reports[2];
    CHECK(c.id == 30);
    CHECK(c.members == 0);
    CHECK(c.guided == 0);
    CHECK_FALSE(c.ready);  // no guided member: never ready
    CHECK(c.target_missing);
    CHECK(c.progress == 0.0);
    CHECK(c.remaining == 0.0);
    CHECK(c.spread == 0.0);
    CHECK(c.waypoint_index == 0);

    // Reports never feed back: agent memory and orders are untouched, and of GroupMemory
    // only the report latches may move.
    CHECK(std::equal(scene.memory.begin(), scene.memory.end(), memory_before.begin()));
    CHECK(hash(scene.orders) == hash(orders_before));
    CHECK(scene.group_memory[0].id == 10);
    CHECK(scene.group_memory[0].revision == 0);
}

TEST_CASE("diagnostics: a group is ready when every guided member has arrived",
          "[diagnostics]") {
    Scene scene;
    scene.add_group(10);
    scene.add_agent(1, 0, {0, 0, 0}, {0, 0, 0}, 100);
    scene.add_agent(2, 0, {12, 0, 0}, {12, 0, 0}, 100);
    scene.add_agent(3, 0, {24, 0, 0}, {24, 0, 0}, 100);  // excluded: no order
    scene.orders[2] = order_with(3, OrderKind::None, Status::NoControl);
    scene.agents[2].guided = false;
    scene.agents[2].body = false;
    scene.memory[0].arrived = true;
    scene.bind(10);

    scene.fill();
    CHECK_FALSE(scene.reports[0].ready);
    CHECK_FALSE(scene.group_memory[0].ready);
    CHECK(scene.reports[0].progress == Approx(1.0));

    scene.memory[1].arrived = true;
    scene.fill();
    CHECK(scene.reports[0].ready);
    CHECK(scene.group_memory[0].ready);  // "as reported"
    CHECK(scene.reports[0].arrived == 2);
    CHECK(scene.reports[0].members == 3);
    // The excluded member has no geometry: spread is over the two bodies.
    CHECK(scene.reports[0].spread == Approx(6.0));

    scene.memory[1].arrived = false;
    scene.fill();
    CHECK_FALSE(scene.reports[0].ready);
    CHECK_FALSE(scene.group_memory[0].ready);
}

TEST_CASE("diagnostics: corridor_blocked, and needs_new_route after a long block",
          "[diagnostics]") {
    Scene scene;
    scene.add_group(10);
    scene.add_group(20);
    scene.add_contact(900);
    scene.add_agent(1, 0, {0, 0, 0}, {0, 100, 0}, 100);
    scene.add_agent(2, 0, {12, 0, 0}, {12, 100, 0}, 100);
    scene.add_agent(3, 1, {500, 0, 0}, {500, 100, 0}, 100);
    scene.bind(1000);

    scene.fill();
    CHECK_FALSE(scene.reports[0].corridor_blocked);
    CHECK_FALSE(scene.group_memory[0].has_blocked);

    // Agent 2 becomes Blocked at tick 1000, limited by agent 1.
    scene.orders[1].status = Status::Blocked;
    scene.orders[1].limiting_kind = Entity::Agent;
    scene.orders[1].limiting_id = 1;
    scene.memory[1].stall_stage = 4;
    scene.world.memory = scene.memory;
    scene.fill();
    CHECK(scene.reports[0].blocked == 1);
    CHECK(scene.reports[0].corridor_blocked);
    CHECK_FALSE(scene.reports[0].needs_new_route);
    CHECK(scene.reports[0].blocking_kind == Entity::Agent);
    CHECK(scene.reports[0].blocking_id == 1);
    CHECK(scene.group_memory[0].has_blocked);
    CHECK(scene.group_memory[0].blocked_since == 1000);
    // The other group is not affected.
    CHECK_FALSE(scene.reports[1].corridor_blocked);
    CHECK_FALSE(scene.group_memory[1].has_blocked);

    // Still blocked just short of blocked_after (15 s = 300 ticks): the run keeps its start.
    scene.world.tick = 1299;
    scene.fill();
    CHECK(scene.group_memory[0].blocked_since == 1000);
    CHECK_FALSE(scene.reports[0].needs_new_route);

    scene.world.tick = 1300;
    scene.fill();
    CHECK(scene.reports[0].needs_new_route);
    CHECK(scene.group_memory[0].needs_new_route);
    CHECK(scene.reports[0].blocking_id == 1);

    // Progress resumes: the ladder resets, the status clears, and so do the flags.
    scene.orders[1].status = Status::Valid;
    scene.memory[1].stall_stage = 0;
    scene.world.memory = scene.memory;
    scene.world.tick = 1301;
    scene.fill();
    CHECK_FALSE(scene.reports[0].corridor_blocked);
    CHECK_FALSE(scene.reports[0].needs_new_route);
    CHECK_FALSE(scene.group_memory[0].needs_new_route);
    CHECK_FALSE(scene.group_memory[0].has_blocked);
    CHECK(scene.reports[0].blocking_kind == Entity::None);
    CHECK(scene.reports[0].blocking_id == no_id);

    // A new block starts a new run.
    scene.orders[0].status = Status::Blocked;
    scene.world.tick = 1400;
    scene.fill();
    CHECK(scene.group_memory[0].blocked_since == 1400);
    CHECK_FALSE(scene.reports[0].needs_new_route);
}

TEST_CASE("diagnostics: a conflict does not hide a member that is blocked", "[diagnostics]") {
    Scene scene;
    scene.add_group(10);
    scene.add_agent(1, 0, {0, 0, 0}, {0, 100, 0}, 100);
    scene.orders[0].status = Status::UnavoidableConflict;  // outranks Blocked in the order
    scene.memory[0].stall_stage = 4;
    scene.memory[0].limiter_kind = Entity::Contact;
    scene.memory[0].limiter_id = 55;
    scene.bind(5);
    scene.fill();
    CHECK(scene.reports[0].blocked == 0);  // counted by status
    CHECK(scene.reports[0].conflicts == 1);
    CHECK(scene.reports[0].corridor_blocked);
    CHECK(scene.reports[0].blocking_kind == Entity::Contact);
    CHECK(scene.reports[0].blocking_id == 55);
}

TEST_CASE("diagnostics: needs_new_route from a preference, latched until progress resumes",
          "[diagnostics]") {
    Scene scene;
    scene.add_group(10);
    scene.add_contact(900);
    scene.add_contact(901);
    scene.add_agent(1, 0, {0, 0, 0}, {0, 100, 0}, 100);
    scene.add_agent(2, 0, {12, 0, 0}, {12, 100, 0}, 100);
    scene.add_agent(3, 0, {24, 0, 0}, {24, 100, 0}, 100);
    scene.bind(200);

    // Agents 2 and 3 cannot be routed; 2 has the lower id, so its obstacle is named.
    scene.preferences[1].route_blocked = true;
    scene.preferences[1].route_blocker = {Entity::Contact, 1};
    scene.preferences[2].goal_inside_keep_out = true;
    scene.preferences[2].route_blocker = {Entity::Contact, 0};
    scene.memory[1].stall_stage = 1;
    scene.world.memory = scene.memory;
    scene.fill();
    CHECK(scene.reports[0].needs_new_route);
    CHECK_FALSE(scene.reports[0].corridor_blocked);
    CHECK(scene.reports[0].blocking_kind == Entity::Contact);
    CHECK(scene.reports[0].blocking_id == 901);
    CHECK(scene.group_memory[0].needs_new_route);

    // The flags flicker off while a member is still stalled: the report stays latched.
    scene.preferences[1].route_blocked = false;
    scene.preferences[2].goal_inside_keep_out = false;
    scene.world.tick = 201;
    scene.fill();
    CHECK(scene.reports[0].needs_new_route);
    CHECK(scene.group_memory[0].needs_new_route);

    // Progress resumes (nobody on the stall ladder): released.
    scene.memory[1].stall_stage = 0;
    scene.world.memory = scene.memory;
    scene.world.tick = 202;
    scene.fill();
    CHECK_FALSE(scene.reports[0].needs_new_route);
    CHECK_FALSE(scene.group_memory[0].needs_new_route);

    // Without the latch a stalled member alone does not raise it.
    scene.memory[1].stall_stage = 2;
    scene.world.memory = scene.memory;
    scene.world.tick = 203;
    scene.fill();
    CHECK_FALSE(scene.reports[0].needs_new_route);

    // An only-goal-inside flag with a single member names that member's obstacle.
    scene.preferences[2].goal_inside_keep_out = true;
    scene.fill();
    CHECK(scene.reports[0].needs_new_route);
    CHECK(scene.reports[0].blocking_id == 900);

    // A member that has arrived asks for nothing, whatever its preference says.
    scene.memory[1].stall_stage = 0;
    scene.memory[2].arrived = true;
    scene.world.memory = scene.memory;
    scene.world.tick = 204;
    scene.fill();
    CHECK_FALSE(scene.reports[0].needs_new_route);
    scene.memory[2].arrived = false;
    scene.preferences[2].goal_inside_keep_out = false;

    // A goal inside a detour radius that can be held: no flag while the member flies in,
    // the flag once it has stalled.
    scene.preferences[2].goal_near_obstacle = true;
    scene.world.memory = scene.memory;
    scene.world.tick = 205;
    scene.fill();
    CHECK_FALSE(scene.reports[0].needs_new_route);
    scene.memory[2].stall_stage = 1;
    scene.world.memory = scene.memory;
    scene.world.tick = 206;
    scene.fill();
    CHECK(scene.reports[0].needs_new_route);
    CHECK(scene.reports[0].blocking_id == 900);

    // Never together with ready.
    scene.memory[0].arrived = scene.memory[1].arrived = scene.memory[2].arrived = true;
    scene.world.memory = scene.memory;
    scene.world.tick = 207;
    scene.fill();
    CHECK(scene.reports[0].ready);
    CHECK_FALSE(scene.reports[0].needs_new_route);
    CHECK_FALSE(scene.group_memory[0].needs_new_route);
}

TEST_CASE("diagnostics: group reports do not depend on which other groups exist",
          "[diagnostics]") {
    // The same group reported alone and next to another one: bit-identical numbers.
    const auto build = [](bool with_other) {
        Scene scene;
        scene.add_group(10);
        if (with_other) scene.add_group(20);
        scene.add_agent(1, 0, {0.1, 0.2, 0.3}, {0.1, 99.7, 0.3}, 123.4);
        if (with_other) scene.add_agent(2, 1, {70, 3, 1}, {70, 55, 1}, 60);
        scene.add_agent(3, 0, {12.3, 4.5, 0.7}, {12.3, 88.1, 0.7}, 101.9);
        scene.add_agent(4, 0, {-7.7, 9.1, 2.2}, {-7.7, 91.3, 2.2}, 97.3);
        scene.bind(77);
        scene.fill();
        return scene.reports[0];
    };
    const GroupReport alone = build(false);
    const GroupReport crowded = build(true);
    CHECK(alone.members == crowded.members);
    CHECK(alone.progress == crowded.progress);
    CHECK(alone.remaining == crowded.remaining);
    CHECK(alone.spread == crowded.spread);
}

// --- debug records ----------------------------------------------------------------------------

TEST_CASE("diagnostics: the debug record repeats what was decided", "[diagnostics]") {
    Scene scene;
    scene.add_group(10);
    scene.add_contact(900);
    scene.add_agent(1, 0, {0, 0, 0}, {0, 100, 0}, 100);
    scene.add_agent(2, 0, {12, 0, 0}, {12, 100, 0}, 120);
    scene.agents[1].velocity = {0.0, 5.0, 0.0};
    scene.agents[1].planning.acceleration = 1.8;
    scene.agents[1].planning.scale = 1.0;
    scene.bind(321);

    detail::Preference preference;
    preference.velocity = {1.0, 9.0, 0.0};
    preference.feedforward = {0.0, -0.5, 0.0};
    preference.response_time = 2.0;
    preference.cruise = 13.3;
    preference.distance = 100.0;
    preference.goal_velocity = {0.0, 9.5, 0.0};
    preference.cohesion = {0.1, 0, 0};
    preference.alignment = {0, 0.2, 0};
    preference.separation = {0, 0, 0.3};
    preference.sidestep = {0.4, 0, 0};
    preference.traits.speed_factor = 0.97;
    preference.traits.response_factor = 1.1;
    preference.traits.spacing_factor = 0.9;
    preference.traits.lane_offset = {1, 0, 2};

    detail::Decision decision;
    decision.chosen.index = detail::candidate::tangent;
    decision.chosen.acceleration = {0.5, 1.0, 0.0};
    decision.chosen.intent_velocity = {2.0, 8.0, 0.0};
    decision.evaluation.tier = detail::tier::clear;
    decision.evaluation.cost = 0.42;
    decision.evaluation.wrong_side = true;
    decision.evaluation.limiter = {Entity::Agent, 0};
    decision.evaluation.closest_time = 3.5;
    decision.evaluation.closest_gap = 4.25;
    decision.evaluation.required_gap = 1.5;
    decision.preferred.tier = detail::tier::correct_later;
    decision.preferred.failed = Check::Intent;
    decision.preferred.limiter = {Entity::Contact, 0};
    decision.preferred.closest_time = 2.5;
    decision.preferred.closest_gap = 0.75;
    decision.preferred.required_gap = 1.25;
    decision.generated = 30;
    decision.evaluated = 4;
    decision.rejected_invariant = 1;
    decision.rejected_clean_stop = 2;
    decision.rejected_intent = 3;

    Guidance order = scene.orders[1];
    order.kind = OrderKind::Velocity;
    order.status = Status::Valid;
    order.reason = Reason::AvoidObstacle;
    order.phase = Phase::Avoid;
    order.acceleration = decision.chosen.acceleration;

    AgentMemory previous = scene.memory[1];
    AgentMemory memory = previous;
    memory.authority_scale = 0.8;
    memory.tracking_error = 0.05;
    memory.waypoint_index = 2;
    memory.detour_obstacle = 900;
    memory.detour_normal = {0, 0, 1};
    memory.stall_stage = 2;
    memory.progress_tick = 221;  // 100 ticks = 5 s ago
    memory.side_count = 2;
    memory.sides[0] = {Entity::Agent, 1, {1, 0, 0}, 320, false};
    memory.sides[1] = {Entity::Contact, 900, {0, 0, -1}, 321, false};

    const detail::World world_before = scene.world;
    const AgentDebug debug =
        detail::make_debug(scene.world, 1, preference, decision, order, previous, memory);

    CHECK(debug.id == 2);
    CHECK(debug.group == 10);
    CHECK(debug.tick == 321);
    CHECK(debug.phase == Phase::Avoid);
    CHECK(debug.status == Status::Valid);
    CHECK(debug.reason == Reason::AvoidObstacle);
    CHECK(debug.order == OrderKind::Velocity);

    CHECK(debug.goal_velocity == preference.goal_velocity);
    CHECK(debug.cohesion == preference.cohesion);
    CHECK(debug.alignment == preference.alignment);
    CHECK(debug.separation == preference.separation);
    CHECK(debug.sidestep == preference.sidestep);
    CHECK(debug.preferred_velocity == preference.velocity);
    CHECK(debug.cruise_speed == 13.3);
    CHECK(debug.distance_to_slot == 100.0);
    CHECK(debug.leg_length == 120.0);

    CHECK(debug.selected_acceleration == decision.chosen.acceleration);
    CHECK(debug.selected_velocity == decision.chosen.intent_velocity);
    CHECK(debug.candidate_index == detail::candidate::tangent);
    CHECK(debug.tier == detail::tier::clear);
    CHECK(debug.wrong_side);
    CHECK(debug.candidates_generated == 30);
    CHECK(debug.candidates_evaluated == 4);
    CHECK(debug.rejected_invariant == 1);
    CHECK(debug.rejected_clean_stop == 2);
    CHECK(debug.rejected_intent == 3);
    CHECK(debug.cost == 0.42);
    // feedforward + (v_pref - v) / response = (0, -0.5, 0) + (1, 4, 0) / 2 = (0.5, 1.5, 0)
    CHECK(debug.requested_acceleration == Approx(std::sqrt(0.25 + 2.25)));
    CHECK(is_finite(debug.attainable_acceleration));
    CHECK(debug.authority_scale == 0.8);
    CHECK(debug.tracking_error == 0.05);

    // The preferred manoeuvre failed on contact 900: that is the limiter.
    CHECK(debug.limiter_kind == Entity::Contact);
    CHECK(debug.limiter_id == 900);
    CHECK(debug.limiter_check == Check::Intent);
    CHECK(debug.preferred_closest_time == 2.5);
    CHECK(debug.preferred_closest_gap == 0.75);
    CHECK(debug.selected_closest_time == 3.5);
    CHECK(debug.selected_closest_gap == 4.25);
    CHECK(debug.required_gap == 1.25);

    CHECK(debug.pass_kind == Entity::Contact);
    CHECK(debug.pass_other == 900);
    CHECK(debug.pass_side == Vec3{0, 0, -1});
    CHECK(debug.detour_obstacle == 900);
    CHECK(debug.detour_normal == Vec3{0, 0, 1});
    CHECK(debug.waypoint_index == 2);
    CHECK(debug.stall_stage == 2);
    CHECK(debug.stalled_for == Approx(5.0));

    CHECK(debug.speed_factor == 0.97);
    CHECK(debug.response_factor == 1.1);
    CHECK(debug.spacing_factor == 0.9);
    CHECK(debug.lane_offset == Vec3{1, 0, 2});

    // previous -> memory: sides and the detour latch changed, nothing else listed.
    CHECK(debug.changed == (changed::passing_side | changed::detour));

    // Making a record changes nothing it was made from.
    CHECK(scene.world.tick == world_before.tick);
    CHECK(scene.memory[1] == previous);
    CHECK(scene.agents[1].velocity == Vec3{0.0, 5.0, 0.0});
}

TEST_CASE("diagnostics: the limiter of a clear preferred manoeuvre is the chosen one's",
          "[diagnostics]") {
    Scene scene;
    scene.add_group(10);
    scene.add_agent(1, 0, {0, 0, 0}, {0, 100, 0}, 100);
    scene.add_agent(2, 0, {12, 0, 0}, {12, 100, 0}, 100);
    scene.bind(5);

    detail::Preference preference;
    detail::Decision decision;
    decision.chosen.index = detail::candidate::preferred;
    decision.evaluation.tier = detail::tier::clear;
    decision.evaluation.limiter = {Entity::Agent, 1};
    decision.evaluation.required_gap = 1.5;
    decision.preferred = decision.evaluation;

    const AgentDebug debug = detail::make_debug(scene.world, 0, preference, decision,
                                                scene.orders[0], scene.memory[0],
                                                scene.memory[0]);
    CHECK(debug.limiter_kind == Entity::Agent);
    CHECK(debug.limiter_id == 2);
    CHECK(debug.limiter_check == Check::None);
    CHECK(debug.required_gap == 1.5);
    CHECK(debug.pass_kind == Entity::None);  // nothing latched against it
    CHECK(debug.pass_other == no_id);
    CHECK(debug.stalled_for == 0.0);
    CHECK(debug.changed == 0u);

    // Nothing near at all.
    detail::Decision open;
    const AgentDebug free_flight = detail::make_debug(scene.world, 0, preference, open,
                                                      scene.orders[0], scene.memory[0],
                                                      scene.memory[0]);
    CHECK(free_flight.limiter_kind == Entity::None);
    CHECK(free_flight.limiter_id == no_id);
    CHECK(free_flight.selected_closest_gap == infinity);
    CHECK(free_flight.requested_acceleration == 0.0);
}

TEST_CASE("diagnostics: every changed bit is raised by its own field", "[diagnostics]") {
    Scene scene;
    scene.add_group(10);
    scene.add_agent(1, 0, {0, 0, 0}, {0, 100, 0}, 100);
    scene.bind(5);
    const detail::Preference preference;
    const detail::Decision decision;
    const AgentMemory previous = scene.memory[0];

    const auto bits = [&](auto&& change) {
        AgentMemory memory = previous;
        change(memory);
        return detail::make_debug(scene.world, 0, preference, decision, scene.orders[0],
                                  previous, memory).changed;
    };
    CHECK(bits([](AgentMemory&) {}) == 0u);
    CHECK(bits([](AgentMemory& m) { m.order = OrderKind::Hold; }) == changed::order_kind);
    CHECK(bits([](AgentMemory& m) { m.candidate_index = 4; }) == changed::candidate);
    CHECK(bits([](AgentMemory& m) { m.limiter_kind = Entity::Agent; }) == changed::limiter);
    CHECK(bits([](AgentMemory& m) { m.limiter_id = 4; }) == changed::limiter);
    CHECK(bits([](AgentMemory& m) {
              m.side_count = 1;
              m.sides[0] = {Entity::Agent, 4, {1, 0, 0}, 5, false};
          }) == changed::passing_side);
    CHECK(bits([](AgentMemory& m) { m.detour_obstacle = 900; }) == changed::detour);
    CHECK(bits([](AgentMemory& m) { m.detour_normal = {0, 1, 0}; }) == changed::detour);
    CHECK(bits([](AgentMemory& m) { m.phase = Phase::Hold; }) == changed::phase);
    CHECK(bits([](AgentMemory& m) { m.status = Status::Waiting; }) == changed::status);
    CHECK(bits([](AgentMemory& m) { m.group = 20; }) == changed::group);
    CHECK(bits([](AgentMemory& m) { m.rest_velocity = {0, 1, 0}; }) == changed::rest_velocity);
    // Fields that are not in the list raise nothing.
    CHECK(bits([](AgentMemory& m) { m.leg_length = 7; m.tracking_error = 1; }) == 0u);

    // A side that is merely still needed is not a change; a flipped one is.
    AgentMemory with_side = previous;
    with_side.side_count = 1;
    with_side.sides[0] = {Entity::Agent, 4, {1, 0, 0}, 5, false};
    AgentMemory later = with_side;
    later.sides[0].last_needed = 6;
    CHECK(detail::make_debug(scene.world, 0, preference, decision, scene.orders[0], with_side,
                             later).changed == 0u);
    later.sides[0].side = {-1, 0, 0};
    later.sides[0].flipped = true;
    CHECK(detail::make_debug(scene.world, 0, preference, decision, scene.orders[0], with_side,
                             later).changed == changed::passing_side);
}
