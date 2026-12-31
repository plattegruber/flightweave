// The arrival estimate of assign() (travel.h): its geometry and its arithmetic against the standard
// library and against integration, and the whole of it against flights of step().
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "arrival.h"
#include "flight_mini.h"
#include "flightweave/flightweave.h"
#include "socket.h"
#include "travel.h"

using namespace flightweave;
using Catch::Approx;
namespace d = flightweave::detail;

namespace {

constexpr double dt = 0.05;

Agent drone() {
    Agent agent;
    agent.id = 1;
    agent.proxy.radius = 3.3;
    agent.control_point = {0, 0, 1.67};
    agent.ability.max_speed = 14;
    agent.ability.max_acceleration = 2;
    agent.ability.max_braking = 2;
    agent.ability.turn_rate = 0.3;
    agent.ability.turn_acceleration = 0.5;
    return agent;
}

// B01: a ball of 10 m with a socket on its rim. Body +z points at the owner.
Contact ball() {
    Contact contact;
    contact.id = 9;
    contact.proxy.radius = 10;
    contact.velocity = {3, 0, 0};
    return contact;
}

Socket rim() {
    Socket socket;
    socket.id = 1;
    socket.owner = 9;
    socket.position = {10, 0, 0};
    socket.axis = {1, 0, 0};
    const double half = std::sqrt(0.5);
    socket.orientation = {half, 0, -half, 0};
    return socket;
}

double arrival(const Agent& agent, const Socket& socket, const Contact& owner,
               const DockMemory* memory = nullptr) {
    return d::arrival_alone(agent, socket, owner, owner.proxy.radius, memory, Config{}, 4.0, dt);
}

Vec3 staging_of(const Agent& agent, const Socket& socket, double full_radius) {
    const d::SocketShape shape = d::shape_of_socket(socket);
    const Vec3 seat = d::seat_origin(shape, agent.control_point);
    const double distance = full_radius + agent.proxy.radius + Config{}.docking.staging_gap;
    return seat + socket.axis * d::depth_at_distance(shape, seat, distance);
}

}  // namespace

TEST_CASE("travel: the way round a ball", "[travel]") {
    std::mt19937_64 random(11);
    std::uniform_real_distribution<double> unit(-1, 1);
    std::size_t bent = 0;
    for (int k = 0; k < 20000; ++k) {
        const Vec3 center{5 * unit(random), 5 * unit(random), 5 * unit(random)};
        const Vec3 from{60 * unit(random), 60 * unit(random), 60 * unit(random)};
        const Vec3 to{60 * unit(random), 60 * unit(random), 60 * unit(random)};
        const Vec3 a = from - center;
        const Vec3 b = to - center;
        const double r = std::min({20.0 * (unit(random) + 1), length(a), length(b)});
        const double got = d::way_round(from, to, center, r);
        const double straight = length(to - from);
        // The standard library's angles.
        const double along = -dot(a, to - from) / straight;
        double expected = straight;
        if (along > 0 && along < straight &&
            length_squared(a) - along * along < r * r) {
            const double angle = std::atan2(length(cross(a, b)), dot(a, b)) -
                                 std::acos(std::min(1.0, r / length(a))) -
                                 std::acos(std::min(1.0, r / length(b)));
            expected = std::sqrt(std::max(0.0, length_squared(a) - r * r)) +
                       std::sqrt(std::max(0.0, length_squared(b) - r * r)) + r * angle;
            ++bent;
        }
        REQUIRE(got == Approx(expected).margin(1e-6));
        REQUIRE(got >= straight - 1e-9);
        REQUIRE(d::way_round(to, from, center, r) == Approx(got).margin(1e-6));
    }
    CHECK(bent > 2000);
    // Dead opposite, from inside, and nowhere at all.
    CHECK(d::way_round({20, 0, 0}, {-20, 0, 0}, {}, 10) ==
          Approx(2 * std::sqrt(300.0) + 10 * (std::acos(-1.0) - 2 * std::acos(0.5))));
    CHECK(d::way_round({5, 0, 0}, {30, 0, 0}, {}, 10) == Approx(25));
    CHECK(d::way_round({5, 0, 0}, {5, 0, 0}, {}, 10) == 0);
    CHECK(d::way_round({0, 0, 0}, {30, 0, 0}, {}, 10) == Approx(30));
}

TEST_CASE("travel: the logarithm", "[travel]") {
    for (double x = 1e-6; x < 1e6; x *= 1.01) {
        REQUIRE(d::natural_log(x) == Approx(std::log(x)).margin(1e-10));
    }
    CHECK(d::natural_log(1) == 0);
    CHECK(d::natural_log(0) == Approx(std::log(1e-6)));
}

TEST_CASE("travel: the time of a transit is that of the profile it describes", "[travel]") {
    // Ramp at a, never faster than cruise or than the arrival curve, stepped at 0.1 ms. The cost
    // of the smoothing (ramp_time) is a figure of its own and left out here.
    for (const double cruise : {2.0, 4.0, 14.0}) {
        for (const double distance : {1.0, 5.0, 20.0, 80.0, 200.0}) {
            for (const double start : {0.0, 1.5}) {
                d::TransitLimits limits;
                limits.acceleration = 1.7;
                limits.brake = 1.2;
                limits.cruise = cruise;
                limits.response_time = 1.0;
                limits.ramp_time = 1e-9;
                double left = distance;
                double speed = start;
                double seconds = 0;
                constexpr double h = 1e-4;
                while (seconds < 1000) {
                    const double curve = d::arrival_speed(left, limits.brake,
                                                          limits.response_time);
                    speed = std::min({speed + limits.acceleration * h, cruise, curve});
                    left -= speed * h;
                    seconds += h;
                    if (curve <= limits.end_speed) break;
                }
                if (start > d::arrival_speed(distance, limits.brake, limits.response_time)) {
                    continue;  // too fast for the curve: the stepped profile would jump onto it
                }
                INFO("cruise " << cruise << " distance " << distance << " start " << start);
                const double got = d::transit_time(distance, start, 0, limits);
                CHECK(got == Approx(seconds).margin(0.15).epsilon(0.01));
            }
        }
    }
    CHECK(d::transit_time(10, 0, 0, {}) == infinity);
}

TEST_CASE("travel: the time of a transit has no jumps", "[travel]") {
    // A jump would make a match flicker. In steps of 0.1 mm and 0.1 mm/s; the steepest place, where
    // an agent that is too fast can only just stop on the spot, is 60 ms per mm/s.
    d::TransitLimits limits;
    limits.acceleration = 1.7;
    limits.brake = 1.2;
    limits.cruise = 4;
    limits.response_time = 1.0;
    std::mt19937_64 random(4);
    std::uniform_real_distribution<double> unit(0, 1);
    double worst = 0;
    for (int k = 0; k < 200; ++k) {
        const double distance = 0.3 + 60 * unit(random);
        const double along = 12 * unit(random) - 5;
        const double across = 4 * unit(random);
        double before = d::transit_time(distance, along, across, limits);
        for (int j = 1; j <= 20000; ++j) {
            const double now = d::transit_time(distance, along + 1e-4 * j, across, limits);
            worst = std::max(worst, std::fabs(now - before));
            before = now;
        }
        before = d::transit_time(distance, along, across, limits);
        for (int j = 1; j <= 20000; ++j) {
            const double now = d::transit_time(distance + 1e-4 * j, along, across, limits);
            worst = std::max(worst, std::fabs(now - before));
            before = now;
        }
    }
    INFO("largest change " << worst << " s");
    CHECK(worst < 0.01);
}

TEST_CASE("travel: an agent in the corridor has the rest of the corridor left", "[travel]") {
    const Socket socket = rim();
    const Contact owner = ball();
    Agent agent = drone();
    agent.orientation = socket.orientation;
    DockMemory memory;
    memory.agent = 1;
    memory.socket = 1;
    memory.stage = DockStage::Inside;
    memory.approach_speed = 0.5;
    double before = infinity;
    for (double depth = 4; depth >= 0; depth -= 0.05) {
        agent.position = {11.67 + depth, 0, 0};
        const double now = arrival(agent, socket, owner, &memory);
        REQUIRE(now < before + 1e-12);
        REQUIRE(now >= socket.capture.hold_time);
        before = now;
    }
    CHECK(before == Approx(socket.capture.hold_time));
    memory.ready = true;
    CHECK(arrival(agent, socket, owner, &memory) == 0);
    memory.ready = false;
    // Half the speed is about twice the time.
    agent.position = {11.67 + 4, 0, 0};
    const double fast = arrival(agent, socket, owner, &memory);
    memory.approach_speed = 0.25;
    CHECK(arrival(agent, socket, owner, &memory) > 1.6 * fast);
    // Memory of another socket is not looked at.
    memory.socket = 2;
    memory.approach_speed = 0.5;
    CHECK(arrival(agent, socket, owner, &memory) == arrival(agent, socket, owner));
}

TEST_CASE("travel: on the way it takes as long to the socket it is sent to as to any other",
          "[travel]") {
    // The slower way in that the entry test found is known for one socket only. Weighed with it,
    // the agent was better off at another one, always.
    const Socket socket = rim();
    const Contact owner = ball();
    Agent agent = drone();
    agent.position = {40, 20, 0};
    const double before = arrival(agent, socket, owner);
    DockMemory memory;
    memory.agent = 1;
    memory.socket = 1;
    for (const DockStage stage : {DockStage::Transit, DockStage::Staged}) {
        for (const double speed : {0.0, 0.1, 0.25, 0.5}) {
            memory.stage = stage;
            memory.approach_speed = speed;
            CHECK(arrival(agent, socket, owner, &memory) == before);
        }
    }
}

TEST_CASE("travel: what step() would refuse takes for ever", "[travel]") {
    Agent agent = drone();
    agent.position = {60, 20, 0};
    const Socket socket = rim();
    const Contact owner = ball();
    REQUIRE(is_finite(arrival(agent, socket, owner)));
    DockMemory inside;
    inside.agent = 1;
    inside.socket = 1;
    inside.stage = DockStage::Inside;

    SECTION("an agent that cannot be turned") {
        agent.ability.turn_rate = 0;
        CHECK(arrival(agent, socket, owner) == infinity);
        agent.ability.turn_rate = 0.3;
        agent.ability.turn_acceleration = 0;
        CHECK(arrival(agent, socket, owner) == infinity);
    }
    SECTION("an axis into the owner") {
        Socket inward = socket;
        inward.axis = {-1, 0, 0};
        CHECK(arrival(agent, inward, owner) == infinity);
        CHECK(is_finite(arrival(agent, inward, owner, &inside)));
    }
    SECTION("a spin it cannot follow, or cannot stay with") {
        Contact spinning = owner;
        spinning.angular_velocity = {0, 0, 0.23};
        agent.ability.max_acceleration = agent.ability.max_braking = 6;
        CHECK(is_finite(arrival(agent, socket, spinning)));
        spinning.angular_velocity = {0, 0, 0.25};  // over 0.8 * 0.3
        CHECK(arrival(agent, socket, spinning) == infinity);
        CHECK(is_finite(arrival(agent, socket, spinning, &inside)));
        spinning.angular_velocity = {0, 0, 0.2};
        agent.ability.max_acceleration = agent.ability.max_braking = 0.5;
        CHECK(arrival(agent, socket, spinning) == infinity);
    }
    SECTION("a staging point inside the keep-out") {
        Socket near = socket;
        near.staging = 1;
        CHECK(arrival(agent, near, owner) == infinity);
        near.staging = 12;
        CHECK(is_finite(arrival(agent, near, owner)));
    }
}

TEST_CASE("travel: farther, slower, turned away and with less ability takes longer", "[travel]") {
    const Socket socket = rim();
    const Contact owner = ball();
    Agent agent = drone();
    agent.orientation = socket.orientation;
    agent.velocity = owner.velocity;
    double before = 0;
    for (double x = 20; x < 200; x += 5) {
        agent.position = {x, 0, 0};
        const double now = arrival(agent, socket, owner);
        REQUIRE(now > before);
        before = now;
    }
    agent.position = {18, 0, 0};
    const double turned_to = arrival(agent, socket, owner);
    agent.orientation = {0, 0, 1, 0};
    CHECK(arrival(agent, socket, owner) > turned_to + 2);
    agent.orientation = socket.orientation;
    agent.position = {80, 0, 0};
    const double strong = arrival(agent, socket, owner);
    agent.ability.max_acceleration = agent.ability.max_braking = 0.5;
    CHECK(arrival(agent, socket, owner) > strong);
    agent.ability = drone().ability;
    // Behind the owner is the way round it, not through it.
    agent.position = {-80, 0, 0};
    const double behind = arrival(agent, socket, owner);
    agent.position = {80 + 2 * 18.97, 0, 0};
    CHECK(behind > arrival(agent, socket, owner));
}

TEST_CASE("travel: nothing depends on where or how fast the whole scene moves", "[travel]") {
    const Socket socket = rim();
    Contact owner = ball();
    Agent agent = drone();
    agent.position = {-40, 50, 20};
    agent.velocity = {4, 1, 0};
    const double here = arrival(agent, socket, owner);
    const Vec3 shift{1000, -500, 250};
    const Vec3 drift{2, -3, 1};
    owner.position = owner.position + shift;
    owner.velocity = owner.velocity + drift;
    agent.position = agent.position + shift;
    agent.velocity = agent.velocity + drift;
    CHECK(arrival(agent, socket, owner) == Approx(here).epsilon(1e-9));
    // A track that is old is carried forward.
    owner.position = owner.position - owner.velocity * 0.4;
    owner.age = 0.4;
    CHECK(arrival(agent, socket, owner) == Approx(here).epsilon(1e-9));
}

TEST_CASE("travel: against flights of step() to the staging point", "[travel]") {
    // The transit, flown by release A to a slot where the staging point is, beside an owner that
    // moves and does not turn. What is left on station is subtracted.
    std::mt19937_64 random(3);
    std::uniform_real_distribution<double> unit(-1, 1);
    double worst = 0;
    double sum = 0;
    constexpr int flights = 16;
    for (int k = 0; k < flights; ++k) {
        const Contact owner = ball();
        const Socket socket = rim();
        Agent agent = drone();
        agent.orientation = socket.orientation;
        agent.position = normalized(Vec3{unit(random), unit(random), unit(random)}) *
                         (30 + 40 * (unit(random) + 1));
        agent.velocity = owner.velocity;
        if (k % 2 == 1) {
            agent.velocity = agent.velocity + Vec3{unit(random), unit(random), unit(random)} * 3;
        }
        const Vec3 station = staging_of(agent, socket, owner.proxy.radius);
        Agent there = agent;
        there.position = station;
        there.velocity = owner.velocity;
        const double estimate =
                arrival(agent, socket, owner) - arrival(there, socket, owner);

        mini::World world;
        Agent flying = agent;
        flying.control_point = {};
        flying.group = 1;
        flying.has_slot = true;
        flying.slot = station;
        world.agents.assign(1, flying);
        world.contacts.assign(1, owner);
        Group group;
        group.id = 1;
        group.style.variation = 0;
        group.style.cruise_speed = 4;
        group.frame.anchor_kind = Entity::Contact;
        group.frame.anchor = owner.id;
        group.frame.valid = true;
        world.groups.assign(1, group);
        world.start();
        double arrived = -1;
        while (world.time() < 200 && arrived < 0) {
            world.step();
            const Vec3 off = world.frames.back()[0].position -
                             (owner.velocity * world.time() + station);
            const Vec3 slip = world.frames.back()[0].velocity - owner.velocity;
            if (length(off) <= 0.25 && length(slip) <= 0.10) arrived = world.time();
        }
        INFO("flight " << k << ": estimated " << estimate << " s, flown " << arrived << " s");
        CHECK(arrived > 0);
        CHECK(std::fabs(estimate - arrived) < 2.5);
        worst = std::max(worst, std::fabs(estimate - arrived));
        sum += std::fabs(estimate - arrived);
    }
    INFO("mean error " << sum / flights << " s, worst " << worst << " s");
    CHECK(sum / flights < 1.0);
}
