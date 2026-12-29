// The first ticks of a flight: a start from rest must be clean.
//
// With a fresh Memory nobody has a plan. An agent that has not decided yet is still assumed
// to brake to rest by checks I and F (nothing else can be certified), but check N compares
// intents, and its intent is what it would like to do (path.h, first_intent), not a stop it
// does not mean to make. Before that, every agent standing behind another at the start saw a
// leader that meant to stand still for ever, failed check N on its own preference and left
// on a full-acceleration axis or corner candidate: 15 of the 30 school drones on tick 0.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "flight_mini.h"
#include "flight_support.h"
#include "path.h"

using Catch::Approx;
using flightweave::Status;
using flightweave::Vec3;
using flightweave::length;

TEST_CASE("start: a block of drones leaves from rest in step, straight ahead", "[start][flight]") {
    // 3 x 4 x 2 ungrouped drones on a 12 m grid, each bound 300 m straight ahead along +Y:
    // an exactly symmetric scene with nothing in anyone's way.
    mini::World w;
    flightweave::Id id = 1;
    for (int row = 0; row < 4; ++row) {
        for (int column = -1; column <= 1; ++column) {
            for (int layer = 0; layer < 2; ++layer) {
                const Vec3 start{12.0 * column, 12.0 * row, 12.0 * layer};
                w.agents.push_back(mini::drone(id++, start, start + Vec3{0, 300, 0}));
            }
        }
    }
    w.start();
    w.run_until(3.0);
    REQUIRE(w.rejected == 0);

    // Every order of the first three seconds is the full planning acceleration straight
    // ahead, for every agent alike, front row or back.
    for (std::size_t t = 0; t < w.orders.size(); ++t) {
        for (std::size_t i = 0; i < w.agents.size(); ++i) {
            const flightweave::Guidance& order = w.orders[t][i];
            INFO("tick " << t << ", agent " << w.agents[i].id);
            CHECK(order.status == Status::Valid);
            CHECK(order.kind == flightweave::OrderKind::Velocity);
            CHECK(order.acceleration.x == 0.0);
            CHECK(order.acceleration.z == 0.0);
            CHECK(order.acceleration.y == Approx(1.8).epsilon(1e-12));
        }
    }
    // Realised: no sideways velocity at all, and the block keeps its shape exactly.
    for (const std::vector<mini::Sample>& frame : w.frames) {
        for (std::size_t i = 0; i < w.agents.size(); ++i) {
            CHECK(frame[i].velocity.x == 0.0);
            CHECK(frame[i].velocity.z == 0.0);
            CHECK(frame[i].velocity.y == Approx(frame[0].velocity.y).margin(1e-12));
        }
    }
    CHECK(w.frames.back()[0].velocity.y == Approx(1.8 * 3.0).epsilon(1e-9));
}

TEST_CASE("start: first_intent is the preference, flown from where the agent is", "[start][path]") {
    using namespace flightweave::detail;
    flightweave::Agent in;
    in.proxy.radius = 3.3;
    AgentView agent;
    agent.in = &in;
    agent.guided = true;
    agent.position = Vec3{1, 2, 3};
    agent.velocity = Vec3{0, 2, 0};
    agent.radius = 3.3;
    agent.planning.acceleration = 1.8;
    agent.planning.arrival_brake = 1.2;
    agent.planning.latency_ticks = 2;
    // No goal: latency, then the ramp, then the preferred velocity for ever.
    Path path = first_intent(agent, Vec3{0, 11, 0}, 0.05);
    REQUIRE(path.count == 2);
    CHECK(path.position == agent.position);
    CHECK(path.velocity == agent.velocity);
    CHECK(path.radius == 3.3);
    CHECK(path.segments[0].duration == Approx(0.1));
    CHECK(path.segments[0].acceleration == Vec3{});
    CHECK(path.segments[1].duration == Approx(9.0 / 1.8));
    CHECK(path.segments[1].acceleration.y == Approx(1.8));
    CHECK(state_at(path, 100.0).velocity.y == Approx(11.0));

    // With a goal it stops there, like every other intent.
    agent.target.status = Status::Valid;
    agent.target.has_goal = true;
    agent.target.position = Vec3{1, 202, 3};
    path = first_intent(agent, Vec3{0, 11, 0}, 0.05);
    REQUIRE(path.count == 4);
    const PathState end = state_at(path, path.rest_time);
    CHECK(length(end.velocity) == Approx(0.0).margin(1e-9));
    CHECK(length(end.position - Vec3{1, 202, 3}) == Approx(0.0).margin(1e-6));

    // Already at the preferred velocity and nothing in flight: no segments at all.
    agent.target = Target{};
    agent.planning.latency_ticks = 0;
    path = first_intent(agent, agent.velocity, 0.05);
    CHECK(path.count == 0);
}

TEST_CASE("start: the school flies its preferred manoeuvre from the first tick",
          "[start][flight][a01]") {
    using namespace flight_test;
    const Flight flight = fly(fwhost::with_deadline(fwhost::with_crossing(school(), false), 4.0));
    REQUIRE(flight.recording.ids.size() == 30);

    // Ticks 0 to 59: every agent on candidate `preferred`, tier 0, limited by nobody's stop.
    std::uint64_t records = 0;
    for (const flightweave::AgentDebug& record : flight.debug) {
        if (record.tick >= 60) {
            continue;
        }
        ++records;
        INFO("tick " << record.tick << ", agent " << record.id);
        CHECK(record.candidate_index == 1);
        CHECK(record.tier == 0);
        CHECK(record.status == Status::Valid);
        CHECK(length(record.selected_acceleration) == Approx(1.8).epsilon(1e-9));
    }
    CHECK(records == 30 * 60);

    // Realised: each drone's velocity lies along its own first preferred heading for the
    // first half second (the defect put up to 0.15 m/s across it after two ticks), and
    // follows the preference as that turns afterwards: with the preferred manoeuvre flown
    // on every tick, the velocity at tick n + 1 is exactly the velocity at tick n plus one
    // period of the order of tick n.
    std::vector<Vec3> heading(30);
    for (const flightweave::AgentDebug& record : flight.debug) {
        if (record.tick == 0) {
            heading[index_of(flight, record.id)] =
                    flightweave::normalized(record.preferred_velocity);
        }
    }
    double worst_early = 0;
    for (const fwhost::Frame& frame : flight.recording.frames) {
        for (std::size_t i = 0; i < frame.agents.size(); ++i) {
            const Vec3 v = frame.agents[i].velocity;
            const double across = length(v - heading[i] * flightweave::dot(v, heading[i]));
            if (frame.time <= 0.5) {
                worst_early = across > worst_early ? across : worst_early;
            }
        }
    }
    INFO("velocity across the first heading in the first 0.5 s: " << worst_early << " m/s");
    CHECK(worst_early < 0.001);
}
