// Scenario loader, variants, A03 builders and snapshot construction of the reference host.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <set>
#include <string>

#include "flightweave_host/coordinator.h"
#include "flightweave_host/scenario.h"

using namespace fwhost;
using Catch::Approx;
using flightweave::dot;
using flightweave::length;

namespace {

Scenario school() {
    LoadResult loaded = load_scenario(std::string(FLIGHTWEAVE_FIXTURE_DIR) + "/school.json");
    REQUIRE(loaded.ok);
    return loaded.scenario;
}

// Distance from point c to the segment a -> b.
double segment_distance(Vec3 a, Vec3 b, Vec3 c) {
    const Vec3 d = b - a;
    const double t = std::clamp(dot(c - a, d) / dot(d, d), 0.0, 1.0);
    return length(a + d * t - c);
}

WorldState initial_state(const Scenario& s, double time) {
    WorldState state;
    state.time = time;
    for (const AgentSpec& agent : s.agents) {
        BodyState body;
        body.position = agent.start;
        body.velocity = agent.start_velocity;
        state.bodies.push_back(body);
    }
    return state;
}

}  // namespace

TEST_CASE("host scenario: school.json loads as written", "[host][scenario]") {
    const Scenario s = school();
    CHECK(s.seed == 47031u);
    CHECK(s.physics_hz == 60);
    CHECK(s.coordination_hz == 20);
    CHECK(s.max_duration == 90.0);
    CHECK(s.min_surface_gap == 1.0);
    CHECK(s.speed_limit == 14.0);
    CHECK(s.acceleration_limit == 2.0);
    CHECK(s.has_group);
    CHECK(s.group == 1u);
    CHECK(s.finish.position_tolerance == 1.0);
    CHECK(s.finish.speed_tolerance == 0.15);
    CHECK(s.finish.hold == 2.0);
    CHECK_FALSE(s.expect_unavoidable);

    REQUIRE(s.agents.size() == 30);
    std::set<Id> ids;
    for (const AgentSpec& a : s.agents) {
        ids.insert(a.id);
        CHECK(a.grouped);
        CHECK(a.controlled);
        CHECK(a.radius == 3.3);
        CHECK(a.ability.max_speed == 14.0);
        CHECK(a.ability.max_acceleration == 2.0);
        CHECK(a.ability.max_braking == 2.0);
        CHECK(a.deadline == 90.0);
        CHECK(a.start_velocity == Vec3{});
        // Every agent travels 500 m along +Y and nowhere else.
        CHECK(a.finish - a.start == Vec3{0, 500, 0});
    }
    CHECK(ids.size() == 30);
    CHECK(*ids.begin() == 101u);
    CHECK(*ids.rbegin() == 130u);
    CHECK(s.agents[find_agent(s, 107)].start == Vec3{-12, -12, -6});
    CHECK(find_agent(s, 999) == s.agents.size());
    CHECK(run_duration(s) == 90.0);

    REQUIRE(s.obstacles.size() == 1);
    CHECK(s.obstacles[0].id == 901u);
    CHECK(s.obstacles[0].center == Vec3{0, 250, 0});
    CHECK(s.obstacles[0].radius == 42.0);

    CHECK(s.has_intruder);
    CHECK_FALSE(s.crossing);  // optional: off until asked for
    CHECK(s.intruder.id == 902u);
    CHECK(s.intruder.appears == 22.0);
    CHECK(s.intruder.position == Vec3{-80, 370, 0});
    CHECK(s.intruder.velocity == Vec3{10, 0, 0});
    CHECK(s.intruder.radius == 8.0);
    CHECK_FALSE(s.intruder.cooperative);
}

TEST_CASE("host scenario: the obstacle blocks every straight start-to-finish line",
          "[host][scenario]") {
    const Scenario s = school();
    for (const AgentSpec& a : s.agents) {
        INFO("agent " << a.id);
        const double miss = segment_distance(a.start, a.finish, s.obstacles[0].center);
        // Not merely too close for clearance: the centre line itself pierces the sphere.
        CHECK(miss < s.obstacles[0].radius);
        CHECK(miss - a.radius - s.obstacles[0].radius < s.min_surface_gap);
        // And the start and the finish themselves are clear of it.
        CHECK(length(a.start - s.obstacles[0].center) > s.obstacles[0].radius + a.radius + 100.0);
        CHECK(length(a.finish - s.obstacles[0].center) > s.obstacles[0].radius + a.radius + 100.0);
    }
}

TEST_CASE("host scenario: malformed scenarios are refused with a reason", "[host][scenario]") {
    CHECK_FALSE(parse_scenario("[]", "x").ok);
    CHECK_FALSE(parse_scenario("{", "x").ok);
    CHECK(parse_scenario("{", "x").error.find("line") != std::string::npos);
    const char* no_agents =
        R"({"physics_hz":60,"coordination_hz":20,"max_duration_s":90,
            "limits":{"radius_m":1,"min_surface_gap_m":1,"max_speed_mps":1,
                      "max_acceleration_mps2":1,"max_braking_mps2":1},"agents":[]})";
    const LoadResult r = parse_scenario(no_agents, "x");
    CHECK_FALSE(r.ok);
    CHECK(r.error.find("agents") != std::string::npos);
    const char* bad_rates =
        R"({"physics_hz":60,"coordination_hz":25,"max_duration_s":90,
            "limits":{"radius_m":1,"min_surface_gap_m":1,"max_speed_mps":1,
                      "max_acceleration_mps2":1,"max_braking_mps2":1},
            "agents":[{"id":1,"start_m":[0,0,0],"finish_m":[1,0,0]}]})";
    CHECK_FALSE(parse_scenario(bad_rates, "x").ok);
    const char* duplicate =
        R"({"physics_hz":60,"coordination_hz":20,"max_duration_s":90,
            "limits":{"radius_m":1,"min_surface_gap_m":1,"max_speed_mps":1,
                      "max_acceleration_mps2":1,"max_braking_mps2":1},
            "agents":[{"id":1,"start_m":[0,0,0],"finish_m":[1,0,0]},
                      {"id":1,"start_m":[5,0,0],"finish_m":[6,0,0]}]})";
    CHECK_FALSE(parse_scenario(duplicate, "x").ok);
    const char* minimal =
        R"({"physics_hz":60,"coordination_hz":20,"max_duration_s":30,
            "limits":{"radius_m":1,"min_surface_gap_m":1,"max_speed_mps":5,
                      "max_acceleration_mps2":1,"max_braking_mps2":1},
            "agents":[{"id":7,"start_m":[0,0,0],"finish_m":[10,0,0]}]})";
    const LoadResult ok = parse_scenario(minimal, "minimal");
    REQUIRE(ok.ok);
    CHECK(ok.scenario.name == "minimal");
    CHECK_FALSE(ok.scenario.has_group);
    CHECK_FALSE(ok.scenario.agents[0].grouped);
    CHECK_FALSE(ok.scenario.has_intruder);
    CHECK(ok.scenario.obstacles.empty());
    CHECK_FALSE(load_scenario("/no/such/file.json").ok);
}

// The loader converted physics_hz, coordination_hz and seed to int and uint64 after checking
// at most that they were positive: a rate of 1e300 or a seed of -1 is outside the target type,
// which is undefined behaviour (and -1 was accepted as a seed), and a rate of 60.5 was
// silently read as 60.
TEST_CASE("host scenario: rates and seed must be whole numbers in range", "[host][scenario]") {
    const auto with = [](const std::string& head) {
        return "{" + head +
               R"(,"max_duration_s":30,
                  "limits":{"radius_m":1,"min_surface_gap_m":1,"max_speed_mps":5,
                            "max_acceleration_mps2":1,"max_braking_mps2":1},
                  "agents":[{"id":7,"start_m":[0,0,0],"finish_m":[10,0,0]}]})";
    };
    const auto refused_for = [&](const std::string& head, const std::string& field) {
        const LoadResult r = parse_scenario(with(head), "x");
        INFO(head << " -> " << (r.ok ? "accepted" : r.error));
        return !r.ok && r.error.find(field) == 0;
    };
    CHECK(refused_for(R"("physics_hz":1e300,"coordination_hz":20)", "physics_hz"));
    CHECK(refused_for(R"("physics_hz":60.5,"coordination_hz":20)", "physics_hz"));
    CHECK(refused_for(R"("physics_hz":-60,"coordination_hz":20)", "physics_hz"));
    CHECK(refused_for(R"("physics_hz":0,"coordination_hz":20)", "physics_hz"));
    CHECK(refused_for(R"("physics_hz":3e9,"coordination_hz":20)", "physics_hz"));
    CHECK(refused_for(R"("physics_hz":"60","coordination_hz":20)", "physics_hz"));
    CHECK(refused_for(R"("physics_hz":60,"coordination_hz":1e300)", "coordination_hz"));
    CHECK(refused_for(R"("physics_hz":60,"coordination_hz":7.5)", "coordination_hz"));
    CHECK(refused_for(R"("physics_hz":60,"coordination_hz":20,"seed":-1)", "seed"));
    CHECK(refused_for(R"("physics_hz":60,"coordination_hz":20,"seed":1e300)", "seed"));
    CHECK(refused_for(R"("physics_hz":60,"coordination_hz":20,"seed":1.5)", "seed"));
    CHECK(refused_for(R"("physics_hz":60,"coordination_hz":20,"seed":"47031")", "seed"));
    // 2^53 is the largest seed a JSON number carries exactly; one past it is not.
    CHECK(refused_for(R"("physics_hz":60,"coordination_hz":20,"seed":9007199254740994)", "seed"));

    const LoadResult top =
        parse_scenario(with(R"("physics_hz":60,"coordination_hz":20,"seed":9007199254740992)"), "x");
    REQUIRE(top.ok);
    CHECK(top.scenario.seed == 9007199254740992ull);
    const LoadResult none = parse_scenario(with(R"("physics_hz":120,"coordination_hz":20)"), "x");
    REQUIRE(none.ok);
    CHECK(none.scenario.seed == 0);
    CHECK(none.scenario.physics_hz == 120);
    CHECK(none.scenario.coordination_hz == 20);
    const LoadResult zero =
        parse_scenario(with(R"("physics_hz":60,"coordination_hz":20,"seed":0)"), "x");
    CHECK(zero.ok);
}

TEST_CASE("host scenario: crossing on, off and shifted", "[host][scenario]") {
    const Scenario base = school();
    CHECK_FALSE(intruder_at(base, 50.0).present);

    const Scenario on = with_crossing(base, true);
    CHECK(on.crossing);
    CHECK_FALSE(intruder_at(on, 0.0).present);
    CHECK_FALSE(intruder_at(on, 21.99).present);
    const IntruderState appearing = intruder_at(on, 22.0);
    REQUIRE(appearing.present);
    CHECK(appearing.position == Vec3{-80, 370, 0});
    CHECK(appearing.velocity == Vec3{10, 0, 0});
    CHECK(appearing.radius == 8.0);
    CHECK(intruder_at(on, 30.0).position.x == Approx(0.0).margin(1e-12));
    CHECK(intruder_at(on, 30.0).position.y == 370.0);

    // A shift moves the time it appears, not where.
    const Scenario late = with_crossing(base, true, 3.0);
    CHECK_FALSE(intruder_at(late, 24.9).present);
    CHECK(intruder_at(late, 25.0).position == Vec3{-80, 370, 0});
    const Scenario early = with_crossing(base, true, -2.0);
    CHECK(intruder_at(early, 20.0).position == Vec3{-80, 370, 0});

    const Scenario off = with_crossing(on, false);
    CHECK_FALSE(off.crossing);
    CHECK_FALSE(intruder_at(off, 30.0).present);
}

TEST_CASE("host scenario: A02 weakens agent 107 only", "[host][scenario]") {
    const Scenario base = school();
    const Scenario weak = a02_weak_member(base);
    REQUIRE(weak.agents.size() == 30);
    for (std::size_t i = 0; i < weak.agents.size(); ++i) {
        const AgentSpec& a = weak.agents[i];
        CHECK(a.deadline == 150.0);
        CHECK(a.start == base.agents[i].start);
        CHECK(a.finish == base.agents[i].finish);
        CHECK(a.ability.max_speed == 14.0);
        if (a.id == 107) {
            CHECK(a.ability.max_acceleration == 0.5);
            CHECK(a.ability.max_braking == 0.5);
        } else {
            CHECK(a.ability.max_acceleration == 2.0);
            CHECK(a.ability.max_braking == 2.0);
        }
    }
    CHECK(weak.max_duration == 150.0);
    CHECK(run_duration(weak) == 150.0);

    bool found = true;
    const Scenario same = with_ability(base, 555, 0.1, 0.1, &found);
    CHECK_FALSE(found);
    CHECK(same.agents[0].ability.max_acceleration == 2.0);
}

TEST_CASE("host scenario: A03 builders", "[host][scenario]") {
    const Scenario pair = head_on_pair();
    REQUIRE(pair.agents.size() == 2);
    CHECK(pair.agents[0].id == 1u);
    CHECK(pair.agents[1].id == 2u);
    CHECK(pair.agents[0].start == Vec3{-80, 0, 0});
    CHECK(pair.agents[1].start == Vec3{80, 0, 0});
    CHECK(pair.agents[0].start_velocity == Vec3{8, 0, 0});
    CHECK(pair.agents[1].start_velocity == Vec3{-8, 0, 0});
    // Destinations exchanged.
    CHECK(pair.agents[0].finish == pair.agents[1].start);
    CHECK(pair.agents[1].finish == pair.agents[0].start);
    for (const AgentSpec& a : pair.agents) {
        CHECK(a.radius == 3.3);
        CHECK(a.controlled);
        CHECK_FALSE(a.grouped);
        CHECK(a.ability.max_speed == 14.0);
        CHECK(a.ability.max_acceleration == 2.0);
        CHECK(a.deadline > 0.0);
    }
    CHECK(pair.obstacles.empty());
    CHECK_FALSE(pair.has_group);
    CHECK_FALSE(pair.expect_unavoidable);

    const Scenario ballistic = head_on_ballistic();
    CHECK(ballistic.agents[0].controlled);
    CHECK_FALSE(ballistic.agents[1].controlled);
    CHECK(ballistic.agents[1].start_velocity == Vec3{-8, 0, 0});

    const Scenario vertical = head_on_vertical();
    CHECK(vertical.agents[0].start == Vec3{0, 0, -80});
    CHECK(vertical.agents[1].start == Vec3{0, 0, 80});
    CHECK(vertical.agents[0].start_velocity == Vec3{0, 0, 8});
    CHECK(vertical.agents[1].start_velocity == Vec3{0, 0, -8});
    CHECK(vertical.agents[0].finish == Vec3{0, 0, 80});
    CHECK_FALSE(head_on_vertical(true).agents[1].controlled);

    const Scenario doomed = head_on_unavoidable();
    CHECK(doomed.expect_unavoidable);
    CHECK(doomed.agents[0].start == Vec3{-5, 0, 0});
    CHECK(doomed.agents[1].start == Vec3{5, 0, 0});
    CHECK(doomed.agents[0].start_velocity == Vec3{8, 0, 0});
    // Starting 10 m apart with radius 3.3 each: a 3.4 m gap closing at 16 m/s.
    CHECK(length(doomed.agents[0].start - doomed.agents[1].start) - 6.6 == Approx(3.4));
}

TEST_CASE("host scenario: origin shift and axis permutation move everything together",
          "[host][scenario]") {
    const Scenario base = with_crossing(school(), true);
    const Vec3 offset{1000, -2000, 500};
    const Scenario moved = with_origin_shift(base, offset);
    for (std::size_t i = 0; i < base.agents.size(); ++i) {
        CHECK(moved.agents[i].start == base.agents[i].start + offset);
        CHECK(moved.agents[i].finish == base.agents[i].finish + offset);
    }
    CHECK(moved.obstacles[0].center == base.obstacles[0].center + offset);
    CHECK(moved.group_origin == base.group_origin + offset);
    CHECK(intruder_at(moved, 22.0).position == base.intruder.position + offset);
    CHECK(moved.intruder.velocity == base.intruder.velocity);

    const Scenario turned = with_axes_permuted(base, {1, 2, 0});
    CHECK(turned.agents[0].start ==
          Vec3{base.agents[0].start.y, base.agents[0].start.z, base.agents[0].start.x});
    CHECK(turned.obstacles[0].center == Vec3{250, 0, 0});
    CHECK(turned.intruder.velocity == Vec3{0, 0, 10});
}

TEST_CASE("host snapshot: built from realised state, with no future data", "[host][snapshot]") {
    const Scenario s = with_crossing(school(), true);
    SnapshotBuffers buffers;

    build_snapshot(s, initial_state(s, 21.95), 439, 0.05, {}, buffers);
    const flightweave::Snapshot& before = buffers.snapshot;
    CHECK(before.clock.tick == 439u);
    CHECK(before.clock.dt == 0.05);
    CHECK(before.clock.seed == 47031u);
    CHECK(before.clock.snapshot_age == 0.0);
    REQUIRE(before.agents.size() == 30);
    REQUIRE(before.groups.size() == 1);
    // The intruder has not appeared: it is simply not there, in any form.
    REQUIRE(before.contacts.size() == 1);
    CHECK(before.contacts[0].id == 901u);
    CHECK(before.contacts[0].kind == flightweave::ContactKind::Obstacle);
    CHECK(before.contacts[0].proxy.radius == 42.0);
    CHECK(before.contacts[0].velocity == Vec3{});

    const flightweave::Group& group = before.groups[0];
    CHECK(group.id == 1u);
    CHECK(group.frame.valid);
    CHECK(group.frame.velocity == Vec3{});
    for (std::size_t i = 0; i < before.agents.size(); ++i) {
        const flightweave::Agent& a = before.agents[i];
        const AgentSpec& spec = s.agents[find_agent(s, a.id)];
        CHECK(a.state == flightweave::FlightState::Active);
        CHECK(a.group == 1u);
        CHECK(a.position == spec.start);
        CHECK(a.velocity == Vec3{});
        CHECK(a.proxy.radius == 3.3);
        CHECK(a.ability.max_speed == 14.0);
        REQUIRE(a.has_slot);
        CHECK_FALSE(a.has_destination);
        // The berth the library is given is the agent's own finish.
        CHECK(length(group.frame.position + a.slot - spec.finish) < 1e-9);
        CHECK(flightweave::is_unit(a.orientation));
    }

    build_snapshot(s, initial_state(s, 23.0), 460, 0.05, {}, buffers);
    const flightweave::Snapshot& after = buffers.snapshot;
    REQUIRE(after.contacts.size() == 2);
    const flightweave::Contact& intruder = after.contacts[1];
    CHECK(intruder.id == 902u);
    CHECK(intruder.kind == flightweave::ContactKind::Traffic);
    // Its present position and velocity, a track of age zero: nothing about its future.
    CHECK(intruder.position == Vec3{-70, 370, 0});
    CHECK(intruder.velocity == Vec3{10, 0, 0});
    CHECK(intruder.age == 0.0);
    CHECK(intruder.proxy.radius == 8.0);

    // With the crossing off it never appears.
    build_snapshot(with_crossing(s, false), initial_state(s, 60.0), 1200, 0.05, {}, buffers);
    CHECK(buffers.snapshot.contacts.size() == 1);
}

TEST_CASE("host snapshot: options, shuffling and non-participants", "[host][snapshot]") {
    const Scenario s = with_crossing(school(), true);
    SnapshotBuffers plain;
    SnapshotBuffers shuffled;
    SnapshotOptions options;
    options.intruder_velocity_uncertainty = 0.3;
    options.intruder_acceleration_bound = 0.1;
    options.contact_margin = 0.5;
    build_snapshot(s, initial_state(s, 25.0), 500, 0.05, options, plain);
    CHECK(plain.contacts[1].velocity_uncertainty == 0.3);
    CHECK(plain.contacts[1].acceleration_bound == 0.1);
    CHECK(plain.contacts[0].margin == 0.5);

    options.shuffle_seed = 99;
    build_snapshot(s, initial_state(s, 25.0), 500, 0.05, options, shuffled);
    REQUIRE(shuffled.agents.size() == plain.agents.size());
    bool same_order = true;
    for (std::size_t i = 0; i < plain.agents.size(); ++i) {
        if (plain.agents[i].id != shuffled.agents[i].id) same_order = false;
        // Same content, wherever it went.
        const auto it = std::find_if(shuffled.agents.begin(), shuffled.agents.end(),
                                     [&](const flightweave::Agent& a) {
                                         return a.id == plain.agents[i].id;
                                     });
        REQUIRE(it != shuffled.agents.end());
        CHECK(it->position == plain.agents[i].position);
        CHECK(it->slot == plain.agents[i].slot);
    }
    CHECK_FALSE(same_order);

    const Scenario ballistic = head_on_ballistic();
    SnapshotBuffers buffers;
    build_snapshot(ballistic, initial_state(ballistic, 0.0), 0, 0.05, {}, buffers);
    REQUIRE(buffers.snapshot.agents.size() == 2);
    CHECK(buffers.snapshot.groups.empty());
    CHECK(buffers.snapshot.agents[0].state == flightweave::FlightState::Active);
    CHECK(buffers.snapshot.agents[0].has_destination);
    CHECK(buffers.snapshot.agents[0].destination == Vec3{80, 0, 0});
    CHECK(buffers.snapshot.agents[0].velocity == Vec3{8, 0, 0});
    CHECK(buffers.snapshot.agents[1].state == flightweave::FlightState::Uncontrolled);
    CHECK_FALSE(buffers.snapshot.agents[1].has_destination);
    CHECK(buffers.snapshot.agents[1].velocity == Vec3{-8, 0, 0});

    const flightweave::Limits limits = scenario_limits(s);
    CHECK(limits.agents == 30u);
    CHECK(limits.groups == 1u);
    CHECK(limits.contacts == 2u);
    CHECK(scenario_config(s).safety.min_surface_gap == 1.0);
}
