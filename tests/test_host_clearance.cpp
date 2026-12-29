// The independent swept clearance checker, against cases with known answers.

// WORKAROUND, remove once fixed: the test target has core/src on its include path, and the
// core's own "limits.h" there hides the C header <limits.h> from <climits>, so libstdc++'s
// <memory> finds no INT_MAX. Defining it first keeps this file building either way.
#if !defined(INT_MAX) && defined(__INT_MAX__)
#define INT_MAX __INT_MAX__
#endif

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <functional>
#include <utility>

#include "flightweave_host/clearance.h"
#include "flightweave_host/intercept.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

using namespace fwhost;
using Catch::Approx;
using flightweave::length;

namespace {

struct Motion {
    Vec3 position;
    Vec3 velocity;
};

AgentSpec agent(Id id, double radius) {
    AgentSpec a;
    a.id = id;
    a.radius = radius;
    a.ability.max_speed = 1e9;
    a.ability.max_acceleration = 1e9;
    a.ability.max_braking = 1e9;
    a.deadline = 1e9;
    return a;
}

// A recording made by formula: no simulator involved.
Recording record(const Scenario& s, int hz, int ticks,
                 const std::function<Motion(std::size_t, double)>& motion) {
    Recording r;
    r.physics_hz = hz;
    r.coordination_hz = hz;
    for (const AgentSpec& a : s.agents) r.ids.push_back(a.id);
    for (int k = 0; k <= ticks; ++k) {
        Frame frame;
        frame.tick = static_cast<std::uint64_t>(k);
        frame.time = static_cast<double>(k) / hz;
        for (std::size_t i = 0; i < s.agents.size(); ++i) {
            const Motion m = motion(i, frame.time);
            AgentSample sample;
            sample.position = m.position;
            sample.velocity = m.velocity;
            frame.agents.push_back(sample);
        }
        r.frames.push_back(std::move(frame));
    }
    return r;
}

}  // namespace

TEST_CASE("host clearance: chord distance is the brief's formula", "[host][clearance]") {
    double t = -1;
    // Passing the origin: closest in the middle of the chord.
    CHECK(chord_min_distance({-3, 4, 0}, {3, 4, 0}, &t) == Approx(4.0));
    CHECK(t == Approx(0.5));
    // Moving away: closest at the start.
    CHECK(chord_min_distance({1, 0, 0}, {5, 0, 0}, &t) == Approx(1.0));
    CHECK(t == 0.0);
    // Approaching: closest at the end.
    CHECK(chord_min_distance({0, 0, 9}, {0, 0, 2}, &t) == Approx(2.0));
    CHECK(t == 1.0);
    // Straight through the origin.
    CHECK(chord_min_distance({-1, -1, -1}, {2, 2, 2}, &t) == Approx(0.0).margin(1e-12));
    CHECK(t == Approx(1.0 / 3.0));
    // No relative motion at all.
    CHECK(chord_min_distance({0, 3, 4}, {0, 3, 4}, &t) == Approx(5.0));
    CHECK(t == 0.0);
}

TEST_CASE("host clearance: a fast pass between samples is caught", "[host][clearance]") {
    // 600 m/s relative, one 60 Hz step: 5 m before to 5 m after, missing by half a metre.
    const double h = 1.0 / 60.0;
    const Vec3 r0{-5, 0.5, 0};
    const Vec3 r1{5, 0.5, 0};
    const Vec3 v{600, 0, 0};
    CHECK(length(r0) > 5.0);  // what sampled endpoints would report
    CHECK(length(r1) > 5.0);
    const SweptDistance swept = swept_min_distance(r0, v, r1, v, h);
    CHECK(swept.distance == Approx(0.5).margin(1e-9));
    CHECK(swept.fraction == Approx(0.5));
    CHECK(swept.bound == Approx(0.0).margin(1e-9));  // unaccelerated: the chord is exact
    CHECK(swept.pieces == 1u);

    // The same through the whole checker: two spheres of radius 0.2 on opposite courses.
    Scenario s;
    s.agents = {agent(1, 0.2), agent(2, 0.2)};
    const Recording rec = record(s, 60, 2, [](std::size_t i, double t) {
        // They meet abeam at t = 1/40 s, in the middle of the second step.
        const double x = 300.0 * (t - 0.025);
        return i == 0 ? Motion{{x, 0.5, 0}, {300, 0, 0}} : Motion{{-x, 0, 0}, {-300, 0, 0}};
    });
    // Sampled, they are never closer than 5 m.
    for (const Frame& f : rec.frames) {
        CHECK(length(f.agents[0].position - f.agents[1].position) > 4.9);
    }
    const ClearanceReport report = check_clearance(s, rec);
    CHECK(report.overall.gap == Approx(0.5 - 0.4).margin(1e-9));
    CHECK(report.overall.first == 1u);
    CHECK(report.overall.other_kind == BodyKind::Agent);
    CHECK(report.overall.other == 2u);
    CHECK(report.overall.tick == 2u);
    CHECK(report.overall.time == Approx(0.025));
    CHECK(report.agent_agent.gap == report.overall.gap);
    CHECK(std::isinf(report.agent_obstacle.gap));
    CHECK(std::isinf(report.agent_intruder.gap));
    CHECK(report.substeps == 2u);
    REQUIRE(report.per_agent.size() == 2);
    CHECK(report.per_agent[1].gap == report.overall.gap);
    CHECK(report.per_agent[1].first == 2u);
    CHECK(report.per_agent[1].other == 1u);
    REQUIRE(report.nearest.size() == 3);
    CHECK(report.nearest[2][0].gap == report.overall.gap);
    CHECK(report.nearest[2][1].id == 1u);
    CHECK(report.nearest[1][0].gap > 4.0);
}

TEST_CASE("host clearance: a curved relative path is subdivided, conservatively",
          "[host][clearance]") {
    // r(t) = (-1 + 4t, 0.2 + 16 (t - 1/4)^2), 0 <= t <= 1/2: constant relative acceleration
    // (0, 32). The end points are both at height 1.2, so the single chord stays 1.2 away,
    // but the path dips to 0.2 at t = 1/4.
    const double h = 0.5;
    const Vec3 r0{-1, 1.2, 0};
    const Vec3 r1{1, 1.2, 0};
    const Vec3 v0{4, -8, 0};
    const Vec3 v1{4, 8, 0};
    CHECK(chord_min_distance(r0, r1) == Approx(1.2));
    for (const double tolerance : {1e-2, 1e-4, 1e-6}) {
        const SweptDistance swept = swept_min_distance(r0, v0, r1, v1, h, tolerance);
        INFO("tolerance " << tolerance << ", pieces " << swept.pieces);
        CHECK(swept.pieces > 1u);
        CHECK(swept.bound <= tolerance);
        // Never more than the truth, and short of it by less than the tolerance.
        CHECK(swept.distance <= 0.2 + 1e-12);
        CHECK(swept.distance >= 0.2 - tolerance - 1e-12);
        CHECK(swept.fraction == Approx(0.5).margin(0.02));
    }
    // With subdivision switched off the curvature bound alone still keeps it conservative.
    const SweptDistance coarse = swept_min_distance(r0, v0, r1, v1, h, 0.0);
    CHECK(coarse.pieces == 1u);
    CHECK(coarse.bound == Approx(32.0 * h * h / 8.0));
    CHECK(coarse.distance <= 0.2);
}

TEST_CASE("host clearance: the reference host's own steps need almost no allowance",
          "[host][clearance]") {
    // Two agents accelerating at 2 m/s^2 in opposite directions for one 60 Hz step: the
    // relative path bows from its chord by 4 * h^2 / 8 = 0.14 mm.
    const double h = 1.0 / 60.0;
    const Vec3 a{4, 0, 0};
    const Vec3 r0{-0.01, 9, 0};
    const Vec3 v0{1, 0, 0};
    const Vec3 r1 = r0 + v0 * h + a * (h * h / 2);
    const Vec3 v1 = v0 + a * h;
    const SweptDistance swept = swept_min_distance(r0, v0, r1, v1, h);
    CHECK(swept.bound <= 1e-4);
    CHECK(swept.distance <= 9.0);
    CHECK(swept.distance >= 9.0 - 1e-4);
}

TEST_CASE("host clearance: obstacles, the intruder and the final hold", "[host][clearance]") {
    Scenario s;
    s.agents = {agent(7, 2.0), agent(8, 1.0), agent(9, 1.0)};
    s.obstacles.push_back({901, {0, 50, 0}, 10.0});
    s.has_intruder = true;
    s.intruder.id = 902;
    s.intruder.appears = 4.0;
    s.intruder.position = {0, 0, 30};
    s.intruder.velocity = {0, 0, -5};
    s.intruder.radius = 3.0;
    s = with_crossing(s, true);

    // Agent 7 flies +Y past the obstacle at x = 15 (3 m clear of it), reaching y = 100 at
    // t = 10 and holding there. Agent 8 sits at the origin until t = 3, where the intruder
    // will later pass, then leaves along -X at 4 m/s. Agent 9 comes down the same line as
    // agent 7 from far ahead and is still closing on its holding point when the run ends.
    const auto motion = [](std::size_t i, double t) {
        if (i == 0) {
            if (t < 10.0) return Motion{{15, 10 * t, 0}, {0, 10, 0}};
            return Motion{{15, 100, 0}, {0, 0, 0}};
        }
        if (i == 1) {
            if (t < 3.0) return Motion{{0, 0, 0}, {0, 0, 0}};
            return Motion{{-4 * (t - 3.0), 0, 0}, {-4, 0, 0}};
        }
        return Motion{{15, 104.5 + 7.5 * (12.0 - t), 0}, {0, -7.5, 0}};
    };
    const Recording rec = record(s, 60, 720, motion);
    const ClearanceReport report = check_clearance(s, rec);

    // Obstacle: closest at y = 50, centre distance 15.
    CHECK(report.agent_obstacle.gap == Approx(15.0 - 10.0 - 2.0).margin(1e-6));
    CHECK(report.agent_obstacle.first == 7u);
    CHECK(report.agent_obstacle.other == 901u);
    CHECK(report.agent_obstacle.other_kind == BodyKind::Obstacle);
    CHECK(report.agent_obstacle.time == Approx(5.0).margin(1e-6));
    CHECK(report.agent_obstacle.tick == 300u);

    // Intruder: it does not exist before t = 4, so agent 8 sitting on its future track at
    // t < 3 is no conflict. From t = 4 it descends the Z axis; agent 8 is then already 4 m
    // out and receding. It reaches z = 0 at t = 10, when agent 8 is at x = -28.
    REQUIRE(std::isfinite(report.agent_intruder.gap));
    CHECK(report.agent_intruder.first == 8u);
    CHECK(report.agent_intruder.other == 902u);
    CHECK(report.agent_intruder.time >= 4.0);
    // Analytic minimum of (4 + 4u)^2 + (30 - 5u)^2 over u = t - 4 in [0, 7]: u = 134/41.
    const double u = 134.0 / 41.0;
    const double expected = std::sqrt((4 + 4 * u) * (4 + 4 * u) + (30 - 5 * u) * (30 - 5 * u));
    CHECK(report.agent_intruder.gap == Approx(expected - 3.0 - 1.0).margin(1e-6));
    CHECK(report.agent_intruder.time == Approx(4.0 + u).margin(1e-6));

    // The final hold counts: the smallest agent-agent gap is at the very last tick.
    CHECK(report.agent_agent.gap == Approx(4.5 - 2.0 - 1.0).margin(1e-6));
    CHECK(report.agent_agent.tick == 720u);
    CHECK(report.agent_agent.time == Approx(12.0));
    CHECK(report.agent_agent.first == 7u);
    CHECK(report.agent_agent.other == 9u);
    CHECK(report.overall.gap == report.agent_agent.gap);
    CHECK(report.substeps == 720u);

    // Before the intruder appears nothing is nearer to agent 8 than the obstacle or agent 7.
    for (std::size_t f = 0; f < 240; ++f) {
        CHECK(report.nearest[f][1].kind != BodyKind::Intruder);
    }
    CHECK(report.nearest[240][1].kind == BodyKind::Intruder);
    CHECK(report.nearest[240][1].gap == Approx(std::sqrt(16.0 + 900.0) - 4.0).margin(1e-6));

    // With the crossing off the intruder is not checked at all.
    const ClearanceReport without = check_clearance(with_crossing(s, false), rec);
    CHECK(std::isinf(without.agent_intruder.gap));
    CHECK(without.agent_obstacle.gap == report.agent_obstacle.gap);
}

TEST_CASE("host clearance: touching and overlapping spheres give zero and negative gaps",
          "[host][clearance]") {
    Scenario s;
    s.agents = {agent(1, 1.0), agent(2, 1.0)};
    const Recording touching = record(s, 60, 60, [](std::size_t i, double) {
        return i == 0 ? Motion{{0, 0, 0}, {}} : Motion{{2, 0, 0}, {}};
    });
    CHECK(check_clearance(s, touching).overall.gap == Approx(0.0).margin(1e-12));
    const Recording through = record(s, 60, 120, [](std::size_t i, double t) {
        return i == 0 ? Motion{{0, 0, 0}, {}} : Motion{{5 - 5 * t, 0, 0}, {-5, 0, 0}};
    });
    const ClearanceReport report = check_clearance(s, through);
    CHECK(report.overall.gap == Approx(-2.0).margin(1e-9));
    CHECK(report.overall.time == Approx(1.0).margin(1e-6));
    // An empty recording reports nothing rather than inventing a gap.
    CHECK(std::isinf(check_clearance(s, Recording{}).overall.gap));
}

TEST_CASE("host intercept: the intruder swept through a baseline, and the shift that meets it",
          "[host][intercept]") {
    // One agent flying +Y at 10 m/s from the origin. The intruder appears at t = 2 at
    // (-100, 100, 0) flying +X at 10 m/s: it crosses the agent's line at t = 12, two seconds
    // after the agent went by.
    Scenario s;
    s.agents = {agent(5, 3.3)};
    s.min_surface_gap = 1.0;
    s.has_intruder = true;
    s.intruder.id = 902;
    s.intruder.appears = 2.0;
    s.intruder.position = {-100, 100, 0};
    s.intruder.velocity = {10, 0, 0};
    s.intruder.radius = 8.0;
    const Recording baseline = record(s, 60, 1800, [](std::size_t, double t) {
        return Motion{{0, 10 * t, 0}, {0, 10, 0}};
    });

    const InterceptAnalysis a = analyze_intercept(s, baseline);
    CHECK(a.has_intruder);
    CHECK(a.required_gap == 1.0);
    // Relative position (120 - 10t, 10t - 100): closest at t = 11, 10 * sqrt(2) apart.
    CHECK(a.nominal.gap == Approx(10.0 * std::sqrt(2.0) - 11.3).margin(1e-6));
    CHECK(a.nominal.time == Approx(11.0).margin(1e-6));
    CHECK(a.nominal.first == 5u);
    CHECK_FALSE(a.nominal_intercepts);
    // To be at x = 0 when the agent is at y = 100 (t = 10) it must appear at t = 0.
    REQUIRE(a.shift_found);
    CHECK(a.shift <= -1.9);
    CHECK(a.shift >= -2.0 - 1e-9);
    CHECK(a.shifted.gap < -10.5);
    CHECK(a.shifted.first == 5u);
    CHECK(a.shifted_agents_inside == 1u);
    // The shift is a whole number of physics ticks.
    CHECK(a.shift * 60.0 == Approx(std::round(a.shift * 60.0)).margin(1e-9));

    // sweep_intruder agrees with the analysis for both schedules.
    CHECK(sweep_intruder(with_crossing(s, true, 0.0), baseline).gap == a.nominal.gap);
    CHECK(sweep_intruder(with_crossing(s, true, a.shift), baseline).gap == a.shifted.gap);
    CHECK(std::isinf(sweep_intruder(with_crossing(s, false), baseline).gap));

    // A crossing that already hits needs no shift to mean something.
    Scenario direct = s;
    direct.intruder.appears = 0.0;
    const InterceptAnalysis hit = analyze_intercept(direct, baseline);
    CHECK(hit.nominal_intercepts);
    CHECK(hit.nominal.gap == Approx(-11.3).margin(1e-6));

    // An intruder whose track the baseline never comes near cannot be made to intercept.
    Scenario far = s;
    far.intruder.position = {-100, 100, 500};
    const InterceptAnalysis miss = analyze_intercept(far, baseline);
    CHECK_FALSE(miss.nominal_intercepts);
    CHECK_FALSE(miss.shift_found);

    Scenario none = s;
    none.has_intruder = false;
    CHECK_FALSE(analyze_intercept(none, baseline).has_intruder);
}
