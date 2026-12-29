// Module "geometry": path.h (piecewise constant acceleration paths) and sweep.h (conservative
// swept closest approach). The sweep is checked against brute-force dense sampling of the
// same paths; the paths are checked against a naive integrator and against a local copy of
// the order timeline of guidance.h (the pilot module is not available to this test).
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "path.h"
#include "sweep.h"

using namespace flightweave;
using namespace flightweave::detail;
using Catch::Approx;

namespace {

// Deterministic generator for the property tests (splitmix64).
struct Rng {
    std::uint64_t state;
    explicit Rng(std::uint64_t seed) : state(seed) {}
    std::uint64_t next() {
        state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    double unit() { return static_cast<double>(next() >> 11) * (1.0 / 9007199254740992.0); }
    double range(double lo, double hi) { return lo + (hi - lo) * unit(); }
    Vec3 box(double half) { return {range(-half, half), range(-half, half), range(-half, half)}; }
    std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>(next() % n); }
};

Path random_path(Rng& rng, double spread, bool allow_growth) {
    Path path;
    path.position = rng.box(spread);
    path.velocity = rng.box(15.0);
    path.radius = rng.range(0.5, 5.0);
    const std::uint32_t segments = rng.below(static_cast<std::uint32_t>(max_path_segments) + 1);
    for (std::uint32_t k = 0; k < segments; ++k) {
        const Vec3 acceleration = rng.below(5) == 0 ? Vec3{} : rng.box(3.0);
        REQUIRE(append(path, rng.range(0.05, 4.0), acceleration));
    }
    if (allow_growth && rng.below(3) == 0) {
        path.growth = rng.range(0.0, 1.0);
        path.growth2 = rng.below(2) == 0 ? rng.range(0.0, 0.3) : 0.0;
    }
    return path;
}

double gap_at(const Path& a, const Path& b, double t) {
    return length(state_at(a, t).position - state_at(b, t).position) - radius_at(a, t) -
           radius_at(b, t);
}

// Smallest gap over [t0, t1] by dense sampling, refined round the lowest local minima.
// Shares state_at() with the library but nothing of the sweep.
double brute_minimum(const Path& a, const Path& b, double t0, double t1, int samples = 20000) {
    if (!(t1 > t0)) return gap_at(a, b, t0);
    const double step = (t1 - t0) / samples;
    std::vector<double> values(static_cast<std::size_t>(samples) + 1);
    for (int i = 0; i <= samples; ++i) {
        values[static_cast<std::size_t>(i)] = gap_at(a, b, i == samples ? t1 : t0 + step * i);
    }
    // The three lowest local minima.
    std::array<int, 3> best{-1, -1, -1};
    for (int i = 0; i <= samples; ++i) {
        const double v = values[static_cast<std::size_t>(i)];
        const bool left = i == 0 || values[static_cast<std::size_t>(i - 1)] >= v;
        const bool right = i == samples || values[static_cast<std::size_t>(i + 1)] >= v;
        if (!left || !right) continue;
        int candidate = i;
        for (int& slot : best) {
            if (slot < 0 || values[static_cast<std::size_t>(candidate)] <
                                values[static_cast<std::size_t>(slot)]) {
                std::swap(slot, candidate);
                if (candidate < 0) break;
            }
        }
    }
    double minimum = infinity;
    for (int index : best) {
        if (index < 0) continue;
        double lo = t0 + step * (index - 1);
        double hi = t0 + step * (index + 1);
        if (lo < t0) lo = t0;
        if (hi > t1) hi = t1;
        double low = values[static_cast<std::size_t>(index)];
        for (int round = 0; round < 3; ++round) {
            const int fine = 400;
            const double sub = (hi - lo) / fine;
            int arg = 0;
            double local = infinity;
            for (int k = 0; k <= fine; ++k) {
                const double g = gap_at(a, b, lo + sub * k);
                if (g < local) {
                    local = g;
                    arg = k;
                }
            }
            if (local < low) low = local;
            const double centre = lo + sub * arg;
            lo = centre - sub < t0 ? t0 : centre - sub;
            hi = centre + sub > t1 ? t1 : centre + sub;
        }
        if (low < minimum) minimum = low;
    }
    return minimum;
}

bool same_bits(double x, double y) {
    return std::bit_cast<std::uint64_t>(x) == std::bit_cast<std::uint64_t>(y);
}

void require_identical(const Clearance& x, const Clearance& y) {
    REQUIRE(same_bits(x.gap, y.gap));
    REQUIRE(same_bits(x.time, y.time));
    REQUIRE(same_bits(x.closing_speed, y.closing_speed));
    REQUIRE(x.clear == y.clear);
    REQUIRE(same_bits(x.violation_time, y.violation_time));
}

constexpr double tolerance = 0.005;

AgentView make_agent(Vec3 position, Vec3 velocity) {
    AgentView agent;
    agent.guided = true;
    agent.body = true;
    agent.position = position;
    agent.velocity = velocity;
    agent.radius = 3.3;
    agent.planning.speed_cap = 13.3;
    agent.planning.acceleration = 1.8;
    agent.planning.contingency_brake = 1.7;
    agent.planning.arrival_brake = 1.2;
    return agent;
}

}  // namespace

// --- path.h -------------------------------------------------------------------------------

TEST_CASE("geometry: append skips empty segments and refuses when full", "[geometry][path]") {
    Path path;
    REQUIRE(append(path, 0.0, Vec3{1, 0, 0}));
    REQUIRE(append(path, -1.0, Vec3{1, 0, 0}));
    REQUIRE(path.count == 0);
    REQUIRE(path.rest_time == 0.0);
    for (std::size_t k = 0; k < max_path_segments; ++k) {
        REQUIRE(append(path, 0.5, Vec3{0, 1, 0}));
    }
    REQUIRE(path.count == max_path_segments);
    REQUIRE(path.rest_time == Approx(0.5 * static_cast<double>(max_path_segments)));
    const Path before = path;
    REQUIRE_FALSE(append(path, 0.5, Vec3{0, 0, 1}));
    REQUIRE(path.count == before.count);
    REQUIRE(path.rest_time == before.rest_time);
    // A zero acceleration of positive length is a real segment (a hold).
    Path hold;
    REQUIRE(append(hold, 1.0, Vec3{}));
    REQUIRE(hold.count == 1);
    // An endless segment is not a segment.
    REQUIRE_FALSE(append(hold, infinity, Vec3{}));
    REQUIRE(hold.count == 1);
}

TEST_CASE("geometry: state_at matches a naive integrator and is continuous", "[geometry][path]") {
    Rng rng(11);
    for (int trial = 0; trial < 40; ++trial) {
        const Path path = random_path(rng, 50.0, false);
        // Semi-implicit integration with the acceleration looked up per step.
        const double h = 1e-4;
        Vec3 p = path.position;
        Vec3 v = path.velocity;
        double t = 0;
        const double end = path.rest_time + 2.0;
        int steps = 0;
        while (t < end) {
            Vec3 acc{};
            double cursor = 0;
            for (std::uint32_t k = 0; k < path.count; ++k) {
                if (t + 0.5 * h >= cursor && t + 0.5 * h < cursor + path.segments[k].duration) {
                    acc = path.segments[k].acceleration;
                }
                cursor += path.segments[k].duration;
            }
            p = p + v * h + acc * (0.5 * h * h);
            v = v + acc * h;
            t += h;
            if (++steps % 5000 == 0) {
                const PathState s = state_at(path, t);
                REQUIRE(length(s.position - p) < 2e-2);
                REQUIRE(length(s.velocity - v) < 2e-3);
            }
        }
        // Continuity across every boundary, and constant velocity afterwards.
        double boundary = 0;
        for (std::uint32_t k = 0; k < path.count; ++k) {
            boundary += path.segments[k].duration;
            const PathState before = state_at(path, boundary - 1e-9);
            const PathState after = state_at(path, boundary + 1e-9);
            REQUIRE(length(before.position - after.position) < 1e-6);
            REQUIRE(length(before.velocity - after.velocity) < 1e-6);
        }
        const PathState rest = state_at(path, path.rest_time);
        const PathState later = state_at(path, path.rest_time + 100.0);
        REQUIRE(length(later.velocity - rest.velocity) < 1e-12);
        REQUIRE(length(later.position - (rest.position + rest.velocity * 100.0)) < 1e-9);
    }
    // Times before the start give the start.
    Path path = constant_velocity_path({1, 2, 3}, {4, 5, 6}, 1.0, 0.0, 0.0);
    REQUIRE(state_at(path, -1.0).position == Vec3{1, 2, 3});
    REQUIRE(state_at(path, 2.0).position == Vec3{9, 12, 15});
}

TEST_CASE("geometry: radius_at and constant_velocity_path", "[geometry][path]") {
    const Path path = constant_velocity_path({1, 0, 0}, {0, 2, 0}, 8.0, 0.5, 0.2);
    REQUIRE(path.count == 0);
    REQUIRE(path.rest_time == 0.0);
    REQUIRE(radius_at(path, 0.0) == 8.0);
    REQUIRE(radius_at(path, 4.0) == Approx(8.0 + 2.0 + 0.2 * 8.0));
    REQUIRE(radius_at(path, -3.0) == 8.0);
    REQUIRE(state_at(path, 3.0).position == Vec3{1, 6, 0});
}

TEST_CASE("geometry: approach_acceleration never passes its target", "[geometry][path]") {
    const double dt = 0.05;
    REQUIRE(approach_acceleration({3, 0, 0}, {3, 0, 0}, 2.0, dt) == Vec3{});
    const Vec3 far = approach_acceleration({10, 0, 0}, {0, 0, 0}, 1.7, dt);
    REQUIRE(far.x == Approx(-1.7));
    REQUIRE(far.y == 0.0);
    // Within reach of one period: lands exactly, with a smaller acceleration.
    const Vec3 v{0.03, -0.04, 0.0};
    const Vec3 near = approach_acceleration(v, {}, 1.7, dt);
    REQUIRE(length(near) < 1.7);
    REQUIRE(length(v + near * dt) < 1e-15);
    Rng rng(5);
    for (int i = 0; i < 200; ++i) {
        const Vec3 from = rng.box(5.0);
        const Vec3 to = rng.box(5.0);
        const double rate = rng.range(0.1, 3.0);
        const Vec3 acc = approach_acceleration(from, to, rate, dt);
        REQUIRE(length(acc) <= rate * (1 + 1e-12));
        REQUIRE(length(from + acc * dt - to) <= length(from - to) + 1e-12);
        // Straight: the remaining difference is parallel to the original one.
        REQUIRE(length(cross(from + acc * dt - to, from - to)) < 1e-9);
    }
}

TEST_CASE("geometry: contingency path is the order timeline", "[geometry][path]") {
    const double dt = 0.05;
    const std::array<Vec3, 2> in_flight{Vec3{1.0, 0, 0}, Vec3{0, -1.5, 0}};
    PlanStart start;
    start.position = {10, 20, 30};
    start.velocity = {5, 0, -2};
    start.in_flight = in_flight;
    start.dt = dt;
    start.radius = 3.3;

    const PathState commit = commit_start(start);
    REQUIRE(commit.velocity.x == Approx(5.05));
    REQUIRE(commit.velocity.y == Approx(-0.075));

    const Vec3 acc{0.5, 1.0, -1.0};
    const Vec3 rest{1, 1, 0};
    const double hold = 0.05 + 0.2;
    const double brake = 1.7;
    const Path path = contingency_path(start, acc, hold, rest, brake);
    REQUIRE(path.count == 5);
    REQUIRE(path.radius == 3.3);
    REQUIRE(path.growth == 0.0);
    REQUIRE(path.position == start.position);
    REQUIRE(path.velocity == start.velocity);
    // The commit starts where commit_start says, bit for bit.
    const PathState at_commit = state_at(path, 2 * dt);
    REQUIRE(length(at_commit.position - commit.position) < 1e-12);
    REQUIRE(length(at_commit.velocity - commit.velocity) < 1e-12);

    // The timeline of guidance.h, seconds since the order took hold (after the in-flight
    // orders): accelerate for the commit, hold until expiry (plus response delay), then null
    // the velocity relative to the rest velocity at the fallback brake.
    const Vec3 reached = commit.velocity + acc * dt;
    const double expiry = dt + hold;
    const double brake_time = length(reached - rest) / brake;
    const auto reference = [&](double s) {
        if (s < dt) return commit.velocity + acc * s;
        if (s < expiry) return reached;
        const double b = s - expiry;
        if (b >= brake_time) return rest;
        return reached - normalized(reached - rest) * (brake * b);
    };
    for (double s = 0; s < expiry + brake_time + 1.0; s += 0.0137) {
        REQUIRE(length(state_at(path, 2 * dt + s).velocity - reference(s)) < 1e-12);
    }
    REQUIRE(path.rest_time == Approx(2 * dt + expiry + brake_time));
    REQUIRE(length(state_at(path, path.rest_time + 50.0).velocity - rest) < 1e-13);

    // A braking candidate has no hold: the brake follows the commit at once.
    const Vec3 stop_acc = approach_acceleration(commit.velocity, rest, brake, dt);
    const Path stop = contingency_path(start, stop_acc, 0.0, rest, brake);
    REQUIRE(stop.count == 4);
    // Constant deceleration from the commit on.
    const double stop_time = length(commit.velocity - rest) / brake;
    REQUIRE(stop.rest_time == Approx(2 * dt + stop_time));

    // Already at rest: nothing but the commit and the hold.
    PlanStart still;
    still.dt = dt;
    still.radius = 1.0;
    const Path idle = contingency_path(still, Vec3{}, 0.1, Vec3{}, brake);
    REQUIRE(idle.count == 2);
    REQUIRE(state_at(idle, 10.0).position == Vec3{});
}

TEST_CASE("geometry: intent path ramps straight to the intent velocity", "[geometry][path]") {
    PlanStart start;
    start.position = {0, 0, 0};
    start.velocity = {3, 0, 0};
    start.dt = 0.05;
    start.radius = 2.0;
    const Vec3 acc{0, 1.8, 0};
    const Vec3 intent{0, 6, 0};
    const Path path = intent_path(start, acc, intent, 1.8);
    REQUIRE(path.count == 2);
    const Vec3 reached = start.velocity + acc * 0.05;
    REQUIRE(path.rest_time == Approx(0.05 + length(intent - reached) / 1.8));
    REQUIRE(length(state_at(path, path.rest_time).velocity - intent) < 1e-13);
    REQUIRE(length(state_at(path, path.rest_time + 9.0).velocity - intent) < 1e-13);
    // Straight in velocity space: every velocity on the ramp lies on the segment.
    for (double t = 0.05; t < path.rest_time; t += 0.1) {
        const Vec3 v = state_at(path, t).velocity;
        REQUIRE(length(cross(v - reached, intent - reached)) < 1e-9);
    }
    // Intent already reached after the commit.
    const Path flat = intent_path(start, Vec3{}, start.velocity, 1.8);
    REQUIRE(flat.count == 1);
}

TEST_CASE("geometry: an intent with a stop ends on its target", "[geometry][path]") {
    PlanStart start;
    start.position = {0, 0, 0};
    start.velocity = {0, 10, 0};
    start.dt = 0.05;
    start.radius = 2.0;
    IntentStop stop;
    stop.active = true;
    stop.position = {0, 100, 0};
    stop.brake = 1.2;

    // Aimed at the target: hold for as long as leaves room to brake, then brake onto it.
    double brake_begin = 0;
    const Path path = intent_path(start, Vec3{}, Vec3{0, 10, 0}, 1.8, stop, &brake_begin);
    REQUIRE(path.count == 3);  // commit, hold, brake
    const double braking = 10.0 * 10.0 / (2 * 1.2);
    REQUIRE(brake_begin == Approx((100.0 - braking) / 10.0));
    REQUIRE(path.rest_time == Approx(brake_begin + 10.0 / 1.2));
    REQUIRE(length(state_at(path, path.rest_time).velocity) < 1e-12);
    REQUIRE(length(state_at(path, path.rest_time + 5.0).position - stop.position) < 1e-9);
    // Before the brake begins it is the path without a stop.
    const Path plain = intent_path(start, Vec3{}, Vec3{0, 10, 0}, 1.8);
    for (double t = 0.0; t < brake_begin; t += 0.37) {
        REQUIRE(length(state_at(path, t).position - state_at(plain, t).position) < 1e-9);
    }
    double none = 0;
    intent_path(start, Vec3{}, Vec3{0, 10, 0}, 1.8, IntentStop{}, &none);
    REQUIRE(none == infinity);

    // Too close to stop in the room that is left: brake at once, and overrun.
    stop.position = {0, 20, 0};
    const Path late = intent_path(start, Vec3{}, Vec3{0, 10, 0}, 1.8, stop, &brake_begin);
    REQUIRE(brake_begin == Approx(0.05));
    REQUIRE(state_at(late, late.rest_time).position.y == Approx(0.5 + braking));

    // Aimed elsewhere: as long as the way that is left, straight on.
    stop.position = {60, 80, 0};
    const Path aside = intent_path(start, Vec3{}, Vec3{0, 10, 0}, 1.8, stop);
    const Vec3 end = state_at(aside, aside.rest_time).position;
    REQUIRE(std::fabs(end.x) < 1e-12);
    REQUIRE(end.y == Approx(0.5 + length(Vec3{60, 79.5, 0})));

    // A moving target: the stop ends at the target's velocity.
    stop.position = {0, 100, 0};
    stop.velocity = {0, 2, 0};
    const Path chase = intent_path(start, Vec3{}, Vec3{0, 10, 0}, 1.8, stop);
    REQUIRE(length(state_at(chase, chase.rest_time).velocity - stop.velocity) < 1e-12);
    REQUIRE(state_at(chase, chase.rest_time).position.y ==
            Approx(100.0 + 2.0 * chase.rest_time).margin(0.6));

    // Already at the target's velocity: nothing to add.
    const Path with = intent_path(start, Vec3{}, Vec3{0, 2, 0}, 1.8, stop);
    const Path without = intent_path(start, Vec3{}, Vec3{0, 2, 0}, 1.8);
    REQUIRE(with.count == without.count);
}

TEST_CASE("geometry: hold path rides the slot, then brakes", "[geometry][path]") {
    AgentView agent = make_agent({0, 0, 0}, {0, 0, 0});
    agent.arm = {0.5, 0, 0};
    agent.target.position = {100, 0, 0};
    agent.target.velocity = {0, 4, 0};
    const Vec3 rest{0, 1, 0};
    const Path path = hold_path(agent, 0.75, 0.3, rest, 1.5);
    REQUIRE(path.position == Vec3{99.5, 0, 0});
    REQUIRE(path.velocity == Vec3{0, 4, 0});
    REQUIRE(path.radius == Approx(3.3 + 0.75));
    REQUIRE(path.count == 2);
    REQUIRE(state_at(path, 0.3).position.y == Approx(1.2));
    REQUIRE(path.rest_time == Approx(0.3 + 3.0 / 1.5));
    REQUIRE(length(state_at(path, 5.0).velocity - rest) < 1e-13);
    // Riding a slot that moves at the rest velocity never brakes.
    const Path steady = hold_path(agent, 0.75, 0.0, agent.target.velocity, 1.5);
    REQUIRE(steady.count == 0);
}

TEST_CASE("geometry: the remainder of a plan is the plan, later", "[geometry][path]") {
    const double dt = 0.05;
    const Config config{};
    Rng rng(77);
    for (int trial = 0; trial < 60; ++trial) {
        const std::uint32_t latency = rng.below(static_cast<std::uint32_t>(max_latency_ticks) + 1);
        std::array<Vec3, max_latency_ticks> flying{};
        for (auto& f : flying) f = rng.box(1.8);
        PlanStart start;
        start.position = rng.box(100.0);
        start.velocity = rng.box(8.0);
        start.in_flight = std::span<const Vec3>(flying.data(), latency);
        start.dt = dt;
        start.radius = 3.3;
        const Vec3 rest = rng.box(2.0);
        const double brake = rng.range(0.4, 1.7);
        const bool stop = trial % 3 == 0;
        const std::uint32_t grace = 1 + rng.below(2);
        const double response = rng.below(2) == 0 ? 0.0 : rng.range(0.01, 0.3);

        const Tick tick0 = 1000;
        AgentMemory memory;
        memory.has_plan = true;
        memory.plan_tick = tick0;
        memory.schedule_count = static_cast<std::uint8_t>(latency + 1);
        for (std::uint32_t k = 0; k < latency; ++k) memory.schedule[k] = flying[k];
        memory.rest_velocity = rest;
        memory.fallback_brake = brake;

        Path plan;
        if (stop) {
            const Vec3 acc =
                approach_acceleration(commit_start(start).velocity, rest, brake, dt);
            plan = contingency_path(start, acc, 0.0, rest, brake);
            memory.order = OrderKind::Stop;
            memory.schedule[latency] = acc;
            memory.brake_tick = tick0;  // irrelevant for a Stop plan
            memory.response_delay = response;
        } else {
            const Vec3 acc = rng.box(1.0);
            plan = contingency_path(start, acc, grace * dt + response, rest, brake);
            memory.order = OrderKind::Velocity;
            memory.schedule[latency] = acc;
            // As commit_plan writes it: Guidance::valid_until_tick, which the pilot counts
            // from receipt. The latency is in the schedule, not in the brake tick.
            memory.brake_tick = tick0 + 1 + grace;
            memory.response_delay = response;
        }

        for (std::uint32_t later = 0; later < 12; ++later) {
            const double shift = later * dt;
            const PathState now = state_at(plan, shift);
            AgentView agent = make_agent(now.position, now.velocity);
            agent.rest_velocity = rest;
            const Path rem = remainder_path(agent, memory, tick0 + later, dt, config);
            REQUIRE(rem.radius == 3.3);
            REQUIRE(rem.count <= max_path_segments);
            for (double t = 0; t < plan.rest_time + 2.0; t += 0.0731) {
                const PathState expect = state_at(plan, shift + t);
                const PathState got = state_at(rem, t);
                REQUIRE(length(got.position - expect.position) < 1e-9);
                REQUIRE(length(got.velocity - expect.velocity) < 1e-9);
            }
            // It ends at the rest velocity.
            REQUIRE(length(state_at(rem, rem.rest_time).velocity - rest) < 1e-12);
        }
    }
}

TEST_CASE("geometry: remainder paths without a plan, holding and unguided", "[geometry][path]") {
    const double dt = 0.05;
    Config config{};
    config.safety.uncontrolled_uncertainty = 0.25;
    AgentMemory memory;

    SECTION("no plan: brake now to the agent's rest velocity") {
        AgentView agent = make_agent({1, 2, 3}, {8, 0, 0});
        agent.rest_velocity = {0, 0, 0};
        const Path path = remainder_path(agent, memory, 5, dt, config);
        REQUIRE(path.count == 1);
        REQUIRE(path.rest_time == Approx(8.0 / 1.7));
        REQUIRE(state_at(path, 100.0).position.x == Approx(1.0 + 64.0 / (2 * 1.7)));
        REQUIRE(path.growth == 0.0);
        const Path intent = remainder_intent(agent, memory, 5, dt, config);
        REQUIRE(intent.count == 1);
        REQUIRE(intent.rest_time == path.rest_time);
        REQUIRE(state_at(intent, 3.0).position == state_at(path, 3.0).position);
    }
    SECTION("unguided: constant velocity with growing radius") {
        AgentView agent = make_agent({1, 2, 3}, {8, 0, 0});
        agent.guided = false;
        memory.has_plan = true;  // stale memory must not matter
        const Path path = remainder_path(agent, memory, 5, dt, config);
        REQUIRE(path.count == 0);
        REQUIRE(path.growth == 0.25);
        REQUIRE(path.growth2 == 0.0);
        REQUIRE(path.radius == 3.3);
        REQUIRE(state_at(path, 2.0).position == Vec3{17, 2, 3});
        const Path intent = remainder_intent(agent, memory, 5, dt, config);
        REQUIRE(intent.growth == 0.25);
        REQUIRE(intent.count == 0);
    }
    SECTION("holding: the ball on its slot") {
        AgentView agent = make_agent({50.2, 0, 0}, {0.01, 0, 0});
        agent.arm = {0, 0, 1};
        agent.target.position = {50, 0, 1};
        agent.target.velocity = {0, 0, 0};
        memory.has_plan = true;
        memory.order = OrderKind::Hold;
        memory.holding = true;
        agent.target.status = Status::Valid;
        agent.target.has_goal = true;
        memory.plan_tick = 10;
        memory.brake_tick = 12;
        memory.response_delay = 0.1;
        memory.hold_allowance = 0.75;
        memory.rest_velocity = {0, 0, 0};
        memory.fallback_brake = 1.7;
        const Path path = remainder_path(agent, memory, 11, dt, config);
        REQUIRE(path.position == Vec3{50, 0, 0});
        REQUIRE(path.radius == Approx(4.05));
        REQUIRE(path.rest_time == Approx(dt + 0.1));  // the hold; no brake is needed
        const Path intent = remainder_intent(agent, memory, 11, dt, config);
        REQUIRE(intent.position == Vec3{50, 0, 0});
        REQUIRE(intent.radius == Approx(4.05));
        REQUIRE(intent.count == 0);
        // Long after the brake tick the hold is over, not negative.
        const Path late = remainder_path(agent, memory, 500, dt, config);
        REQUIRE(late.count == 0);
        // Once the slot is no longer the one it was certified on (a new leg cleared the
        // holding latch, or the target is lost) the plan is flown out from where the body is,
        // still as the larger ball.
        memory.holding = false;
        const Path moved = remainder_path(agent, memory, 11, dt, config);
        REQUIRE(moved.position == Vec3{50.2, 0, 0});
        REQUIRE(moved.velocity == Vec3{0.01, 0, 0});
        REQUIRE(moved.radius == Approx(4.05));
        memory.holding = true;
        agent.target.status = Status::MissingTarget;
        REQUIRE(remainder_path(agent, memory, 11, dt, config).position == Vec3{50.2, 0, 0});
        REQUIRE(remainder_intent(agent, memory, 11, dt, config).position == Vec3{50.2, 0, 0});
    }
    SECTION("an overdue plan brakes from the realised velocity at once") {
        AgentView agent = make_agent({0, 0, 0}, {6, 0, 0});
        memory.has_plan = true;
        memory.order = OrderKind::Velocity;
        memory.plan_tick = 10;
        memory.brake_tick = 12;
        memory.schedule_count = 1;
        memory.schedule[0] = {1, 0, 0};
        memory.rest_velocity = {0, 0, 0};
        memory.fallback_brake = 1.5;
        const Path path = remainder_path(agent, memory, 40, dt, config);
        REQUIRE(path.count == 1);
        REQUIRE(path.rest_time == Approx(4.0));
    }
    SECTION("remaining intent ramps from the realised velocity") {
        AgentView agent = make_agent({0, 0, 0}, {6, 0, 0});
        memory.has_plan = true;
        memory.order = OrderKind::Velocity;
        memory.intent_velocity = {6, 3.6, 0};
        const Path intent = remainder_intent(agent, memory, 11, dt, config);
        REQUIRE(intent.count == 1);
        REQUIRE(intent.rest_time == Approx(2.0));
        REQUIRE(length(state_at(intent, 2.0).velocity - memory.intent_velocity) < 1e-13);
        REQUIRE(intent.radius == 3.3);
    }
}

// --- sweep.h primitives ---------------------------------------------------------------------

TEST_CASE("geometry: chord_closest", "[geometry][sweep]") {
    // Interior.
    ChordClosest c = chord_closest({-1, 2, 0}, {3, 2, 0});
    REQUIRE(c.distance == Approx(2.0));
    REQUIRE(c.parameter == Approx(0.25));
    // Clamped at either end.
    c = chord_closest({1, 1, 0}, {5, 1, 0});
    REQUIRE(c.parameter == 0.0);
    REQUIRE(c.distance == Approx(std::sqrt(2.0)));
    c = chord_closest({-5, 1, 0}, {-1, 1, 0});
    REQUIRE(c.parameter == 1.0);
    REQUIRE(c.distance == Approx(std::sqrt(2.0)));
    // Degenerate chord, and one through the origin.
    c = chord_closest({0, 3, 4}, {0, 3, 4});
    REQUIRE(c.distance == 5.0);
    REQUIRE(c.parameter == 0.0);
    c = chord_closest({-1, 0, 0}, {1, 0, 0});
    REQUIRE(c.distance == 0.0);
    c = chord_closest({}, {});
    REQUIRE(c.distance == 0.0);
    // Mirror images agree exactly; brute force agrees.
    Rng rng(3);
    for (int i = 0; i < 500; ++i) {
        const Vec3 r0 = rng.box(20);
        const Vec3 r1 = rng.box(20);
        const ChordClosest p = chord_closest(r0, r1);
        const ChordClosest m = chord_closest(-r0, -r1);
        REQUIRE(same_bits(p.distance, m.distance));
        REQUIRE(same_bits(p.parameter, m.parameter));
        double brute = infinity;
        for (int k = 0; k <= 1000; ++k) {
            const double d = length(r0 + (r1 - r0) * (k / 1000.0));
            if (d < brute) brute = d;
        }
        REQUIRE(p.distance <= brute + 1e-12);
        REQUIRE(p.distance >= brute - 0.05);
    }
}

TEST_CASE("geometry: linear_approach", "[geometry][sweep]") {
    // Passing: closest at t = 5, distance 3.
    LinearApproach l = linear_approach({-10, 3, 0}, {2, 0, 0}, 0.0, infinity);
    REQUIRE(l.time == Approx(5.0));
    REQUIRE(l.distance == Approx(3.0));
    // Interval ends before the closest approach, or starts after it.
    l = linear_approach({-10, 3, 0}, {2, 0, 0}, 0.0, 2.0);
    REQUIRE(l.time == 2.0);
    REQUIRE(l.distance == Approx(std::sqrt(36.0 + 9.0)));
    l = linear_approach({-10, 3, 0}, {2, 0, 0}, 7.0, infinity);
    REQUIRE(l.time == 7.0);
    REQUIRE(l.distance == Approx(5.0));
    // Separating from the start.
    l = linear_approach({1, 0, 0}, {1, 0, 0}, 0.0, infinity);
    REQUIRE(l.time == 0.0);
    REQUIRE(l.distance == 1.0);
    // No relative motion, for ever.
    l = linear_approach({0, 4, 3}, {}, 0.0, infinity);
    REQUIRE(l.time == 0.0);
    REQUIRE(l.distance == 5.0);
    l = linear_approach({0, 4, 3}, {}, 2.0, infinity);
    REQUIRE(l.time == 2.0);
    REQUIRE(l.distance == 5.0);
    // Coincident and head-on.
    l = linear_approach({}, {}, 0.0, 10.0);
    REQUIRE(l.distance == 0.0);
    l = linear_approach({-8, 0, 0}, {4, 0, 0}, 0.0, 10.0);
    REQUIRE(l.time == Approx(2.0));
    REQUIRE(l.distance == Approx(0.0).margin(1e-12));
    // A single instant.
    l = linear_approach({-10, 3, 0}, {2, 0, 0}, 1.0, 1.0);
    REQUIRE(l.time == 1.0);
    REQUIRE(l.distance == Approx(std::sqrt(64.0 + 9.0)));
    // A creeping approach that takes longer than any finite time still reports a finite,
    // conservative distance.
    l = linear_approach({-1e200, 3, 0}, {1e-120, 0, 0}, 0.0, infinity);
    REQUIRE(l.time == infinity);
    REQUIRE(l.distance == Approx(3.0));
}

// --- sweep ----------------------------------------------------------------------------------

TEST_CASE("geometry: sweep of unaccelerated bodies is exact", "[geometry][sweep]") {
    const Path a = constant_velocity_path({-10, 3, 0}, {2, 0, 0}, 1.0, 0, 0);
    const Path b = constant_velocity_path({0, 0, 0}, {0, 0, 0}, 0.5, 0, 0);
    Clearance c = sweep(a, b, 0.0, infinity, 1.0, tolerance);
    REQUIRE(c.gap == Approx(1.5));
    REQUIRE(c.time == Approx(5.0));
    REQUIRE(c.closing_speed == Approx(0.0).margin(1e-9));
    REQUIRE(c.clear);
    REQUIRE(c.violation_time == infinity);

    // Required 2 m: lost when the centres are 3.5 m apart, sqrt(3.5^2 - 3^2) m before abeam.
    c = sweep(a, b, 0.0, infinity, 2.0, tolerance);
    REQUIRE(c.gap == Approx(1.5));
    REQUIRE_FALSE(c.clear);
    REQUIRE(c.violation_time == Approx(5.0 - std::sqrt(3.25) / 2.0));
    // Already lost at the start of the interval.
    c = sweep(a, b, 4.9, infinity, 2.0, tolerance);
    REQUIRE(c.violation_time == 4.9);

    // Cut short: still closing at the end of the interval.
    c = sweep(a, b, 0.0, 2.0, 1.0, tolerance);
    REQUIRE(c.time == 2.0);
    REQUIRE(c.gap == Approx(std::sqrt(45.0) - 1.5));
    REQUIRE(c.closing_speed == Approx(2.0 * 6.0 / std::sqrt(45.0)));

    // Starting later: already separating.
    c = sweep(a, b, 7.0, infinity, 1.0, tolerance);
    REQUIRE(c.time == 7.0);
    REQUIRE(c.gap == Approx(3.5));
    REQUIRE(c.closing_speed == 0.0);

    // A single instant.
    c = sweep(a, b, 5.0, 5.0, 1.0, tolerance);
    REQUIRE(c.time == 5.0);
    REQUIRE(c.gap == Approx(1.5));
}

TEST_CASE("geometry: coincident centres and zero relative motion", "[geometry][sweep]") {
    const Path a = constant_velocity_path({5, 5, 5}, {1, 2, 3}, 3.3, 0, 0);
    const Path b = constant_velocity_path({5, 5, 5}, {1, 2, 3}, 3.3, 0, 0);
    Clearance c = sweep(a, b, 0.0, infinity, 1.5, tolerance);
    REQUIRE(c.gap == -6.6);
    REQUIRE(c.time == 0.0);
    REQUIRE(c.closing_speed == 0.0);
    REQUIRE_FALSE(c.clear);
    REQUIRE(c.violation_time == 0.0);
    REQUIRE(std::isfinite(c.gap));

    // Coincident now, flying apart.
    const Path d = constant_velocity_path({5, 5, 5}, {2, 2, 3}, 3.3, 0, 0);
    c = sweep(a, d, 0.0, infinity, 1.5, tolerance);
    REQUIRE(c.gap == -6.6);
    REQUIRE(c.time == 0.0);

    // Passing through each other later: closing speed at the coincident instant is the
    // relative speed.
    const Path e = constant_velocity_path({15, 5, 5}, {-4, 2, 3}, 3.3, 0, 0);
    c = sweep(a, e, 0.0, infinity, 1.5, tolerance);
    REQUIRE(c.gap == Approx(-6.6).margin(1e-9));
    REQUIRE(c.time == Approx(2.0));

    // Same motion, apart: the gap is the same for ever, also with identical accelerations.
    Path f = constant_velocity_path({0, 0, 0}, {3, 0, 0}, 1.0, 0, 0);
    Path g = constant_velocity_path({0, 10, 0}, {3, 0, 0}, 1.0, 0, 0);
    REQUIRE(append(f, 2.0, {0, 0, 1.5}));
    REQUIRE(append(g, 2.0, {0, 0, 1.5}));
    REQUIRE(append(f, 3.0, {-1, 0, 0}));
    REQUIRE(append(g, 3.0, {-1, 0, 0}));
    c = sweep(f, g, 0.0, infinity, 7.9, tolerance);
    REQUIRE(c.gap == Approx(8.0).margin(1e-9));
    REQUIRE(c.clear);
    c = sweep(f, g, 0.0, infinity, infinity, tolerance);
    REQUIRE(c.gap == Approx(8.0).margin(1e-9));
    REQUIRE_FALSE(c.clear);
}

TEST_CASE("geometry: two brake-outs to the same rest velocity stay apart for ever",
          "[geometry][sweep]") {
    // Velocities after a brake agree with the rest velocity only to rounding; an infinite
    // sweep must not turn that residue into a meeting a long time from now.
    Rng rng(2024);
    for (int trial = 0; trial < 200; ++trial) {
        const Vec3 rest = rng.box(20.0);
        PlanStart sa;
        sa.position = rng.box(10.0);
        sa.velocity = rest + rng.box(13.0);
        sa.dt = 0.05;
        sa.radius = 3.3;
        PlanStart sb = sa;
        sb.position = sa.position + normalized(rng.box(1.0) + Vec3{0.1, 0.2, 0.3}) * 400.0;
        sb.velocity = rest + rng.box(13.0);
        const Path a = contingency_path(sa, rng.box(1.0), 0.05, rest, 1.7);
        const Path b = contingency_path(sb, rng.box(1.0), 0.05, rest, 1.3);
        const Clearance c = sweep(a, b, 0.0, infinity, 1.5, tolerance);
        const double later = (a.rest_time > b.rest_time ? a.rest_time : b.rest_time);
        const double truth = brute_minimum(a, b, 0.0, later + 1.0, 4000);
        REQUIRE(c.gap <= truth + 1e-9);
        REQUIRE(c.clear);
        REQUIRE(c.gap > 100.0);
        REQUIRE(c.time <= later + 1e-6);
    }
}

TEST_CASE("geometry: sweep is conservative and tight against dense sampling",
          "[geometry][sweep][property]") {
    Rng rng(20261229);
    int violations = 0;
    int clears = 0;
    for (int trial = 0; trial < 400; ++trial) {
        const bool growing = trial % 4 == 3;
        const double spread = trial % 2 == 0 ? 15.0 : 60.0;
        const Path a = random_path(rng, spread, growing);
        const Path b = random_path(rng, spread, growing);
        const double t_begin = rng.below(3) == 0 ? rng.range(0.0, 4.0) : 0.0;
        const double t_end = t_begin + rng.range(0.5, 30.0);
        const double truth = brute_minimum(a, b, t_begin, t_end);
        CAPTURE(trial, truth, t_begin, t_end);

        // The minimum itself, to tolerance.
        const Clearance exact = sweep(a, b, t_begin, t_end, infinity, tolerance);
        REQUIRE(exact.gap <= truth + 1e-9);            // never overstates
        REQUIRE(exact.gap >= truth - tolerance - 1e-6);  // and is tight
        REQUIRE_FALSE(exact.clear);
        REQUIRE(exact.time >= t_begin);
        REQUIRE(exact.time <= t_end + 1e-9);
        REQUIRE(exact.closing_speed >= 0.0);
        // The reported time is where the gap is (nearly) attained.
        REQUIRE(gap_at(a, b, exact.time) <= truth + 0.5);

        // With a requirement round the true minimum.
        for (const double offset : {-3.0, -0.004, 0.004, 0.5, 3.0}) {
            const double required = truth + offset;
            const Clearance c = sweep(a, b, t_begin, t_end, required, tolerance);
            REQUIRE(c.gap <= truth + 1e-9);
            if (c.clear) {
                ++clears;
                // Conservative: clear is only ever said of a pair that is clear.
                REQUIRE(truth >= required - 1e-9);
                REQUIRE(c.gap >= required);
                REQUIRE(c.violation_time == infinity);
            } else {
                ++violations;
                // Not clear means the gap really is within tolerance of being lost.
                REQUIRE(truth < required + tolerance + 1e-6);
                REQUIRE(c.gap < required);
                REQUIRE(c.gap >= truth - tolerance - 1e-6);
                REQUIRE(c.violation_time >= t_begin);
                REQUIRE(c.violation_time <= t_end);
                // Before the first violation the required gap was really there.
                for (int k = 0; k < 50 && c.violation_time > t_begin; ++k) {
                    const double t = t_begin + (c.violation_time - t_begin) * (k / 50.0);
                    REQUIRE(gap_at(a, b, t) >= required - 1e-7);
                }
            }
            if (offset <= -0.01) REQUIRE(c.clear);
            if (offset >= 0.01) REQUIRE_FALSE(c.clear);
        }
    }
    REQUIRE(violations > 400);
    REQUIRE(clears > 400);
}

TEST_CASE("geometry: projected_gap is a lower bound, and exact for a pair that parts",
          "[geometry][sweep]") {
    Rng rng(4711);
    int useful = 0;
    for (int run = 0; run < 2000; ++run) {
        const Path a = random_path(rng, 20.0, false);
        const Path b = random_path(rng, 20.0, false);
        const double t_end = rng.range(0.0, 12.0);
        const double bound = projected_gap(a, b, t_end);
        double least = infinity;
        for (int k = 0; k <= 1000; ++k) {
            least = std::fmin(least, gap_at(a, b, t_end * k / 1000.0));
        }
        REQUIRE(bound <= least + 1e-9);
        REQUIRE(projected_gap(b, a, t_end) == Approx(bound).margin(1e-9));
        useful += bound > least - 0.01;
    }
    CHECK(useful > 100);  // not a bound that is never near

    // Side by side at rest, one leaves at 2 m/s^2 for a tick and brakes back to rest. The gap
    // never falls below the present one; sweep() cannot say so to better than its tolerance.
    Path stay;
    stay.radius = 3.3;
    Path leave = stay;
    leave.position = {8.1102, 0, 0};
    REQUIRE(append(leave, 0.1, {2.0, 0, 0}));
    REQUIRE(append(leave, 0.1, {-2.0, 0, 0}));
    CHECK(projected_gap(leave, stay, 5.0) == Approx(1.5102).epsilon(1e-12));
    // The other way it closes by 2 cm, and the bound says that as well.
    Path close = stay;
    close.position = leave.position;
    REQUIRE(append(close, 0.1, {-2.0, 0, 0}));
    REQUIRE(append(close, 0.1, {2.0, 0, 0}));
    CHECK(projected_gap(close, stay, 5.0) == Approx(1.5102 - 0.02).epsilon(1e-9));
    // A turn inside a piece: 1 m/s towards, braked and driven back at 2 m/s^2, 0.25 m deep.
    Path turn = stay;
    turn.position = leave.position;
    turn.velocity = {-1, 0, 0};
    REQUIRE(append(turn, 2.0, {2.0, 0, 0}));
    CHECK(projected_gap(turn, stay, 2.0) == Approx(1.5102 - 0.25).epsilon(1e-9));

    // What it does not cover it does not vouch for.
    Path grows = stay;
    grows.growth = 0.1;
    CHECK(projected_gap(leave, grows, 5.0) == -infinity);
    CHECK(projected_gap(stay, stay, 5.0) == -infinity);
    CHECK(projected_gap(leave, stay, infinity) == -infinity);
}

TEST_CASE("geometry: sweep to infinity agrees with a long finite sweep",
          "[geometry][sweep][property]") {
    Rng rng(99);
    for (int trial = 0; trial < 200; ++trial) {
        const Path a = random_path(rng, 30.0, false);
        const Path b = random_path(rng, 30.0, false);
        const Clearance forever = sweep(a, b, 0.0, infinity, infinity, tolerance);
        // Closest approach of the tails is at most a few seconds past the later rest time
        // for these speeds and distances; 1e4 s covers it by far.
        const Clearance finite = sweep(a, b, 0.0, 1e4, infinity, tolerance);
        REQUIRE(forever.gap <= finite.gap + 1e-9);
        const double later = a.rest_time > b.rest_time ? a.rest_time : b.rest_time;
        const double truth = brute_minimum(a, b, 0.0, later + 400.0, 40000);
        REQUIRE(forever.gap <= truth + 1e-9);
        REQUIRE(forever.gap >= truth - tolerance - 1e-6);
        REQUIRE(std::isfinite(forever.time));
    }
}

TEST_CASE("geometry: swapping the bodies gives exactly the same result",
          "[geometry][sweep][property]") {
    Rng rng(4242);
    for (int trial = 0; trial < 300; ++trial) {
        const Path a = random_path(rng, 25.0, trial % 3 == 0);
        const Path b = random_path(rng, 25.0, trial % 3 == 0);
        const double t_end = trial % 5 == 0 && a.growth == 0.0 && b.growth == 0.0
                                 ? infinity
                                 : rng.range(1.0, 40.0);
        for (const double required : {1.0, 10.0, infinity}) {
            require_identical(sweep(a, b, 0.0, t_end, required, tolerance),
                              sweep(b, a, 0.0, t_end, required, tolerance));
        }
        // Deterministic: the same call twice.
        require_identical(sweep(a, b, 0.0, t_end, 5.0, tolerance),
                          sweep(a, b, 0.0, t_end, 5.0, tolerance));
    }
}

TEST_CASE("geometry: sweep is unaffected by a common origin shift and frame velocity",
          "[geometry][sweep][property]") {
    Rng rng(808);
    for (int trial = 0; trial < 100; ++trial) {
        Path a = random_path(rng, 25.0, false);
        Path b = random_path(rng, 25.0, false);
        const Clearance base = sweep(a, b, 0.0, 30.0, infinity, tolerance);
        const Vec3 shift{1e5, -2e5, 5e4};
        const Vec3 drift{30, -20, 10};
        a.position = a.position + shift;
        b.position = b.position + shift;
        a.velocity = a.velocity + drift;
        b.velocity = b.velocity + drift;
        const Clearance moved = sweep(a, b, 0.0, 30.0, infinity, tolerance);
        // Both are within tolerance of the same true minimum.
        REQUIRE(std::fabs(moved.gap - base.gap) <= tolerance + 1e-6);
    }
}

TEST_CASE("geometry: growing keep-outs", "[geometry][sweep]") {
    // A traffic contact crossing ahead; its radius grows at 0.5 m/s.
    const Path agent = constant_velocity_path({0, 0, 0}, {0, 10, 0}, 3.3, 0, 0);
    const Path traffic = constant_velocity_path({-80, 120, 0}, {10, 0, 0}, 8.0, 0.5, 0.0);
    const double truth = brute_minimum(agent, traffic, 0.0, 40.0);
    const Clearance c = sweep(agent, traffic, 0.0, 40.0, infinity, tolerance);
    REQUIRE(c.gap <= truth + 1e-9);
    REQUIRE(c.gap >= truth - tolerance - 1e-6);
    // A pair that is clear over the horizon is called clear in spite of the radius the
    // contact will have much later.
    const Path far = constant_velocity_path({-80, 400, 0}, {10, 0, 0}, 8.0, 0.5, 0.0);
    const double far_truth = brute_minimum(agent, far, 0.0, 20.0);
    const Clearance d = sweep(agent, far, 0.0, 20.0, far_truth - 0.1, tolerance);
    REQUIRE(d.clear);
    // For ever, a growing keep-out reaches everything: honest and not clear.
    const Clearance e = sweep(agent, far, 0.0, infinity, 1.0, tolerance);
    REQUIRE_FALSE(e.clear);
    REQUIRE(e.gap == -infinity);
    // Quadratic growth.
    const Path wide = constant_velocity_path({-80, 120, 0}, {10, 0, 0}, 8.0, 0.1, 0.4);
    const double wide_truth = brute_minimum(agent, wide, 0.0, 15.0);
    const Clearance f = sweep(agent, wide, 0.0, 15.0, infinity, tolerance);
    REQUIRE(f.gap <= wide_truth + 1e-9);
    REQUIRE(f.gap >= wide_truth - tolerance - 1e-6);
}

TEST_CASE("geometry: head-on brake-outs of the school drones", "[geometry][sweep]") {
    // Two drones 200 m apart closing at 13.3 m/s each; each stops in 52 m plus commit.
    PlanStart sa;
    sa.position = {0, -100, 0};
    sa.velocity = {0, 13.3, 0};
    sa.dt = 0.05;
    sa.radius = 3.3;
    PlanStart sb = sa;
    sb.position = {0, 100, 0};
    sb.velocity = {0, -13.3, 0};
    const Path a = contingency_path(sa, Vec3{}, 0.05, Vec3{}, 1.7);
    const Path b = contingency_path(sb, Vec3{}, 0.05, Vec3{}, 1.7);
    const double stop = 13.3 * 0.1 + 13.3 * 13.3 / (2 * 1.7);
    // With a finite requirement the pair is shown clear and the gap is a lower bound only;
    // asking for the minimum itself gives it to tolerance.
    const Clearance c = sweep(a, b, 0.0, infinity, 1.5, tolerance);
    REQUIRE(c.clear);
    REQUIRE(c.gap >= 1.5);
    REQUIRE(c.gap <= 200.0 - 2 * stop - 6.6 + 1e-9);
    const Clearance exact = sweep(a, b, 0.0, infinity, infinity, tolerance);
    REQUIRE(exact.gap <= 200.0 - 2 * stop - 6.6 + 1e-9);
    REQUIRE(exact.gap >= 200.0 - 2 * stop - 6.6 - tolerance);
    REQUIRE(exact.time == Approx(a.rest_time).margin(0.2));
    // 100 m apart they cannot both stop.
    sb.position = {0, 0, 0};
    const Path near = contingency_path(sb, Vec3{}, 0.05, Vec3{}, 1.7);
    const Clearance d = sweep(a, near, 0.0, infinity, 1.5, tolerance);
    REQUIRE_FALSE(d.clear);
    REQUIRE(d.gap == Approx(-6.6).margin(tolerance));
    // Each has 45.95 m to the point where the gap is lost: 0.1 s at speed, then
    // 13.3 t - 0.85 t^2 = 44.62, t = 4.87 s. The reported start may be early, never late.
    REQUIRE(d.violation_time > 4.8);
    REQUIRE(d.violation_time <= 4.972);
    REQUIRE(d.closing_speed >= 0.0);
    REQUIRE(d.closing_speed <= 26.6 + 1e-9);
}

TEST_CASE("geometry: degenerate arguments stay finite and conservative", "[geometry][sweep]") {
    Rng rng(1);
    const Path a = random_path(rng, 10.0, false);
    const Path b = random_path(rng, 10.0, false);
    // Zero and negative tolerances are served at the internal floor.
    const double truth = brute_minimum(a, b, 0.0, 20.0);
    for (const double tol : {0.0, -1.0, 1e-12}) {
        const Clearance c = sweep(a, b, 0.0, 20.0, infinity, tol);
        REQUIRE(c.gap <= truth + 1e-9);
        REQUIRE(c.gap >= truth - 1e-4);
    }
    // An interval that ends before it begins is its first instant.
    const Clearance p = sweep(a, b, 3.0, 1.0, 0.0, tolerance);
    REQUIRE(p.time == 3.0);
    REQUIRE(p.gap == Approx(gap_at(a, b, 3.0)));
    // A negative start is the decision instant.
    require_identical(sweep(a, b, -5.0, 10.0, 2.0, tolerance),
                      sweep(a, b, 0.0, 10.0, 2.0, tolerance));
}

// --- compound proxies -------------------------------------------------------------------------

TEST_CASE("geometry: compound proxies refine the bounding spheres", "[geometry][sweep]") {
    // A dumbbell 20 m long (two spheres of 2 m, bounding sphere 12 m) lying along X, and a
    // small body passing above its middle at 6 m.
    Path bar = constant_velocity_path({0, 0, 0}, {0, 0, 0}, 12.0, 0, 0);
    const std::array<SphereAt, 2> ends{SphereAt{{-10, 0, 0}, 2.0}, SphereAt{{10, 0, 0}, 2.0}};
    Path ball = constant_velocity_path({0, -50, 6}, {0, 5, 0}, 1.0, 0, 0);

    const Clearance bounding = sweep(bar, ball, 0.0, infinity, 1.0, tolerance);
    REQUIRE_FALSE(bounding.clear);
    REQUIRE(bounding.gap == Approx(6.0 - 13.0));

    const Clearance fine = sweep_compound(bar, ends, 0.0, ball, {}, 0.0, 0.0, infinity, 1.0,
                                          tolerance, 0.5);
    REQUIRE(fine.clear);
    REQUIRE(fine.gap == Approx(std::sqrt(136.0) - 3.0));
    REQUIRE(fine.time == Approx(10.0));
    REQUIRE(fine.violation_time == infinity);

    // Mirror image, bit for bit.
    require_identical(fine, sweep_compound(ball, {}, 0.0, bar, ends, 0.0, 0.0, infinity, 1.0,
                                           tolerance, 0.5));

    // No spheres on either side is the plain sweep.
    require_identical(bounding, sweep_compound(bar, {}, 0.0, ball, {}, 0.0, 0.0, infinity, 1.0,
                                               tolerance, 0.5));

    // A spinning bar falls back to its bounding sphere: 0.1 rad/s * 10 m over an endless
    // interval is more than any allowance; over 0.4 s it is 0.4 m and is accepted.
    const Clearance spun = sweep_compound(bar, ends, 0.1, ball, {}, 0.0, 0.0, infinity, 1.0,
                                          tolerance, 0.5);
    require_identical(spun, bounding);
    ball.position = {0, -1, 6};
    const Clearance brief =
        sweep_compound(bar, ends, 0.1, ball, {}, 0.0, 0.0, 0.4, 1.0, tolerance, 0.5);
    REQUIRE(brief.clear);
    const Clearance longer =
        sweep_compound(bar, ends, 0.1, ball, {}, 0.0, 0.0, 0.6, 1.0, tolerance, 0.5);
    REQUIRE_FALSE(longer.clear);
    // The spin sign does not matter.
    require_identical(longer, sweep_compound(bar, ends, -0.1, ball, {}, 0.0, 0.0, 0.6, 1.0,
                                             tolerance, 0.5));

    // Hitting one end is still a conflict, with the first violation of any pair.
    const Path low = constant_velocity_path({10, -50, 2}, {0, 5, 0}, 1.0, 0, 0);
    const Clearance hit = sweep_compound(bar, ends, 0.0, low, {}, 0.0, 0.0, infinity, 1.0,
                                         tolerance, 0.5);
    REQUIRE_FALSE(hit.clear);
    REQUIRE(hit.gap == Approx(2.0 - 3.0));
    REQUIRE(hit.time == Approx(10.0));
    // The gap of 1 m is lost when the centres are 4 m apart: sqrt(16 - 4) m before abeam.
    REQUIRE(hit.violation_time == Approx(10.0 - std::sqrt(12.0) / 5.0));
}

TEST_CASE("geometry: compound sweep equals the minimum over sphere pairs",
          "[geometry][sweep][property]") {
    Rng rng(606);
    for (int trial = 0; trial < 60; ++trial) {
        Path a = random_path(rng, 20.0, false);
        Path b = random_path(rng, 20.0, false);
        std::array<SphereAt, 3> sa{};
        std::array<SphereAt, 2> sb{};
        for (auto& s : sa) s = {rng.box(4.0), rng.range(0.3, 1.5)};
        for (auto& s : sb) s = {rng.box(4.0), rng.range(0.3, 1.5)};
        a.radius = 9.0;  // bounds offset + radius of every sphere
        b.radius = 9.0;
        const double required = rng.range(0.0, 6.0);
        const Clearance c =
            sweep_compound(a, sa, 0.0, b, sb, 0.0, 0.0, 25.0, required, tolerance, 0.5);
        const Clearance mirrored =
            sweep_compound(b, sb, 0.0, a, sa, 0.0, 0.0, 25.0, required, tolerance, 0.5);
        require_identical(c, mirrored);

        double truth = infinity;
        for (const SphereAt& x : sa) {
            for (const SphereAt& y : sb) {
                Path px = a;
                Path py = b;
                px.position = a.position + x.offset;
                px.radius = x.radius;
                py.position = b.position + y.offset;
                py.radius = y.radius;
                const double m = brute_minimum(px, py, 0.0, 25.0, 6000);
                if (m < truth) truth = m;
            }
        }
        REQUIRE(c.gap <= truth + 1e-9);
        if (c.clear) {
            REQUIRE(truth >= required - 1e-9);
        } else {
            REQUIRE(truth < required + tolerance + 1e-6);
            REQUIRE(c.gap >= truth - tolerance - 1e-6);
        }
    }
}

// --- cost -------------------------------------------------------------------------------------

TEST_CASE("geometry: sweeps are cheap enough for the pair loop", "[geometry][sweep]") {
    // 84 agents on a 12 m grid, each with a full contingency (commit, hold, brake); every
    // ordered pair is swept for ever, as the reference sweep of a crowded tick would.
    std::vector<Path> paths;
    Rng rng(7);
    for (int i = 0; i < 84; ++i) {
        PlanStart start;
        start.position = {12.0 * (i % 7), 12.0 * ((i / 7) % 4), 12.0 * (i / 28)};
        start.velocity = Vec3{0, 13.0, 0} + rng.box(0.3);
        start.dt = 0.05;
        start.radius = 3.3;
        paths.push_back(contingency_path(start, rng.box(1.8), 0.05, Vec3{}, 1.7));
    }
    const auto begin = std::chrono::steady_clock::now();
    double checksum = 0;
    std::size_t sweeps = 0;
    std::size_t clear = 0;
    for (int repeat = 0; repeat < 5; ++repeat) {
        for (std::size_t i = 0; i < paths.size(); ++i) {
            for (std::size_t j = 0; j < paths.size(); ++j) {
                if (i == j) continue;
                const Clearance c = sweep(paths[i], paths[j], 0.0, infinity, 1.5, tolerance);
                checksum += c.gap;
                clear += c.clear ? 1 : 0;
                ++sweeps;
            }
        }
    }
    const double seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    REQUIRE(sweeps == 5u * 84u * 83u);
    REQUIRE(std::isfinite(checksum));
    REQUIRE(clear > sweeps / 2);
    WARN("seconds for " << sweeps << " sweeps: " << seconds);
    // About 35,000 sweeps: 0.02 s to 0.04 s optimised, 0.3 s in a Debug build with the address
    // and undefined-behaviour sanitisers on a quiet machine. What this guards is a refinement
    // that has run away (halving without end, or to a tolerance far below the one asked),
    // which costs orders of magnitude, not a slow machine: the ceiling is wide enough that
    // a loaded CI runner or an unoptimised build cannot fail it. What a sweep costs is
    // measured by the benchmark (docs/benchmark.md), not here.
    REQUIRE(seconds < 20.0);
}
