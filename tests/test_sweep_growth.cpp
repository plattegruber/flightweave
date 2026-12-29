// Sweeps against keep-outs that grow fast: Contact::velocity_uncertainty and
// Contact::acceleration_bound are accepted up to 1e12 (checks.h).
//
// The sweep bounded a piece by (smallest centre distance) - (largest radius sum) and charged
// the whole variation of the radius sum across the piece to its slack, so a piece was halved
// until growth * h was inside the tolerance: cost proportional to growth / tolerance, cut
// only by the depth limit of 40 halvings. One agent and one Traffic contact with
// velocity_uncertainty 1e12 did not return from step(); thirty agents and one contact with
// acceleration_bound 20 took seconds per tick.
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "flightweave/flightweave.h"
#include "path.h"
#include "sweep.h"

using namespace flightweave;
using namespace flightweave::detail;

namespace {

constexpr double growth_test_tolerance = 0.005;

struct GrowthRng {
    std::uint64_t state;
    explicit GrowthRng(std::uint64_t seed) : state(seed) {}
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

Path growth_random_path(GrowthRng& rng, double spread) {
    Path path;
    path.position = rng.box(spread);
    path.velocity = rng.box(15.0);
    path.radius = rng.range(0.5, 5.0);
    const std::uint32_t segments = rng.below(static_cast<std::uint32_t>(max_path_segments) + 1);
    for (std::uint32_t k = 0; k < segments; ++k) {
        const Vec3 acceleration = rng.below(5) == 0 ? Vec3{} : rng.box(3.0);
        REQUIRE(append(path, rng.range(0.05, 4.0), acceleration));
    }
    return path;
}

double growth_gap_at(const Path& a, const Path& b, double t) {
    return length(state_at(a, t).position - state_at(b, t).position) - radius_at(a, t) -
           radius_at(b, t);
}

// Smallest gap over [t0, t1] by sampling, zoomed three times round the lowest sample. The
// ends are always sampled (a keep-out that outruns the motion has its minimum at the end).
// Shares state_at() with the library and nothing of the sweep.
double growth_brute_minimum(const Path& a, const Path& b, double t0, double t1) {
    double lo = t0;
    double hi = t1;
    double best = infinity;
    for (int round = 0; round < 4; ++round) {
        const int samples = round == 0 ? 40000 : 400;
        const double step = (hi - lo) / samples;
        int arg = 0;
        for (int i = 0; i <= samples; ++i) {
            const double v = growth_gap_at(a, b, i == samples ? hi : lo + step * i);
            if (v < best) {
                best = v;
                arg = i;
            }
        }
        const double centre = lo + step * arg;
        const double new_lo = centre - step;
        const double new_hi = centre + step;
        lo = new_lo > t0 ? new_lo : t0;
        hi = new_hi < t1 ? new_hi : t1;
    }
    return best;
}

double seconds_since(std::chrono::steady_clock::time_point begin) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
}

}  // namespace

TEST_CASE("sweep growth: fast-growing keep-outs are swept conservatively, tightly and at a "
          "bounded cost",
          "[geometry][sweep][property][growth]") {
    const double growths[] = {0.0, 0.5, 3.0, 30.0, 1e3, 1e6, 1e12};
    const double growths2[] = {0.0, 0.4, 2.0, 20.0, 1e3, 1e12};
    GrowthRng rng(4711);
    const auto begin = std::chrono::steady_clock::now();
    int violations = 0;
    int clears = 0;
    for (int trial = 0; trial < 600; ++trial) {
        const double spread = trial % 2 == 0 ? 15.0 : 150.0;
        Path a = growth_random_path(rng, spread);
        Path b = growth_random_path(rng, spread);
        b.growth = growths[rng.below(7)];
        b.growth2 = growths2[rng.below(6)];
        if (trial % 3 == 0) {
            a.growth = 0.25;  // an uncontrolled agent
        }
        const double t_begin = rng.below(3) == 0 ? rng.range(0.0, 4.0) : 0.0;
        const double t_end = t_begin + rng.range(0.5, 40.0);
        const double truth = growth_brute_minimum(a, b, t_begin, t_end);
        // Rounding of numbers the size of the radii, which reach 1e15 m here.
        const double scale = std::fabs(truth) + (b.growth + b.growth2 * t_end) * t_end;
        const double slop = 1e-7 + 1e-12 * scale;
        CAPTURE(trial, truth, t_begin, t_end, b.growth, b.growth2);

        const Clearance exact = sweep(a, b, t_begin, t_end, infinity, growth_test_tolerance);
        REQUIRE(exact.gap <= truth + slop);                           // never overstates
        REQUIRE(exact.gap >= truth - growth_test_tolerance - slop);   // and is tight
        REQUIRE_FALSE(exact.clear);
        REQUIRE(exact.time >= t_begin);
        REQUIRE(exact.time <= t_end + 1e-9);
        // Swapping the bodies changes nothing.
        const Clearance swapped = sweep(b, a, t_begin, t_end, infinity, growth_test_tolerance);
        REQUIRE(swapped.gap == exact.gap);
        REQUIRE(swapped.time == exact.time);

        for (const double offset : {-3.0, 0.05, 3.0}) {
            const double required = truth + offset * (1.0 + 1e-9 * scale);
            const Clearance c = sweep(a, b, t_begin, t_end, required, growth_test_tolerance);
            REQUIRE(c.gap <= truth + slop);
            if (c.clear) {
                ++clears;
                REQUIRE(truth >= required - slop);
                REQUIRE(c.violation_time == infinity);
            } else {
                ++violations;
                REQUIRE(truth < required + growth_test_tolerance + slop);
                REQUIRE(c.gap >= truth - growth_test_tolerance - slop);
                REQUIRE(c.violation_time >= t_begin);
                REQUIRE(c.violation_time <= t_end);
                // Before the first violation the required gap was really there.
                for (int k = 0; k < 50 && c.violation_time > t_begin; ++k) {
                    const double t = t_begin + (c.violation_time - t_begin) * (k / 50.0);
                    REQUIRE(growth_gap_at(a, b, t) >= required - slop);
                }
            }
            if (offset < 0) REQUIRE(c.clear);
            if (offset > 0.01) REQUIRE_FALSE(c.clear);
        }
    }
    REQUIRE(violations > 600);
    REQUIRE(clears > 300);
    const double seconds = seconds_since(begin);
    WARN("seconds for 600 trials, brute force included: " << seconds);
}

TEST_CASE("sweep growth: the cost of a sweep does not depend on how fast the keep-out grows",
          "[geometry][sweep][growth]") {
    // An agent's contingency against crossing traffic, over the 40 s of max_horizon. What is
    // guarded is a runaway (cost proportional to growth / tolerance), by a wide margin:
    // 21,000 sweeps take a few hundredths of a second.
    PlanStart start;
    start.position = {0, 0, 0};
    start.velocity = {0, 13, 0};
    start.dt = 0.05;
    start.radius = 3.3;
    const Path agent = contingency_path(start, Vec3{1.0, 0.5, 0}, 0.05, Vec3{}, 1.7);
    const auto begin = std::chrono::steady_clock::now();
    double checksum = 0;
    std::size_t sweeps = 0;
    for (const double growth : {0.0, 1.0, 30.0, 1e3, 1e6, 1e9, 1e12}) {
        for (const double growth2 : {0.0, 2.0, 20.0, 1e3, 1e6, 1e12}) {
            for (int k = 0; k < 500; ++k) {
                const Path traffic = constant_velocity_path({-80.0 + 0.1 * k, 120, 0},
                                                            {10, 0, 0}, 8.0, growth, growth2);
                const Clearance c = sweep(agent, traffic, 0.0, 40.0, 1.5, growth_test_tolerance);
                checksum += c.gap > -1.0 ? c.gap : -1.0;
                ++sweeps;
            }
        }
    }
    const double seconds = seconds_since(begin);
    REQUIRE(std::isfinite(checksum));
    WARN("seconds for " << sweeps << " sweeps: " << seconds);
    CHECK(seconds < 5.0);
}

namespace {

// Ticks of `count` agents flying in line abreast toward a line 400 m ahead, with one Traffic
// contact crossing in front of them. Returns the wall time of the slowest step().
double slowest_step(std::uint32_t count, double velocity_uncertainty, double acceleration_bound,
                    int ticks) {
    const Limits limits{count, 0, 1, 0};
    std::vector<std::byte> storage(workspace_bytes(limits));
    Workspace workspace;
    REQUIRE(workspace.bind(storage, limits));
    auto previous = std::make_unique<Memory>();
    auto next = std::make_unique<Memory>();
    std::vector<Agent> agents(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        agents[i].id = i + 1;
        agents[i].position = {12.0 * i, 0, 0};
        agents[i].velocity = {0, 8, 0};
        agents[i].proxy.radius = 1;
        agents[i].ability.max_speed = 14;
        agents[i].ability.max_acceleration = 2;
        agents[i].ability.max_braking = 2;
        agents[i].has_destination = true;
        agents[i].destination = {12.0 * i, 400, 0};
    }
    Contact contact;
    contact.id = 900;
    contact.kind = ContactKind::Traffic;
    contact.position = {-150, 200, 0};
    contact.velocity = {10, 0, 0};
    contact.proxy.radius = 5;
    contact.velocity_uncertainty = velocity_uncertainty;
    contact.acceleration_bound = acceleration_bound;
    std::vector<Guidance> orders(count);
    double slowest = 0;
    for (int tick = 0; tick < ticks; ++tick) {
        Snapshot snapshot;
        snapshot.clock.tick = static_cast<Tick>(tick);
        snapshot.clock.dt = 0.05;
        snapshot.clock.seed = 3;
        snapshot.agents = agents;
        snapshot.contacts = {&contact, 1};
        const auto begin = std::chrono::steady_clock::now();
        const Result result = step(snapshot, Config{}, *previous, *next, workspace, orders);
        const double seconds = seconds_since(begin);
        REQUIRE(result.committed);
        std::swap(previous, next);
        if (seconds > slowest) {
            slowest = seconds;
        }
        // The agents fly their orders' first 50 ms, crudely; the contact goes on.
        for (std::uint32_t i = 0; i < count; ++i) {
            const Reference ref = reference(orders[i], 0.05, 0.05);
            agents[i].position = agents[i].position + (agents[i].velocity + ref.velocity) * 0.025;
            agents[i].velocity = ref.velocity;
        }
        contact.position = contact.position + contact.velocity * 0.05;
    }
    return slowest;
}

}  // namespace

TEST_CASE("sweep growth: step() returns whatever uncertainty a contact declares",
          "[sweep][growth][step]") {
    // Bounds that a runaway misses by orders of magnitude and a loaded machine does not:
    // these ticks take well under a millisecond per agent.
    SECTION("one agent, velocity_uncertainty 1e12") {
        const double seconds = slowest_step(1, 1e12, 0.0, 10);
        WARN("slowest step: " << seconds << " s");
        CHECK(seconds < 0.25);
    }
    SECTION("one agent, acceleration_bound 1e12") {
        const double seconds = slowest_step(1, 0.0, 1e12, 10);
        WARN("slowest step: " << seconds << " s");
        CHECK(seconds < 0.25);
    }
    SECTION("thirty agents, acceleration_bound 20") {
        const double seconds = slowest_step(30, 1.0, 20.0, 40);
        WARN("slowest step: " << seconds << " s");
        CHECK(seconds < 0.25);
    }
    SECTION("thirty agents, velocity_uncertainty 30") {
        const double seconds = slowest_step(30, 30.0, 0.0, 40);
        WARN("slowest step: " << seconds << " s");
        CHECK(seconds < 0.25);
    }
}
