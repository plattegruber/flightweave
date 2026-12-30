// What an agent does while it is Blocked by other agents (core/src/progress.h).
//
// A school flies 300 m to a block of berths at 10 m pitch (bodies of 3.3 m), the berths dealt
// out at random, so nearly every agent has to pass through the others to get to its own and
// many are held up a metre or two short of it. With the sidestep a share of cruise wherever
// the agent was, and no comfort gap from the third stage of the stall ladder on, such an agent
// was flown to and fro beside its berth for minutes: up to 78 s by one agent in the six flights
// here, 409 agent-seconds and 1852 reversals of thrust in all, under orders that said Blocked.
//
// The flights are chaotic, so the claim is about all six together and none is pinned.
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>
#include <utility>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

using namespace fwhost;

namespace {

Scenario packed_scene(int agents, std::uint64_t seed) {
    Scenario s;
    s.name = "packed";
    s.seed = 47030 + seed;
    s.max_duration = 200.0;
    s.min_surface_gap = 1.0;
    const double pitch = 10.0;
    const int per_rank = 6;  // three abreast, two layers
    const int ranks = (agents + per_rank - 1) / per_rank;
    std::vector<Vec3> berths;
    for (int k = 0; k < agents; ++k) {
        berths.push_back({((k / 2) % 3 - 1) * pitch, (0.5 * (ranks - 1) - k / per_rank) * pitch,
                          (k % 2 - 0.5) * pitch});
    }
    std::vector<Vec3> dealt = berths;
    std::mt19937_64 random(seed);
    for (std::size_t i = dealt.size(); i > 1; --i) {
        std::swap(dealt[i - 1], dealt[static_cast<std::size_t>(random() % i)]);
    }
    for (std::size_t k = 0; k < berths.size(); ++k) {
        AgentSpec a;
        a.id = static_cast<Id>(1001 + k);
        a.grouped = true;
        a.start = berths[k] + Vec3{0, -300, 0};
        a.finish = dealt[k];
        a.radius = 3.3;
        a.ability.max_speed = 14.0;
        a.ability.max_acceleration = 2.0;
        a.ability.max_braking = 2.0;
        a.deadline = s.max_duration;
        s.agents.push_back(a);
    }
    s.has_group = true;
    s.group = 1;
    return s;
}

}  // namespace

TEST_CASE("blocked: an agent held up beside its berth is not flown to and fro",
          "[progress][flight]") {
    double moving = 0;  // agent-seconds faster than 0.1 m/s under a Blocked order
    double worst = 0;   // the most of them by one agent
    int arrived = 0;
    int flown = 0;
    for (const int agents : {20, 24}) {
        for (std::uint64_t seed = 1; seed <= 3; ++seed) {
            const Scenario scene = packed_scene(agents, seed);
            CoreCoordinator coordinator(scenario_config(scene), scenario_limits(scene));
            Simulator simulator(scene, coordinator);
            REQUIRE(simulator.valid());
            std::vector<double> spent(scene.agents.size(), 0.0);
            while (simulator.step()) {
                const Frame& frame = simulator.recording().frames.back();
                const CoordinationRecord& last = simulator.recording().coordination.back();
                for (std::size_t i = 0; i < spent.size(); ++i) {
                    if (last.orders[i].status == flightweave::Status::Blocked &&
                        flightweave::length(frame.agents[i].velocity) > 0.1) {
                        spent[i] += simulator.physics_dt();
                    }
                }
            }
            for (const double seconds : spent) {
                moving += seconds;
                worst = std::max(worst, seconds);
            }
            const Summary summary = evaluate(scene, simulator.recording(),
                                             check_clearance(scene, simulator.recording()));
            INFO(agents << " agents, seed " << seed);
            CHECK(summary.min_gap.gap >= summary.required_gap);
            arrived += static_cast<int>(summary.arrived);
            flown += static_cast<int>(summary.controlled);
        }
    }
    INFO(moving << " agent-seconds in motion while Blocked, " << worst << " by one agent; "
                << arrived << " of " << flown << " arrived");
    CHECK(moving < 60.0);  // was 409
    CHECK(worst < 30.0);   // was 78.0
    CHECK(arrived >= flown - 4);
}
