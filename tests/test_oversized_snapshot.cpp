// A snapshot far beyond what the Workspace is bound for is refused at once.
//
// When the Workspace cannot be laid out for the snapshot, step() has no scratch to sort the
// ids in. It then looked for duplicate ids and walked the entities in ascending id order by
// repeated selection of the next smallest id, which costs the square of the count: an array
// of 20,000 agents with descending ids took 1 s to refuse and one of 100,000 took 99 s,
// although the answer (TooManyAgents) was known from the size of the array alone.
#include <catch2/catch_test_macros.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <vector>

#include "flightweave/flightweave.h"

using namespace flightweave;

namespace {

// n agents in one line, ids descending through the array.
std::vector<Agent> descending(std::size_t n) {
    std::vector<Agent> agents(n);
    for (std::size_t k = 0; k < n; ++k) {
        Agent& a = agents[k];
        a.id = n - k;
        a.position = {0, 10.0 * static_cast<double>(k), 0};
        a.proxy.radius = 1;
        a.ability.max_speed = 8;
        a.ability.max_acceleration = 3;
        a.ability.max_braking = 3;
    }
    return agents;
}

struct Rig {
    Limits limits{256, 1, 1, 0};
    std::vector<std::byte> storage = std::vector<std::byte>(workspace_bytes(limits));
    Workspace workspace;
    std::unique_ptr<Memory> previous = std::make_unique<Memory>();
    std::unique_ptr<Memory> next = std::make_unique<Memory>();
    Config config{};
    std::vector<Guidance> output;

    Rig() { REQUIRE(workspace.bind(storage, limits)); }

    Snapshot snapshot(const std::vector<Agent>& agents) const {
        Snapshot world;
        world.clock.tick = 1;
        world.clock.dt = 0.05;
        world.agents = agents;
        return world;
    }
    Result step(const std::vector<Agent>& agents) {
        output.resize(agents.size());
        return flightweave::step(snapshot(agents), config, *previous, *next, workspace, output);
    }
};

}  // namespace

TEST_CASE("oversized snapshot: 100,000 unsorted agents are refused without a quadratic pass",
          "[step][validate]") {
    Rig rig;
    const std::vector<Agent> agents = descending(100000);
    const auto begin = std::chrono::steady_clock::now();
    const Result r = rig.step(agents);
    const double seconds =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    CHECK_FALSE(r.committed);
    CHECK(r.status == TickStatus::CapacityExceeded);
    CHECK(r.problem == Problem::TooManyAgents);
    CHECK(r.offending_kind == Entity::Memory);
    CHECK(r.required.agents == 100000);
    // The quadratic pass took 75 s to 99 s here; a linear one takes milliseconds. The bound
    // is two orders of magnitude from either, so a loaded machine does not decide it.
    CHECK(seconds < 5.0);
}

TEST_CASE("oversized snapshot: a bad number in it is still an invalid input",
          "[step][validate]") {
    Rig rig;
    std::vector<Agent> agents = descending(50000);
    agents[31234].velocity.y = std::numeric_limits<double>::quiet_NaN();
    const Result r = rig.step(agents);
    CHECK_FALSE(r.committed);
    // Capacity comes first in the canonical order; InvalidInput outranks it as a status.
    CHECK(r.problem == Problem::TooManyAgents);
    CHECK(r.status == TickStatus::InvalidInput);
}

TEST_CASE("oversized snapshot: up to the exact limit step() reports what validate() lists",
          "[step][validate]") {
    Rig rig;
    // 300 agents for a Workspace of 256, out of order, two of them sharing an id and one
    // with a radius of zero.
    std::vector<Agent> agents = descending(300);
    agents[7].id = agents[250].id;
    agents[120].proxy.radius = 0;
    const Result r = rig.step(agents);
    const Validation v = validate(rig.snapshot(agents), rig.config, *rig.previous, rig.workspace,
                                  agents.size());
    CHECK_FALSE(r.committed);
    CHECK(r.status == TickStatus::InvalidInput);
    CHECK(r.problem == Problem::TooManyAgents);
    CHECK(r.problem_count == v.count);
    CHECK(v.count == 4);  // TooManyAgents, WorkspaceTooSmall, DuplicateId, RadiusNotPositive
}
