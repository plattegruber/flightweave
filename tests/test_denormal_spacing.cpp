// A spacing so small that its reciprocal is not a number.
//
// flock_terms divides the mean neighbour offset by the spacing. Validation accepted any
// spacing above zero, denormals included: with Agent::spacing or Style::spacing at 5e-324
// (or 1e-308) the quotient was infinite, the preference NaN, and the tick was committed
// all the same: the agent got a Coast order with Status::Valid on every tick and never
// flew, and AgentMemory::intent_velocity held NaN and infinity, so the committed Memory
// was not equal to itself.
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include "flightweave/flightweave.h"

using namespace flightweave;

namespace {

struct Outcome {
    bool valid = false;      // validate() accepted the first snapshot
    bool committed = false;  // every tick was committed
    bool rejected = false;   // every tick was rejected with InvalidInput
    bool finite = true;      // every intent velocity in every committed Memory
    bool self_equal = true;  // every committed Memory equals itself
    int coasts = 0;          // Coast orders
};

// Two members of a School 200 m from their berths, three ticks.
Outcome fly(double agent_spacing, double style_spacing) {
    Group g;
    g.id = 1;
    g.frame.position = {200, 0, 0};
    if (style_spacing > 0) {
        g.style.spacing = style_spacing;
    }
    std::vector<Agent> agents;
    for (int k = 0; k < 2; ++k) {
        Agent a;
        a.id = static_cast<Id>(k + 1);
        a.group = 1;
        a.position = {0, 10.0 * k, 0};
        a.proxy.radius = 1;
        a.ability.max_speed = 8;
        a.ability.max_acceleration = 3;
        a.ability.max_braking = 3;
        a.has_slot = true;
        a.slot = {0, 10.0 * k, 0};
        agents.push_back(a);
    }
    agents[0].spacing = agent_spacing;

    Limits limits{2, 1, 0, 0};
    std::vector<std::byte> storage(workspace_bytes(limits));
    Workspace ws;
    REQUIRE(ws.bind(storage, limits));
    auto prev = std::make_unique<Memory>(), next = std::make_unique<Memory>();
    Outcome out;
    out.committed = true;
    out.rejected = true;
    for (Tick tick = 1; tick <= 3; ++tick) {
        Snapshot snap;
        snap.clock.tick = tick;
        snap.clock.dt = 0.05;
        snap.clock.seed = 1;
        snap.agents = agents;
        snap.groups = {&g, 1};
        if (tick == 1) {
            out.valid = validate(snap, Config{}, *prev).ok();
        }
        Guidance orders[2];
        const Result result = step(snap, Config{}, *prev, *next, ws, orders);
        out.committed = out.committed && result.committed;
        out.rejected = out.rejected && !result.committed &&
                       result.status == TickStatus::InvalidInput;
        if (!result.committed) {
            continue;
        }
        for (std::size_t k = 0; k < 2; ++k) {
            const Vec3 v = next->agents[k].intent_velocity;
            out.finite = out.finite && std::isfinite(v.x) && std::isfinite(v.y) &&
                         std::isfinite(v.z);
            out.coasts += orders[k].kind == OrderKind::Coast;
        }
        out.self_equal = out.self_equal && *next == *next;
        std::swap(prev, next);
    }
    return out;
}

void check_rejected(const Outcome& o) {
    CHECK_FALSE(o.valid);
    CHECK(o.rejected);
    CHECK(o.finite);
    CHECK(o.self_equal);
}

}  // namespace

TEST_CASE("a spacing whose reciprocal overflows is rejected, not flown as NaN",
          "[step][validate]") {
    SECTION("the scene is sound with ordinary spacings") {
        for (const double spacing : {0.0, min_spacing, 12.0}) {
            const Outcome o = fly(spacing, 0);
            CHECK(o.valid);
            CHECK(o.committed);
            CHECK(o.finite);
            CHECK(o.self_equal);
            CHECK(o.coasts == 0);
        }
        const Outcome tight = fly(0, min_spacing);
        CHECK(tight.valid);
        CHECK(tight.committed);
        CHECK(tight.finite);
        CHECK(tight.self_equal);
        CHECK(tight.coasts == 0);
    }
    SECTION("Agent::spacing") {
        check_rejected(fly(5e-324, 0));
        check_rejected(fly(1e-308, 0));
        check_rejected(fly(1e-6, 0));
    }
    SECTION("Style::spacing") {
        check_rejected(fly(0, 5e-324));
        check_rejected(fly(0, 1e-308));
        check_rejected(fly(0, 1e-6));
    }
}
