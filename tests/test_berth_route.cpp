// A berth behind berths that are taken (core/src/berth.h).
//
// A holder is certified as its body plus the hold allowance, and a mover keeps the required
// gap from that: between holders at a pitch worth flying there is no way through. An agent
// whose straight line to its berth ran through taken berths flew up to them, stopped and
// was Blocked for good, with its berth free a few metres behind them. In the crowded
// benchmark scenes three of 88 and eleven of 256 ended like that.
//
// Here: a block of 27 berths (3 x 3 x 3 at 12 m, bodies of 3.3 m), 26 of them held from the
// start, and one agent that comes from 90 m away along -X.
//   * Its berth is the middle of the far face: the way is round the block, and it is flown.
//   * Its berth is the middle of the block: there is no way. The agent must stop outside,
//     say Blocked with host_assist and name a holder; and the host's remedy, handing the
//     berths on (flightweave_host/reassign.h), must bring everyone home.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/reassign.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

using namespace fwhost;

namespace {

constexpr Id late_id = 500;

// 26 agents parked on a 3 x 3 x 3 lattice with the berth `vacant` (lattice coordinates
// -1..1) left free, and agent 500 on its way to it from (-90, 0, 0). One School group, or
// nobody grouped (fixed destinations).
Scenario block_scene(int vx, int vy, int vz, bool grouped) {
    Scenario s;
    s.name = "block";
    s.seed = 1;
    s.max_duration = 90.0;
    s.min_surface_gap = 1.0;
    const auto drone = [&](Id id, Vec3 start, Vec3 finish) {
        AgentSpec a;
        a.id = id;
        a.grouped = grouped;
        a.start = start;
        a.finish = finish;
        a.radius = 3.3;
        a.ability.max_speed = 14.0;
        a.ability.max_acceleration = 2.0;
        a.ability.max_braking = 2.0;
        a.deadline = s.max_duration;
        return a;
    };
    Id id = 1;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            for (int z = -1; z <= 1; ++z) {
                const Vec3 berth{12.0 * x, 12.0 * y, 12.0 * z};
                if (x == vx && y == vy && z == vz) {
                    s.agents.push_back(drone(late_id, {-90, 0, 0}, berth));
                } else {
                    s.agents.push_back(drone(id++, berth, berth));
                }
            }
        }
    }
    if (grouped) {
        s.has_group = true;
        s.group = 1;
        s.group_origin = {0, 0, 0};
    }
    return s;
}

struct Flight {
    Summary summary;
    bool late_arrived = false;
    double late_short = 0;  // m from its finish at the end
    OrderRecord late_order;  // its last order
    bool detoured = false;   // Phase::Detour on some order of the late agent
    std::size_t helped = 0;
    std::size_t reassigned = 0;
};

Flight fly(const Scenario& scenario, bool hand_on) {
    CoreCoordinator coordinator(scenario_config(scenario), scenario_limits(scenario));
    Simulator simulator(scenario, coordinator);
    REQUIRE(simulator.valid());
    BerthExchange exchange(simulator);
    while (simulator.step()) {
        if (hand_on) {
            exchange.update();
        }
    }
    const Scenario judged = simulator.scenario();
    const Recording& recording = simulator.recording();
    Flight f;
    f.summary = evaluate(judged, recording, check_clearance(judged, recording));
    const std::size_t late = find_agent(scenario, late_id);
    f.late_arrived = f.summary.agents[late].arrived;
    f.late_short = f.summary.agents[late].final_distance;
    f.late_order = recording.coordination.back().orders[late];
    for (const CoordinationRecord& c : recording.coordination) {
        f.detoured = f.detoured || c.orders[late].phase == flightweave::Phase::Detour;
    }
    f.helped = exchange.exchanges();
    f.reassigned = exchange.moved();
    return f;
}

// Every failure of the evaluation that is not about arriving.
std::size_t other_failures(const Summary& summary) {
    std::size_t count = 0;
    for (const Failure& failure : summary.failures) {
        count += failure.check != "arrival";
    }
    return count;
}

}  // namespace

TEST_CASE("berth route: a berth behind a held block is reached round the block",
          "[berth][flight]") {
    for (const bool grouped : {true, false}) {
        INFO((grouped ? "one School" : "fixed destinations"));
        // The middle of the far face: the straight line runs through two held berths.
        const Flight f = fly(block_scene(1, 0, 0, grouped), false);
        INFO("late agent " << f.late_short << " m short; arrived " << f.summary.arrived << " of "
                           << f.summary.controlled << "; min swept gap "
                           << f.summary.min_gap.gap << " m");
        CHECK(f.detoured);
        CHECK(f.late_arrived);
        CHECK(f.summary.arrived == f.summary.controlled);
        CHECK(f.summary.passed());
        CHECK(f.summary.min_gap.gap >= f.summary.required_gap);
    }
}

TEST_CASE("berth route: an enclosed berth is reported, and handing the berths on solves it",
          "[berth][flight]") {
    for (const bool grouped : {true, false}) {
        INFO((grouped ? "one School" : "fixed destinations"));
        const Scenario scene = block_scene(0, 0, 0, grouped);
        {
            // Left alone: no way in. It stops outside and says so; nobody is endangered.
            const Flight f = fly(scene, false);
            INFO("late agent " << f.late_short << " m short; min swept gap "
                               << f.summary.min_gap.gap << " m");
            CHECK_FALSE(f.late_arrived);
            CHECK(f.late_short > 12.0);  // outside the block, not in a pocket of it
            CHECK(f.late_order.status == flightweave::Status::Blocked);
            CHECK(f.late_order.host_assist);
            CHECK(f.late_order.limiting_kind == flightweave::Entity::Agent);
            CHECK(f.summary.arrived + 1 == f.summary.controlled);
            CHECK(other_failures(f.summary) == 0);
            CHECK(f.summary.min_gap.gap >= f.summary.required_gap);
        }
        {
            // The host hands the berths on: the blocked agent takes the berth of the holder
            // in its way, and that holder moves in.
            const Flight f = fly(scene, true);
            INFO("helped " << f.helped << ", reassigned " << f.reassigned << "; arrived "
                           << f.summary.arrived << " of " << f.summary.controlled
                           << "; min swept gap " << f.summary.min_gap.gap << " m");
            CHECK(f.helped >= 1);
            CHECK(f.reassigned >= 2);
            CHECK(f.summary.arrived == f.summary.controlled);
            CHECK(f.summary.passed());
            CHECK(f.summary.min_gap.gap >= f.summary.required_gap);
        }
    }
}
