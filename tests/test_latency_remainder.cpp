// What is left of a plan when its agent has command latency.
//
// An order issued at tick T by an agent with L latency ticks is received at T + L and
// expires 1 + grace ticks after that: the body brakes from T + L + 1 + grace. Candidates are
// certified with exactly that brake-out (contingency_path). The plan in Memory keeps
// brake_tick = Guidance::valid_until_tick = T + 1 + grace, the tick as the pilot counts it
// from receipt, and remainder_path took it for the tick as the coordinator counts it: one
// tick later the remainder of the plan braked L ticks before the body does, and cut the
// accelerations still in flight off at that time. Every other agent certified its own plan
// against that remainder, a brake-out that stops speed * L * dt short of the real one
// (2.65 m at cruise with four ticks), and after a loss of coordination two agents came to
// rest 1.12 m apart where 1.5 m is claimed.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>

#include "flight_mini.h"
#include "lagged_pilot.h"
#include "model.h"
#include "orders.h"
#include "path.h"
#include "planning_limits.h"

using namespace flightweave;

TEST_CASE("latency: the remainder of a plan in Memory is what the body flies when "
          "coordination stops",
          "[latency][path][flight]") {
    for (const double latency : {0.2, 0.1, 0.0}) {
        mini::World w;
        w.agents.push_back(mini::drone(1, {0, 0, 0}, {0, 2000, 0}));
        w.agents[0].ability.command_latency = latency;
        w.pilot_factory = [latency](std::size_t) -> std::unique_ptr<fwhost::Pilot> {
            return std::make_unique<flight_test::LaggedPilot>(latency, 0.0);
        };
        w.start();
        w.run_until(25.0);

        // The plan as the next tick would see it, from the realised state.
        const AgentMemory memory = w.memory().agents[0];
        detail::AgentView view;
        view.in = &w.agents[0];
        view.guided = true;
        view.body = true;
        view.position = w.frames.back()[0].position;
        view.velocity = w.frames.back()[0].velocity;
        view.radius = 3.3;
        view.rest_velocity = memory.rest_velocity;
        view.planning = detail::planning_limits(w.agents[0], memory, w.config, 0.05, 0.0, {});
        const Vec3 start = view.position;
        const detail::Path remainder =
                detail::remainder_path(view, memory, w.memory().tick + 1, 0.05, w.config);

        // No further tick: the pilot flies out the orders it has and those on their way.
        w.silent = true;
        w.run_until(60.0);
        const double flown = length(w.frames.back()[0].position - start);
        const double predicted =
                length(detail::state_at(remainder, remainder.rest_time).position - start);
        INFO("latency " << latency << " s: flown to rest " << flown << " m, the remainder says "
                        << predicted << " m");
        CHECK(length(w.frames.back()[0].velocity) < 1e-6);
        CHECK(flown - predicted < 0.01);
        CHECK(predicted - flown < 0.01);
    }
}

TEST_CASE("latency: two agents keep the required gap when coordination stops, one of them "
          "lagged",
          "[latency][flight]") {
    // Comfort off (it is a preference only): the pair then passes as close as its certified
    // plans allow, and the certified gap is what is left to keep them apart.
    const auto gap_after_stop = [](double x, double stop) {
        mini::World w;
        w.agents.push_back(mini::drone(1, {x, 0, 0}, {300, 0, 0}));
        w.agents.push_back(mini::drone(2, {0, -200, 0}, {0, 300, 0}));
        w.agents[1].ability.command_latency = 0.2;
        w.config.selection.comfort_margin = 0;
        w.config.selection.closing_time_margin = 0;
        w.config.selection.weight_comfort = 0;
        w.pilot_factory = [](std::size_t i) -> std::unique_ptr<fwhost::Pilot> {
            if (i == 1) {
                return std::make_unique<flight_test::LaggedPilot>(0.2, 0.0);
            }
            return std::make_unique<fwhost::ReferencePilot>();
        };
        w.start();
        w.run_until(stop);
        REQUIRE(w.rejected == 0);
        w.silent = true;
        w.run_until(stop + 20.0);
        return w.smallest_gap().gap;
    };

    SECTION("the scene that came to rest 1.12 m apart") {
        const double gap = gap_after_stop(-202.35, 15.0);
        INFO("smallest swept gap " << gap << " m");
        CHECK(gap >= 1.5 - 1e-6);
    }
    SECTION("every stop tick between 14 s and 16 s, three starts") {
        double worst = infinity;
        for (const double x : {-200.75, -202.35, -204.0}) {
            for (int k = 0; k <= 40; ++k) {
                const double gap = gap_after_stop(x, 14.0 + 0.05 * k);
                if (gap < worst) {
                    worst = gap;
                }
            }
        }
        INFO("smallest swept gap over the scan " << worst << " m");
        CHECK(worst >= 1.5 - 1e-6);
    }
}

TEST_CASE("latency: a start that is not separable is reported on the first decision",
          "[latency][flight]") {
    // Agent 2 cruises at +y with L latency ticks. Agent 1 sits at rest D metres ahead of it,
    // Excluded until 12 s and Active from then on: a fresh start for the pair. Where the
    // brake-out of agent 2 does not clear agent 1, that is an UnavoidableConflict on the first
    // decision after the activation (limitations, assumption 5). With the keep candidate
    // certified on a remainder that braked L ticks early, the first decision in a band of D
    // 2.5 m wide was Valid / ContingencyKept and the conflict was reported 4 to 23 ticks
    // later.
    for (const double latency : {0.05, 0.1, 0.15, 0.2}) {
        const double at_time = 12.0;
        Vec3 at{};
        std::uint32_t conflicts_seen = 0;
        std::uint32_t clear_seen = 0;
        for (double d = -1.0; d <= 66.0; d += (d < 0 ? 57.0 : 0.5)) {
            mini::World w;
            w.agents.push_back(
                    mini::drone(1, d < 0 ? Vec3{500, 0, 0} : at + Vec3{0, d, 0}, Vec3{}));
            w.agents[0].destination = w.agents[0].position;
            w.agents[0].state = FlightState::Excluded;
            w.agents.push_back(mini::drone(2, Vec3{}, Vec3{0, 2000, 0}));
            w.agents[1].ability.command_latency = latency;
            w.pilot_factory = [latency](std::size_t i) -> std::unique_ptr<fwhost::Pilot> {
                if (i == 1) {
                    return std::make_unique<flight_test::LaggedPilot>(latency, 0.0);
                }
                return std::make_unique<fwhost::ReferencePilot>();
            };
            w.start();
            w.run_until(at_time);
            if (d < 0) {
                at = w.frames.back()[1].position;  // where agent 2 is at 12 s, flying alone
                continue;
            }
            w.agents[0].state = FlightState::Active;
            const std::size_t first = w.orders.size();
            w.run_until(at_time + 10.0);
            REQUIRE(w.rejected == 0);
            std::uint32_t conflicts = 0;
            for (std::size_t k = first; k < w.orders.size(); ++k) {
                if (w.orders[k][1].status == Status::UnavoidableConflict) {
                    ++conflicts;
                }
            }
            INFO("latency " << latency << " s, " << d << " m ahead: first decision status "
                            << static_cast<int>(w.orders[first][1].status) << " reason "
                            << static_cast<int>(w.orders[first][1].reason) << ", "
                            << conflicts << " ticks of UnavoidableConflict");
            if (conflicts > 0) {
                ++conflicts_seen;
                CHECK(w.orders[first][1].status == Status::UnavoidableConflict);
            } else {
                ++clear_seen;
            }
        }
        // The scan crosses the boundary: both kinds of start are in it.
        CHECK(conflicts_seen > 0);
        CHECK(clear_seen > 0);
    }
}
