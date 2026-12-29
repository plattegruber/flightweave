// The acceptance cases that are quick enough to fly inside the test program (A03 and A04;
// A02 and A05 fly the 30-drone school several times and run as ctest acceptance tests only),
// and the host machinery those cases stand on: the mission checker must catch what it is
// there to catch, a rebase in flight must leave the relative paths alone, and the per-id
// command comparison must name the tick and the agent.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <string>

#include "flightweave/flightweave.h"
#include "flightweave_host/cases.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/mission.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

using flightweave::Vec3;

namespace {

std::string failures_of(const fwhost::CaseReport& report) {
    std::string text;
    for (const fwhost::Failure& failure : report.failures) {
        text += "[" + failure.check + "] " + failure.detail + "\n";
    }
    return text;
}

bool has_failure(const fwhost::MissionSummary& summary, const std::string& check) {
    for (const fwhost::Failure& failure : summary.failures) {
        if (failure.check == check) return true;
    }
    return false;
}

fwhost::Recording fly(const fwhost::Scenario& scenario, double rebase_at = -1, Vec3 translation = {},
                      std::uint64_t* rejected = nullptr) {
    fwhost::CoreCoordinator coordinator(fwhost::scenario_config(scenario),
                                        fwhost::scenario_limits(scenario));
    fwhost::Simulator simulator(scenario, coordinator);
    if (rebase_at >= 0) {
        simulator.run_until(rebase_at);
        REQUIRE(simulator.rebase(translation));
    }
    simulator.run();
    if (rejected != nullptr) {
        *rejected = 0;
        for (const fwhost::CoordinationRecord& record : simulator.recording().coordination) {
            if (!record.committed) ++*rejected;
        }
    }
    return simulator.recording();
}

}  // namespace

TEST_CASE("A03 encounters: every run and every assertion of the case", "[flight][cases][a03]") {
    const fwhost::CaseReport report = fwhost::run_a03();
    INFO(failures_of(report));
    CHECK(report.passed());
    CHECK(report.text.find("FIRST decision") != std::string::npos);
}

TEST_CASE("A04 membership and moving home: every assertion of the case",
          "[flight][cases][a04]") {
    const fwhost::CaseReport report = fwhost::run_a04();
    INFO(failures_of(report));
    CHECK(report.passed());
}

TEST_CASE("mission checker: it catches what it is there to catch", "[flight][cases][mission]") {
    const fwhost::Mission mission = fwhost::a04_mission();
    const fwhost::MissionRecording flown = fwhost::fly_mission(mission);
    REQUIRE(fwhost::evaluate_mission(mission, flown).passed());
    const std::size_t frame = 1500;  // t = 25 s
    REQUIRE(flown.frames.size() > frame + 1);

    SECTION("a pose jump") {
        fwhost::MissionRecording bad = flown;
        for (std::size_t f = frame; f < bad.frames.size(); ++f) {
            bad.frames[f].position[0] = bad.frames[f].position[0] + Vec3{0, 0, 0.5};
        }
        CHECK(has_failure(fwhost::evaluate_mission(mission, bad), "continuity"));
    }
    SECTION("a velocity step beyond the acceleration limit") {
        fwhost::MissionRecording bad = flown;
        bad.frames[frame].velocity[0] = bad.frames[frame].velocity[0] + Vec3{0.2, 0, 0};
        CHECK(has_failure(fwhost::evaluate_mission(mission, bad), "limits"));
    }
    SECTION("two agents closer than the required gap, between two samples") {
        // Agent 201 put where 202 is, for one frame: the sweep sees the chord into it.
        fwhost::MissionRecording bad = flown;
        bad.frames[frame].position[0] = bad.frames[frame].position[1] + Vec3{0, 0, 7.0};
        const fwhost::MissionSummary summary = fwhost::evaluate_mission(mission, bad);
        CHECK(has_failure(summary, "clearance"));
        CHECK(summary.min_gap.gap < 1.0);
    }
    SECTION("an agent without an order on one tick") {
        fwhost::MissionRecording bad = flown;
        bad.ticks[300].output.pop_back();
        CHECK(has_failure(fwhost::evaluate_mission(mission, bad), "orders"));
    }
    SECTION("an order for the wrong group") {
        fwhost::MissionRecording bad = flown;
        bad.ticks[300].output[0].group = 20;
        CHECK(has_failure(fwhost::evaluate_mission(mission, bad), "orders"));
    }
    SECTION("a membership change the library did not report") {
        fwhost::MissionRecording bad = flown;
        bad.ticks[400].events.clear();  // the tick of the exchange
        CHECK(has_failure(fwhost::evaluate_mission(mission, bad), "membership"));
    }
    SECTION("home held at zero velocity in the reference frame is not home") {
        // The last two seconds replaced by a hover where the station was 2 s before the end.
        fwhost::MissionRecording bad = flown;
        const std::size_t last = bad.frames.size() - 1;
        for (std::size_t f = last - 120; f <= last; ++f) {
            bad.frames[f].position[0] = flown.frames[last - 120].position[0];
            bad.frames[f].velocity[0] = {};
        }
        CHECK(has_failure(fwhost::evaluate_mission(mission, bad), "stations"));
    }
}

TEST_CASE("mission host: shuffled input arrays change nothing", "[flight][cases][mission]") {
    const fwhost::Mission mission = fwhost::a04_mission();
    const fwhost::MissionRecording plain = fwhost::fly_mission(mission);
    fwhost::MissionOptions options;
    options.shuffle_seed = 12345;
    const fwhost::MissionDivergence d = fwhost::first_divergence(plain, fwhost::fly_mission(mission, options));
    CHECK_FALSE(d.diverged);
    CHECK(d.compared == plain.ticks.size());
}

TEST_CASE("simulator: the origin moved in flight leaves the relative paths alone",
          "[flight][cases][rebase]") {
    const fwhost::Scenario scenario = fwhost::head_on_pair();
    const fwhost::Recording reference = fly(scenario);
    std::uint64_t rejected = 0;
    // FrameShift: new position = old position - translation.
    const fwhost::Recording moved = fly(scenario, 3.0, -fwhost::a05_origin_shift, &rejected);
    CHECK(rejected == 0);
    REQUIRE(moved.frames.size() == reference.frames.size());
    double worst = 0;
    for (std::size_t f = 0; f < reference.frames.size(); ++f) {
        for (std::size_t i = 0; i < reference.ids.size(); ++i) {
            const double d = flightweave::length(moved.frames[f].agents[i].position -
                                                 reference.frames[f].agents[i].position);
            if (d > worst) worst = d;
        }
    }
    INFO("largest difference " << worst << " m");
    CHECK(worst <= fwhost::a05_shift_tolerance);
}

TEST_CASE("simulator: commands are compared id by id", "[flight][cases][replay]") {
    const fwhost::Scenario scenario = fwhost::head_on_pair();
    const fwhost::Recording first = fly(scenario);
    const fwhost::Recording second = fly(scenario);
    const fwhost::CommandDivergence same = fwhost::first_command_divergence(first, second);
    CHECK_FALSE(same.diverged);
    CHECK(same.compared == first.coordination.size());

    // The second agent a little weaker: its own orders differ from the first tick (their
    // caps do), the other agent's only once it has to react to something else.
    bool found = false;
    const fwhost::Recording other = fly(fwhost::with_ability(scenario, 2, 1.5, 1.5, &found));
    REQUIRE(found);
    const fwhost::CommandDivergence differs = fwhost::first_command_divergence(first, other);
    CHECK(differs.diverged);
    CHECK(differs.tick == 0);
    CHECK(differs.agent == 2);
}
