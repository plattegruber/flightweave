// Flies one crowded benchmark scene (bench/scenarios.h) on the reference host and judges it
// with the swept clearance checker and the acceptance evaluation: every agent must arrive
// and hold, with the required clearance kept on the realised trajectories.
//
// Its own program, registered in tests/CMakeLists.txt, which also says what one flight of a
// chaotic scene does and does not show. These are the scenes in which late members used to
// strand in front of a school whose berths were already taken (docs/design.md 4.3, "Round
// taken berths", and 4.9, "Stand-off").
//
//   crowded_flight N            every agent must arrive
//   crowded_flight N --honest   an agent that does not arrive must have been told so: its
//                               last order is Blocked with host_assist, naming an agent
//   crowded_flight N --exchange the host hands berths on (flightweave_host/reassign.h), and
//                               every agent must arrive
//   crowded_flight N --shuffle  flown a second time with the snapshot arrays shuffled every
//                               tick: every agent must arrive and the state hashes agree
//   ... --shift METRES          the scene shifted by that much (bench/scenarios.h)
#include <cstdio>
#include <cstdlib>
#include <string>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/reassign.h"
#include "flightweave_host/simulator.h"
#include "scenarios.h"

int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("usage: crowded_flight AGENTS [--honest | --exchange | --shuffle] "
                    "[--shift METRES]\n");
        return 2;
    }
    const unsigned long agents = std::strtoul(argv[1], nullptr, 10);
    bool honest = false;
    bool exchange = false;
    bool shuffle = false;
    double shift = 0.0;
    for (int i = 2; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--honest") {
            honest = true;
        } else if (arg == "--exchange") {
            exchange = true;
        } else if (arg == "--shuffle") {
            shuffle = true;
        } else if (arg == "--shift" && i + 1 < argc) {
            shift = std::strtod(argv[++i], nullptr);
        } else {
            return 2;
        }
    }
    if (agents < 2 || agents > flightweave::max_agents) {
        std::printf("agent count out of range\n");
        return 2;
    }
    const fwhost::Scenario scenario =
            fwbench::crowded_scene(static_cast<std::uint32_t>(agents), shift);
    fwhost::CoreCoordinator coordinator(fwhost::scenario_config(scenario),
                                        fwhost::scenario_limits(scenario));
    fwhost::Simulator simulator(scenario, coordinator);
    if (!simulator.valid()) {
        std::printf("error: %s\n", simulator.error().c_str());
        return 1;
    }
    fwhost::BerthExchange hand_on(simulator);
    if (exchange) {
        while (simulator.step()) {
            hand_on.update();
        }
    } else {
        simulator.run();
    }
    // Berths may have changed hands: the run is judged against the berths as they stand.
    const fwhost::Scenario judged = simulator.scenario();
    const fwhost::Recording& recording = simulator.recording();
    fwhost::ClearanceOptions clearance_options;
    clearance_options.keep_per_agent = false;
    const fwhost::ClearanceReport clearance =
            fwhost::check_clearance(judged, recording, clearance_options);
    const fwhost::Summary summary = fwhost::evaluate(judged, recording, clearance);

    bool ok = true;
    unsigned stranded = 0;
    for (const fwhost::Failure& failure : summary.failures) {
        if (failure.check == "arrival") {
            continue;  // counted per agent below
        }
        std::printf("FAILED %s: %s\n", failure.check.c_str(), failure.detail.c_str());
        ok = false;
    }
    const fwhost::CoordinationRecord& last = recording.coordination.back();
    for (std::size_t i = 0; i < summary.agents.size(); ++i) {
        if (!summary.agents[i].controlled || summary.agents[i].arrived) {
            continue;
        }
        ++stranded;
        const fwhost::OrderRecord& order = last.orders[i];
        const bool told = order.status == flightweave::Status::Blocked && order.host_assist &&
                          order.limiting_kind == flightweave::Entity::Agent;
        std::printf("agent %u did not arrive: %.2f m short, last order %s%s\n",
                    static_cast<unsigned>(summary.agents[i].id), summary.agents[i].final_distance,
                    order.status == flightweave::Status::Blocked ? "Blocked" : "not Blocked",
                    order.host_assist ? " with host_assist" : "");
        if (!honest || !told) {
            ok = false;
        }
    }
    std::printf("crowded %lu%s: arrived %u of %u, %u stranded; min swept gap %.3f m (required "
                "%.2f m); %.2f s simulated; state hash %016llx",
                agents, exchange ? " with berths handed on" : "", summary.arrived,
                summary.controlled, stranded, summary.min_gap.gap, summary.required_gap,
                simulator.time(), static_cast<unsigned long long>(simulator.state_hash()));
    if (exchange) {
        std::printf("; %zu blocked agents helped, %zu berths reassigned", hand_on.exchanges(),
                    hand_on.moved());
    }
    std::printf("\n");
    if (shuffle) {
        fwhost::CoreCoordinator again(fwhost::scenario_config(scenario),
                                      fwhost::scenario_limits(scenario));
        fwhost::SimOptions options;
        options.snapshot.shuffle_seed = 0x5eedULL;
        options.record = false;
        fwhost::Simulator shuffled(scenario, again, options);
        shuffled.run();
        const bool same = shuffled.state_hash() == simulator.state_hash() &&
                          shuffled.physics_tick() == simulator.physics_tick();
        std::printf("shuffled snapshot arrays: state hash %016llx after %llu ticks, %s\n",
                    static_cast<unsigned long long>(shuffled.state_hash()),
                    static_cast<unsigned long long>(shuffled.physics_tick()),
                    same ? "the same run" : "A DIFFERENT RUN");
        ok = ok && same;
    }
    std::printf("%s\n", ok ? "ok" : "FAILED");
    return ok ? 0 : 1;
}
