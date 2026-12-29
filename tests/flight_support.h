// Test support: whole flights on the reference host with the real library, and what the
// regression tests read from them. Realised trajectories only; the clearance figures come
// from the host's independent swept checker.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

namespace flight_test {

struct Flight {
    fwhost::Scenario scenario;
    fwhost::Recording recording;
    fwhost::ClearanceReport clearance;
    fwhost::Summary summary;
    std::vector<flightweave::AgentDebug> debug;  // every guided agent, every committed tick
    std::uint64_t state_hash = 0;
};

// fixtures/school.json, crossing off.
inline fwhost::Scenario school() {
    const fwhost::LoadResult loaded =
            fwhost::load_scenario(std::string(FLIGHTWEAVE_FIXTURE_DIR) + "/school.json");
    return loaded.ok ? loaded.scenario : fwhost::Scenario{};
}

// Flies `scenario` to its end with flightweave::step and the given simulator options.
inline Flight fly(const fwhost::Scenario& scenario, fwhost::SimOptions options = {},
                  const flightweave::Config* config = nullptr) {
    Flight flight;
    flight.scenario = scenario;
    fwhost::CoreCoordinator coordinator(config != nullptr ? *config
                                                          : fwhost::scenario_config(scenario),
                                        fwhost::scenario_limits(scenario));
    coordinator.enable_debug();
    fwhost::Simulator simulator(scenario, coordinator, options);
    simulator.run();
    flight.recording = simulator.recording();
    flight.clearance = fwhost::check_clearance(scenario, flight.recording);
    flight.summary = fwhost::evaluate(scenario, flight.recording, flight.clearance);
    flight.debug = coordinator.debug_log();
    flight.state_hash = simulator.state_hash();
    return flight;
}

// Index of `id` in the recording's agent order.
inline std::size_t index_of(const Flight& flight, flightweave::Id id) {
    for (std::size_t k = 0; k < flight.recording.ids.size(); ++k) {
        if (flight.recording.ids[k] == id) {
            return k;
        }
    }
    return flight.recording.ids.size();
}

// Agent coordination ticks on which an order with `status` was issued.
inline std::uint64_t count_status(const Flight& flight, flightweave::Status status) {
    std::uint64_t count = 0;
    for (const fwhost::CoordinationRecord& record : flight.recording.coordination) {
        for (const fwhost::OrderRecord& order : record.orders) {
            if (order.present && order.fresh && order.status == status) {
                ++count;
            }
        }
    }
    return count;
}

// All failures of a summary in one string, for a readable test message.
inline std::string failures_of(const fwhost::Summary& summary) {
    std::string text;
    for (const fwhost::Failure& failure : summary.failures) {
        text += failure.check + ": " + failure.detail + "\n";
    }
    return text;
}

}  // namespace flight_test
