// Acceptance A01 flown inside the test program, for what the runner's pass/fail does not
// assert: the two defects of the first flight (docs/design.md, section 15).
//
//   * Tracking error. The safety argument assumes pilots follow the reference motion within
//     Safety::tracking_tolerance, and keep station within the hold allowance. The first
//     flights had 0.39 m to 0.50 m on agents changing candidate every tick near their berths.
//   * Blocked with no limiter named (agent 124 in the first flight). In A01 nothing should
//     be Blocked at all, and whatever is not Valid must say what it is waiting for.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>

#include "flight_support.h"

using namespace flight_test;
using flightweave::Entity;
using flightweave::OrderKind;
using flightweave::Reason;
using flightweave::Status;

namespace {

struct TrackingPeaks {
    double moving = 0;   // m, pilot's error against the reference of a Velocity / Coast / Stop
    double holding = 0;  // m, pilot's distance from the point of a Hold
    double planned = 0;  // m, the library's own measure: realised vs planned, one tick on
    double lowest_scale = 1;
};

TrackingPeaks tracking_peaks(const Flight& flight) {
    TrackingPeaks peaks;
    const fwhost::Recording& recording = flight.recording;
    for (std::size_t f = 1; f < recording.frames.size(); ++f) {
        const fwhost::Frame& frame = recording.frames[f];
        // The sample reports the step that ended at this tick; the order in force during
        // that step is the one of the coordination tick at or before its start.
        const fwhost::CoordinationRecord* record =
                fwhost::coordination_at(recording, frame.tick - 1);
        if (record == nullptr) {
            continue;
        }
        for (std::size_t i = 0; i < frame.agents.size() && i < record->orders.size(); ++i) {
            const double error = frame.agents[i].tracking_error;
            if (record->orders[i].kind == OrderKind::Hold) {
                peaks.holding = error > peaks.holding ? error : peaks.holding;
            } else {
                peaks.moving = error > peaks.moving ? error : peaks.moving;
            }
        }
    }
    for (const flightweave::AgentDebug& record : flight.debug) {
        peaks.planned = record.tracking_error > peaks.planned ? record.tracking_error
                                                              : peaks.planned;
        peaks.lowest_scale = record.authority_scale < peaks.lowest_scale ? record.authority_scale
                                                                         : peaks.lowest_scale;
    }
    return peaks;
}

void check_flight(const Flight& flight) {
    const flightweave::Config config = fwhost::scenario_config(flight.scenario);
    INFO(failures_of(flight.summary));
    REQUIRE(flight.summary.passed());
    CHECK(flight.summary.arrived == 30);

    // --- Tracking error within what the design assumes.
    const TrackingPeaks peaks = tracking_peaks(flight);
    INFO("tracking error: moving " << peaks.moving << " m, holding " << peaks.holding
                                   << " m, planned " << peaks.planned << " m");
    // The figure the design record quotes against the 0.25 m tolerance: the largest error any
    // pilot reported, holding included. (A Hold may formally use the wider hold allowance;
    // the first flights' 0.31 m to 0.50 m were agents entering and leaving their holds.)
    CHECK(flight.summary.max_tracking_error <= config.safety.tracking_tolerance);
    CHECK(peaks.holding <= config.safety.tracking_tolerance);
    // On a Velocity, Coast or Stop order the reference host reproduces the reference motion
    // to rounding: the path that was checked is the path that is flown. More than that means
    // the order and the checked path have come apart.
    CHECK(peaks.moving <= 1e-6);
    // The library's own measure stays below its derating threshold, so no agent was ever
    // derated for tracking and none reported LimitedAuthority.
    CHECK(peaks.planned <= config.safety.tracking_tolerance / 2.0);
    CHECK(peaks.lowest_scale == 1.0);
    CHECK(count_status(flight, Status::LimitedAuthority) == 0);
    CHECK(flight.summary.saturation_ticks == 0);

    // --- No Blocked, and nothing unexplained.
    CHECK(count_status(flight, Status::Blocked) == 0);
    CHECK(count_status(flight, Status::UnavoidableConflict) == 0);
    CHECK(flight.summary.host_assist_ticks == 0);
    std::uint64_t unexplained = 0;
    for (const fwhost::CoordinationRecord& record : flight.recording.coordination) {
        for (const fwhost::OrderRecord& order : record.orders) {
            if (!order.present || !order.fresh || order.status == Status::Valid) {
                continue;
            }
            // Anything else has to name a cause: a reason, and for a stall the body that
            // limits it.
            const bool stalled =
                    order.status == Status::Waiting || order.status == Status::Blocked;
            if (order.reason == Reason::None ||
                (stalled && order.reason != Reason::RestTransition &&
                 order.limiting_kind == Entity::None)) {
                ++unexplained;
            }
        }
    }
    CHECK(unexplained == 0);
}

}  // namespace

TEST_CASE("A01 baseline: tracking error stays inside the tolerance, nothing is Blocked",
          "[flight][a01]") {
    check_flight(fly(fwhost::with_crossing(school(), false)));
}

TEST_CASE("A01 crossing: tracking error stays inside the tolerance, nothing is Blocked",
          "[flight][a01]") {
    const Flight flight = fly(fwhost::with_crossing(school(), true));
    check_flight(flight);
    // The crossing run is only a test of avoidance if the intruder was really there.
    CHECK(flight.clearance.agent_intruder.gap < 50.0);
    CHECK(flight.clearance.agent_intruder.gap >= 1.0);
}
