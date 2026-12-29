// "Would the intruder have hit the baseline?" (Acceptance A01, last bullet.)
//
// The crossing run only proves something if the school had to react. This analysis sweeps
// the intruder, on its own straight track, through the trajectories RECORDED in a baseline
// run without it, using the same swept check as the clearance report.
//
//   * If, on the nominal schedule, the baseline would have come inside the required gap, the
//     crossing run necessarily exercises avoidance.
//   * If not, the analysis finds the change of appearance time that makes the intruder meet
//     a baseline trajectory: for every recorded agent position it computes where along the
//     intruder's track that position projects, how far off the track it lies, and when the
//     intruder would have to appear to be abeam of it at that instant. The position nearest
//     the track wins (among near-equal ones, the smallest change of schedule). The shift is
//     rounded to a whole physics tick and then confirmed by a full sweep.
// The shift moves the appearance TIME only; the appearance point and velocity are untouched.
#pragma once

#include "flightweave_host/clearance.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

namespace fwhost {

// Smallest swept gap between the intruder (as `scenario` schedules it: crossing on, with
// its shift) and the agents of `baseline`. gap is infinity if there is no intruder.
GapRecord sweep_intruder(const Scenario& scenario, const Recording& baseline,
                         double tolerance = 1e-4);

struct InterceptAnalysis {
    bool has_intruder = false;
    double required_gap = 0;  // m: below this the baseline "would have been hit"
    // Nominal schedule (shift 0).
    GapRecord nominal;
    bool nominal_intercepts = false;
    // The schedule change that intercepts the baseline.
    bool shift_found = false;
    double shift = 0;        // s, to add to the appearance time
    GapRecord shifted;       // the sweep with that shift
    std::uint32_t shifted_agents_inside = 0;  // baseline agents that would come inside the gap
};

// `scenario` is the scenario of the baseline run or its crossing variant; only its geometry
// and intruder description are used.
InterceptAnalysis analyze_intercept(const Scenario& scenario, const Recording& baseline);

}  // namespace fwhost
