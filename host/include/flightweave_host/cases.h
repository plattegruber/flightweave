// The acceptance cases A02 to A05 as batteries of flights with their assertions.
//
// Each case flies what docs/brief/Acceptance.md describes on the reference host with the
// real library, reads everything it asserts from the realised 60 Hz trajectories (clearance
// through the independent swept checker of clearance.h) and from the orders as they were
// issued, and returns the text a person should read together with the list of assertions
// that failed. A case passes when that list is empty. Nothing here is tuned to a scene: the
// thresholds are the scenario's own (required gap, tolerances, deadlines) and the limits the
// agents were given.
//
// flightweave_school --case a02|a03|a04|a05 prints the report and exits non-zero when the
// case fails; ctest runs those under the label `acceptance`.
#pragma once

#include <string>
#include <vector>

#include "flightweave_host/acceptance.h"
#include "flightweave_host/scenario.h"

namespace fwhost {

struct CaseOptions {
    // Not empty: the traces of the main runs are written into this directory (CSV in the
    // layout of trace.h, for tools/plot_trace.py).
    std::string output_dir;
};

struct CaseReport {
    std::string name;
    std::string text;               // the whole report, ready to print
    std::vector<Failure> failures;  // empty: the case passed
    bool passed() const { return failures.empty(); }
};

// A02, weaker member: the A01 school (baseline and crossing) with agent 107 limited to
// 0.5 m/s^2 of acceleration and braking and a 150 s deadline, each compared with the same
// run at full ability. `school` is fixtures/school.json.
CaseReport run_a02(const Scenario& school, const CaseOptions& options = {});

// A03, encounters: the head-on exchange, with a ballistic second body, with the axes
// permuted both ways, and the unavoidable +-5 m version.
CaseReport run_a03(const CaseOptions& options = {});

// A04, membership and moving home: mission.h's a04_mission().
CaseReport run_a04(const CaseOptions& options = {});

// A05, replay and bad inputs, on the A01 baseline. `school` is fixtures/school.json.
CaseReport run_a05(const Scenario& school, const CaseOptions& options = {});

// The tolerance A05 holds the relative paths to when the reference origin is moved by
// a05_origin_shift, at the start of the run or in the middle of it with rebase().
inline constexpr double a05_shift_tolerance = 1e-6;  // m
inline constexpr Vec3 a05_origin_shift{1e5, -2e5, 3e4};  // m

}  // namespace fwhost
