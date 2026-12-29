// CSV traces of a recorded run.
//
// A trace is written from the Recording after the fact. Writing one, with or without a
// filter, cannot change an outcome, because nothing in the simulation ever sees the writer.
//
// Columns (one row per body per traced physics tick):
//   tick, time          physics tick and seconds
//   kind                agent | obstacle | intruder
//   id, group           group is empty for ungrouped bodies
//   phase               flightweave::Phase of the order in force
//   x, y, z             truth position, m
//   vx, vy, vz          truth (achieved) velocity, m/s
//   order               flightweave::OrderKind of the order in force
//   ref_vx..ref_vz      the reference (commanded) velocity the pilot steered to, m/s
//   ax, ay, az          achieved acceleration over the step that ended at this tick, m/s^2
//   status, reason      of the order in force
//   limit_kind, limit_id  the entity the library named as limiting, if any
//   closest_gap         realised swept surface gap to the nearest body over that step, m
//   closest_kind, closest_id  which body that was
//   saturated           1 if the pilot was cut back by its limits during that step
//   radius              m
//   finish_x..finish_z  the agent's own finish, m
// Obstacles are written once, at the first traced tick; the intruder at every traced tick on
// which it exists.
#pragma once

#include <cstdint>
#include <iosfwd>
#include <string>

#include "flightweave_host/clearance.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

namespace fwhost {

struct TraceOptions {
    // Write only this agent's rows (obstacles and the intruder are still written).
    Id only_agent = no_id;
    // Write every Nth physics tick; the last tick is always written.
    std::uint32_t every = 1;
};

struct TraceStats {
    std::uint64_t rows = 0;
    std::uint64_t agent_rows = 0;
};

const char* trace_header();

TraceStats write_trace(std::ostream& out, const Scenario& scenario, const Recording& recording,
                       const ClearanceReport& clearance, const TraceOptions& options = {});
// The same into a file; false if it cannot be written.
bool write_trace_file(const std::string& path, const Scenario& scenario,
                      const Recording& recording, const ClearanceReport& clearance,
                      const TraceOptions& options = {}, TraceStats* stats = nullptr);

}  // namespace fwhost
