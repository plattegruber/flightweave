// Acceptance evaluation of one recorded run, and its summary.
//
// Everything is derived from the recording: positions and velocities at the physics ticks
// and the orders that were in force. Accelerations are recomputed from consecutive
// velocities rather than taken from the pilot's own report, so a pilot cannot hide an
// impulse.
//
// A run PASSES when all of these hold (Acceptance A01, with the scenario's numbers):
//   arrival     every controlled agent ends the run within finish.position_tolerance of its
//               own finish and below finish.speed_tolerance, has been so without a break for
//               the final finish.hold seconds or longer, and completed that hold no later
//               than its deadline;
//   clearance   the swept surface gap never drops below min_surface_gap, for agent-agent,
//               agent-obstacle and agent-intruder pairs, the final hold included;
//   limits      speed <= speed_limit and |acceleration| <= the smaller of acceleration_limit
//               and the agent's own Ability, at every physics tick;
//   continuity  one continuous trajectory per id: every agent is in every frame, frames are
//               consecutive ticks, no velocity change exceeds what the acceleration limit
//               allows in one step and no position moves further than its speed allows;
//   orders      every committed tick gave every agent an order, and no order held a
//               non-finite number.
// For Scenario::expect_unavoidable the arrival and clearance checks are replaced by: every
// controlled agent's first order reports Status::UnavoidableConflict and is finite and
// within its acceleration cap.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "flightweave_host/clearance.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

namespace fwhost {

inline constexpr std::size_t status_count = 8;  // values of flightweave::Status

struct AgentOutcome {
    Id id = no_id;
    bool controlled = true;
    bool arrived = false;      // completed its final hold, still holding at the end
    double arrival_time = 0;   // s, when that hold completed (valid if arrived)
    double deadline = 0;       // s
    double final_distance = 0;  // m, from its finish at the end of the run
    double final_speed = 0;     // m/s
    double peak_speed = 0;      // m/s
    double mean_moving_speed = 0;  // m/s, path length / time spent above the speed tolerance
    double peak_acceleration = 0;  // m/s^2
    double path_length = 0;        // m
    double min_gap = flightweave::infinity;  // m, to anything
    BodyKind min_gap_kind = BodyKind::None;
    Id min_gap_other = no_id;
    double min_gap_time = 0;
    double max_tracking_error = 0;  // m, as reported by its pilot
    std::uint64_t saturation_ticks = 0;
    double blocked_time = 0;  // s with Status::Blocked
    double waiting_time = 0;  // s with Status::Waiting
};

struct Failure {
    std::string check;   // arrival, clearance, limits, continuity, orders, conflict-report
    std::string detail;
};

struct Summary {
    std::string scenario;
    std::string coordinator;
    std::uint64_t seed = 0;
    int physics_hz = 0;
    int coordination_hz = 0;
    bool crossing = false;
    double intruder_shift = 0;

    double run_time = 0;      // s, simulated
    double wall_seconds = 0;  // s, measured by the caller; not part of any hash
    std::uint64_t physics_ticks = 0;
    std::uint64_t coordination_ticks = 0;
    std::uint64_t rejected_ticks = 0;
    std::uint64_t final_state_hash = 0;

    GapRecord min_gap;  // overall minimum swept gap and who was involved
    GapRecord min_gap_agents;
    GapRecord min_gap_obstacle;
    GapRecord min_gap_intruder;
    double required_gap = 0;

    std::uint32_t controlled = 0;
    std::uint32_t arrived = 0;
    double arrival_time = 0;  // s, when the last agent completed its hold (if all arrived)
    std::uint64_t saturation_ticks = 0;  // agent physics ticks with a saturated pilot
    double blocked_time = 0;             // agent-seconds with Status::Blocked
    double waiting_time = 0;
    double peak_acceleration = 0;
    Id peak_acceleration_id = no_id;
    double peak_acceleration_time = 0;
    double peak_speed = 0;
    Id peak_speed_id = no_id;
    double peak_speed_time = 0;
    double max_tracking_error = 0;
    Id max_tracking_error_id = no_id;
    // Agent coordination ticks by flightweave::Status of the order issued.
    std::array<std::uint64_t, status_count> status_counts{};
    std::uint64_t host_assist_ticks = 0;
    std::uint32_t slot_changes = 0;  // release B; always 0 here

    // A05, filled by whoever made the comparison (evaluate() does not): the run was saved,
    // restored and flown again, and compared tick by tick with the run it was saved from.
    struct Replay {
        bool checked = false;
        double saved_at = 0;            // s
        std::size_t ticks_compared = 0;  // physics ticks present in both runs
        bool diverged = false;
        std::uint64_t first_divergent_tick = 0;  // physics tick; valid if diverged
        Id first_divergent_agent = no_id;        // if it was a command that differed first
    } replay;

    std::vector<AgentOutcome> agents;
    std::vector<Failure> failures;   // empty: the run passed
    std::vector<std::string> notes;  // not failures: rejected ticks, conflict statuses, ...

    bool passed() const { return failures.empty(); }
};

Summary evaluate(const Scenario& scenario, const Recording& recording,
                 const ClearanceReport& clearance);

// Human-readable, several lines; `per_agent` adds one line per agent.
std::string format_summary(const Summary& summary, bool per_agent = false);
// The same content as one JSON object.
std::string summary_json(const Summary& summary);

}  // namespace fwhost
