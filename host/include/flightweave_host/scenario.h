// What a run is about: who flies from where to where, what stands in the way, what crosses,
// and what counts as finished. A Scenario is plain data; builders return Scenarios, never
// results, so every variant goes through the same simulator, checker and evaluation.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "flightweave/math.h"
#include "flightweave/snapshot.h"
#include "flightweave/types.h"

namespace fwhost {

using flightweave::Id;
using flightweave::no_id;
using flightweave::Vec3;

struct AgentSpec {
    Id id = no_id;
    // Member of Scenario::group (its finish is its berth), or an ungrouped agent with a
    // fixed destination.
    bool grouped = false;
    // false: a ballistic non-participant. It keeps its start velocity for ever, is given to
    // the library as FlightState::Uncontrolled, and is not expected to arrive anywhere.
    bool controlled = true;
    Vec3 start{};           // m
    Vec3 start_velocity{};  // m/s, an initial condition
    Vec3 finish{};          // m
    double radius = 0;      // m
    flightweave::Ability ability{};
    double deadline = 0;    // s: it must have completed its final hold by then
};

struct ObstacleSpec {
    Id id = no_id;
    Vec3 center{};
    double radius = 0;
};

// The optional crossing vessel. It does not exist before it appears; afterwards it keeps its
// velocity and never yields.
struct IntruderSpec {
    Id id = no_id;
    double appears = 0;  // s
    Vec3 position{};     // m, at the moment it appears
    Vec3 velocity{};     // m/s
    double radius = 0;   // m
    bool cooperative = false;
};

struct FinishSpec {
    double position_tolerance = 1.0;  // m, from its own finish
    double speed_tolerance = 0.15;    // m/s, strictly below
    double hold = 2.0;                // s, both at once, at the end of the run
};

struct Scenario {
    std::string name;
    std::uint64_t seed = 0;
    int physics_hz = 60;
    int coordination_hz = 20;
    double max_duration = 90;  // s; the run ends here at the latest

    // Acceptance limits of the reference host.
    double min_surface_gap = 1.0;   // m, swept, between any two spheres
    double speed_limit = 14.0;      // m/s
    double acceleration_limit = 2;  // m/s^2

    bool has_group = false;
    Id group = no_id;
    Vec3 group_origin{};  // m; berths are given to the library as offsets from here

    std::vector<AgentSpec> agents;
    std::vector<ObstacleSpec> obstacles;

    bool has_intruder = false;  // the scenario describes one
    IntruderSpec intruder{};
    bool crossing = false;      // ... and this run uses it
    double intruder_shift = 0;  // s, added to IntruderSpec::appears (same appearance point)

    FinishSpec finish{};

    // A03, last case: separation cannot be kept. The run must report the conflict on the
    // first decision with a finite bounded order; it is excluded from the collision-free and
    // arrival checks.
    bool expect_unavoidable = false;
};

struct LoadResult {
    bool ok = false;
    Scenario scenario;
    std::string error;
};

// Reads the school.json layout. The crossing is loaded but off (Scenario::crossing false).
LoadResult parse_scenario(std::string_view json_text, std::string name);
LoadResult load_scenario(const std::string& path);

// --- Variants. Each returns a changed copy.
// Crossing intruder on or off, with its appearance delayed (or advanced) by `shift` seconds.
Scenario with_crossing(Scenario scenario, bool enabled, double shift = 0.0);
// One agent's acceleration and braking limits. Returns the scenario unchanged if the id is
// unknown; `found`, if given, says which.
Scenario with_ability(Scenario scenario, Id agent, double max_acceleration, double max_braking,
                      bool* found = nullptr);
// Deadline of the run and of every agent.
Scenario with_deadline(Scenario scenario, double seconds);
// A02: agent 107 limited to 0.5 m/s^2 for acceleration and braking, 150 s deadline.
Scenario a02_weak_member(Scenario school);
// The same scene with every position moved by `offset` (A05, origin shift).
Scenario with_origin_shift(Scenario scenario, Vec3 offset);
// The same scene with its axes permuted: new component i is old component source[i].
// {1, 2, 0} turns an encounter along X into one along Z and keeps the frame right-handed.
Scenario with_axes_permuted(Scenario scenario, std::array<int, 3> source);

// --- A03 builders. Two agents of radius 3.3 m, ids 1 and 2, school limits (14 m/s, 2 m/s^2;
// the brief gives none for A03), 60 s deadline.
// (-80,0,0) and (+80,0,0), velocities (+8,0,0) and (-8,0,0), destinations exchanged.
Scenario head_on_pair();
// The second one carries on ballistically as a non-participant.
Scenario head_on_ballistic();
// Either of the above with the encounter along Z.
Scenario head_on_vertical(bool ballistic = false);
// Starting at +-5 m: unavoidable. Scenario::expect_unavoidable is set.
Scenario head_on_unavoidable();

// --- Ground truth shared by the simulator and the checkers.
struct IntruderState {
    bool present = false;
    Vec3 position{};
    Vec3 velocity{};
    double radius = 0;
};
// Where the intruder is at `time`, if this run uses it and it has appeared.
IntruderState intruder_at(const Scenario& scenario, double time);
// When the run ends at the latest: the largest deadline.
double run_duration(const Scenario& scenario);
// Index into Scenario::agents, or agents.size() when unknown.
std::size_t find_agent(const Scenario& scenario, Id id);

}  // namespace fwhost
