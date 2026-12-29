// Missions: several groups on moving frames with a membership that changes on tick
// boundaries (Acceptance A04).
//
// A Scenario (scenario.h) is one school and its berths. A Mission is what a fleet manager
// would hand the library over a minute or two: vessels and rendezvous points that move, groups
// whose frames ride on them, and for every drone a plan of which group and which station it
// has from when. Everything is plain data that is known in advance to the HOST only: the
// library is given, tick by tick, the membership and the tracks as they are at that instant
// and nothing of what follows.
//
// The flight uses the same seams as the school runs: a Pilot per body advances its own state
// (no velocity is ever written), flightweave::step is called once per coordination tick on
// one snapshot of all groups, and everything asserted afterwards is read from the realised
// 60 Hz trajectories with the chord sweep of clearance.h.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/pilot.h"
#include "flightweave_host/scenario.h"

namespace fwhost {

// From `from` seconds on the track has this velocity. It changes on the physics tick at or
// after `from`, at once: a track is a kinematic body, not a pilot.
struct TrackLeg {
    double from = 0;  // s
    Vec3 velocity{};  // m/s
};

// A vessel or a rendezvous point: where a group's frame is.
struct TrackSpec {
    std::string name;
    // With a body (radius > 0) it is given to the library as a Contact of this id whose
    // motion is certain (ContactKind::Obstacle), groups on it are anchored to that contact,
    // and the checker sweeps every agent against it. Without one it is a point given as a
    // Frame track.
    Id contact = no_id;
    double radius = 0;  // m
    Vec3 start{};       // m, at t = 0
    std::vector<TrackLeg> legs;  // ascending `from`; the first applies from t = 0
};

struct MissionGroup {
    Id id = no_id;
    flightweave::GroupMode mode = flightweave::GroupMode::Escort;
    // The frame: a track of the mission, or a fixed point.
    bool on_track = true;
    std::size_t track = 0;
    Vec3 origin{};  // m, the frame origin when not on a track
    double standoff = 0;
    flightweave::Style style = flightweave::Style::loose();
};

// From the first coordination tick at or after `from` the agent is a member of `group` with
// this station (slot offset in the group frame's axes).
struct Assignment {
    double from = 0;  // s
    Id group = no_id;
    Vec3 slot{};  // m
};

struct MissionAgent {
    Id id = no_id;
    Vec3 start{};
    Vec3 start_velocity{};
    double radius = 0;
    flightweave::Ability ability{};
    std::vector<Assignment> plan;  // ascending `from`; the first applies from t = 0
};

// "At this time this agent must have been on its station for the hold time": inside the
// position tolerance of track position + slot and below the speed tolerance RELATIVE TO THE
// TRACK. Evaluated on truth states.
struct StationCheck {
    std::string label;
    double time = 0;  // s
    Id agent = no_id;
};

struct Mission {
    std::string name;
    std::uint64_t seed = 0;
    int physics_hz = 60;
    int coordination_hz = 20;
    double duration = 0;  // s
    double min_surface_gap = 1.0;   // m, swept
    double acceleration_limit = 2;  // m/s^2
    FinishSpec station{};           // tolerances of a station check
    std::vector<TrackSpec> tracks;
    std::vector<MissionGroup> groups;
    std::vector<MissionAgent> agents;
    std::vector<StationCheck> checks;
};

// --- What a flight leaves behind ---------------------------------------------------------

struct MissionFrame {
    std::uint64_t tick = 0;
    double time = 0;
    std::vector<Vec3> position;  // parallel to Mission::agents
    std::vector<Vec3> velocity;
    std::vector<Vec3> track_position;  // parallel to Mission::tracks
    std::vector<Vec3> track_velocity;  // the velocity it has over the step that FOLLOWS
    std::vector<char> saturated;       // the pilot was cut back in the step that ended here
};

struct MissionTick {
    std::uint64_t physics_tick = 0;
    flightweave::Tick tick = 0;
    bool committed = false;
    flightweave::Result result{};
    // What the snapshot said: each agent's group and slot at this tick (parallel to agents).
    std::vector<Id> group;
    std::vector<Vec3> slot;
    // What came back, as it came: every Guidance of the output span, in output order.
    std::vector<flightweave::Guidance> output;
    std::vector<flightweave::Event> events;
    std::vector<flightweave::GroupReport> reports;
    std::uint64_t command_hash = 0;  // flightweave::hash of the output
    std::uint64_t memory_hash = 0;   // flightweave::hash of the Memory after the tick
};

struct MissionRecording {
    int physics_hz = 0;
    int coordination_hz = 0;
    std::vector<MissionFrame> frames;
    std::vector<MissionTick> ticks;
    std::vector<double> step_seconds;  // wall time of each flightweave::step
};

struct MissionOptions {
    // Non-zero: the agent, group and contact arrays of every snapshot are shuffled,
    // differently every tick. Nothing may change.
    std::uint64_t shuffle_seed = 0;
};

MissionRecording fly_mission(const Mission& mission, const MissionOptions& options = {});

// Where a track is and how fast it moves at physics tick `tick` (the same arithmetic the
// flight uses, so a checker never has to guess).
struct TrackState {
    Vec3 position{};
    Vec3 velocity{};
};
std::vector<TrackState> track_states(const TrackSpec& track, int physics_hz,
                                     std::uint64_t ticks);
// The assignment in force at `time`, or nullptr before the first.
const Assignment* assignment_at(const MissionAgent& agent, double time);

// --- Evaluation --------------------------------------------------------------------------

struct StationOutcome {
    StationCheck check;
    Id group = no_id;
    bool on_station = false;
    double position_error = 0;  // m, at the check time
    double relative_speed = 0;  // m/s, relative to the track
    double absolute_speed = 0;  // m/s, in the reference frame
    double held_for = 0;        // s, without a break up to the check time
    // The order in force then.
    flightweave::OrderKind order = flightweave::OrderKind::None;
    flightweave::Entity anchor_kind = flightweave::Entity::None;
    Id anchor = no_id;
    double order_velocity_error = 0;  // m/s, |order target velocity - track velocity|
    double rest_velocity_error = 0;   // m/s, |order rest velocity - track velocity|
};

// What a change of a track's velocity did to the agents that were holding stations on it.
struct TrackChangeOutcome {
    std::string track;
    double time = 0;          // s, when the velocity changed
    double step = 0;          // m/s, size of the change
    std::uint32_t agents = 0;  // on station on that track at that moment
    double largest_error = 0;  // m, furthest any of them got from its station afterwards
    Id largest_error_id = no_id;
    double regained_after = 0;  // s until the last of them was back inside the tolerances
    bool regained = false;      // all of them were, before their assignment or the run ended
};

struct MembershipChange {
    flightweave::Tick tick = 0;
    double time = 0;
    Id agent = no_id;
    Id from = no_id;
    Id to = no_id;
};

struct MissionSummary {
    std::string mission;
    std::uint64_t seed = 0;
    int physics_hz = 0;
    int coordination_hz = 0;
    double run_time = 0;
    std::uint64_t physics_ticks = 0;
    std::uint64_t coordination_ticks = 0;
    std::uint64_t rejected_ticks = 0;
    std::uint64_t final_memory_hash = 0;
    std::uint64_t commands_hash = 0;  // over every tick's command hash, in order

    double required_gap = 0;
    GapRecord min_gap;          // any pair
    GapRecord min_gap_same;     // two agents of one group at that moment
    GapRecord min_gap_cross;    // two agents of different groups at that moment
    GapRecord min_gap_vessel;   // an agent and a track with a body
    double peak_acceleration = 0;
    Id peak_acceleration_id = no_id;
    double peak_acceleration_time = 0;
    double peak_speed = 0;  // m/s, in the reference frame
    Id peak_speed_id = no_id;
    // m/s, relative to the velocity of the agent's own group frame at that moment, which is
    // what Ability::max_speed limits.
    double peak_frame_speed = 0;
    Id peak_frame_speed_id = no_id;
    double largest_step = 0;  // m, largest displacement of any agent in one physics step
    std::uint64_t saturation_ticks = 0;
    double blocked_time = 0;
    double waiting_time = 0;
    std::uint64_t host_assist_ticks = 0;
    std::array<std::uint64_t, status_count> status_counts{};
    std::uint32_t slot_changes = 0;  // stations changed by the host's plan

    // Orders.
    std::uint64_t orders_expected = 0;  // active agents x committed ticks
    std::uint64_t orders_received = 0;
    // Agent-ticks on which the order names an agent of ANOTHER group as what limits it.
    std::uint64_t cross_group_limited = 0;
    std::vector<Id> cross_group_limiters;  // which agents of other groups were named
    std::vector<MembershipChange> changes;  // as the library's events reported them
    std::uint32_t same_tick_swaps = 0;      // ticks with a join and a leave of one group
    std::vector<StationOutcome> stations;
    std::vector<TrackChangeOutcome> track_changes;

    std::vector<Failure> failures;
    std::vector<std::string> notes;
    bool passed() const { return failures.empty(); }
};

// Checks, all on the recording:
//   continuity   every agent in every frame, consecutive ticks, no step longer than its speed
//                allows (pose jump);
//   limits       no velocity change beyond the acceleration limit, and no speed relative to
//                the agent's own group frame above its Ability::max_speed;
//   clearance    swept gap >= min_surface_gap for every agent pair and every agent-vessel
//                pair over every substep;
//   orders       every committed tick returns exactly one Guidance per agent of the
//                snapshot, ids ascending, each agent's own id, an order other than None, the
//                group the snapshot gave it, all numbers finite, acceleration within its cap;
//                no tick is rejected;
//   membership   the library's events are exactly the changes of the host's plan (one Moved,
//                Joined or Left per change, at its tick, in ascending id), and an agent whose
//                assignment did not change keeps a Hold it had;
//   stations     every StationCheck holds, with a Hold order on the right anchor whose target
//                and rest velocity are the track's; and after every change of a track's
//                velocity the agents that were on station on it are back inside the
//                tolerances before their assignment or the run ends.
MissionSummary evaluate_mission(const Mission& mission, const MissionRecording& recording);

std::string format_mission_summary(const MissionSummary& summary);

// First coordination tick at which the two recordings differ in the commands issued or in
// the Memory hash; `diverged` false if none.
struct MissionDivergence {
    bool diverged = false;
    flightweave::Tick tick = 0;
    std::size_t compared = 0;
};
MissionDivergence first_divergence(const MissionRecording& a, const MissionRecording& b);

// Smallest swept gap between an agent of `a` and an agent of `b`, two recordings of the same
// duration flown separately (what would have happened had neither seen the other).
GapRecord cross_sweep(const Mission& mission_a, const MissionRecording& a,
                      const Mission& mission_b, const MissionRecording& b);

// Smallest swept gap in ONE recording between an agent for which a(id) holds and one for
// which b(id) holds.
GapRecord min_gap_between(const Mission& mission, const MissionRecording& recording,
                          bool (*a)(Id), bool (*b)(Id));

// The mission with only the agents for which keep(id) is true.
Mission mission_subset(const Mission& mission, bool (*keep)(Id));

// CSV trace in the columns of trace.h (kind is agent or vessel; `finish` is the station of
// the moment). With `relative_to` a track index, positions and velocities are given in the
// frame that moves with that track, which is where a formation is easiest to look at.
bool write_mission_trace(const std::string& path, const Mission& mission,
                         const MissionRecording& recording, std::uint32_t every = 3,
                         std::size_t relative_to = static_cast<std::size_t>(-1));

// --- A04 ---------------------------------------------------------------------------------

// Six escorts (201..206) on stations 30 m round a leader vessel that keeps 6 m/s; four are
// sent to stations round a second vessel that is under way elsewhere, two stay; two of them
// change places in one tick (one leaves the leader's group for the target's, the other the
// reverse); the target vessel changes its velocity; the four are recalled to the leader,
// which has gone on in the meantime; and a second swarm (301..306, a School bound for fixed
// berths) flies through the formation.
Mission a04_mission();
bool a04_is_escort(Id id);
bool a04_is_second_swarm(Id id);

}  // namespace fwhost
