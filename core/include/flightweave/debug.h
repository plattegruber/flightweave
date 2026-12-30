// Optional per-agent detail: why did this drone change course?
//
// Off by default. Give the Workspace a sink (Workspace::set_debug_sink) and step() fills one
// record per guided agent, in ascending id. Debug output is written from values that were
// computed anyway: turning it on, off, or filtering it to one agent cannot change any order,
// any Memory or the Result. A sink that is too small truncates the records and counts the
// rest; it never rejects a tick.
#pragma once

#include <cstdint>

#include "flightweave/math.h"
#include "flightweave/status.h"
#include "flightweave/types.h"

namespace flightweave {

// Which test turned a manoeuvre down.
enum class Check : std::uint8_t {
    None,
    Invariant,  // its contingency meets a cooperating agent's plan or an obstacle
    CleanStop,  // its contingency meets traffic within the dwell time
    Intent,     // carrying on with it is predicted to lose the required gap
};

// Bits of AgentDebug::changed: what differs from the previous tick.
namespace changed {
inline constexpr std::uint32_t order_kind = 1u << 0;
inline constexpr std::uint32_t candidate = 1u << 1;
inline constexpr std::uint32_t limiter = 1u << 2;
inline constexpr std::uint32_t passing_side = 1u << 3;
inline constexpr std::uint32_t detour = 1u << 4;
inline constexpr std::uint32_t phase = 1u << 5;
inline constexpr std::uint32_t status = 1u << 6;
inline constexpr std::uint32_t group = 1u << 7;
inline constexpr std::uint32_t rest_velocity = 1u << 8;
}  // namespace changed

struct AgentDebug {
    Id id = no_id;
    Id group = no_id;
    Tick tick = 0;
    Phase phase = Phase::Inactive;
    Status status = Status::NoControl;
    Reason reason = Reason::None;
    OrderKind order = OrderKind::None;

    // --- The preference and its parts, m/s, reference frame.
    Vec3 goal_velocity{};       // route and arrival curve alone
    Vec3 cohesion{};            // flock terms, after fading
    Vec3 alignment{};
    Vec3 separation{};
    Vec3 sidestep{};            // stall ladder
    Vec3 preferred_velocity{};  // the sum after the detour and the speed cap
    double cruise_speed = 0;    // m/s, the cap in force, relative to the rest velocity
    double distance_to_slot = 0;  // m
    double leg_length = 0;        // m

    // --- The choice.
    Vec3 selected_acceleration{};  // m/s^2, the order
    Vec3 selected_velocity{};      // m/s, the intent announced to neighbours
    std::uint8_t candidate_index = 0;  // see docs/design.md, "Candidates"
    std::uint8_t tier = 0;             // 0 best .. 4; see "Tiers"
    bool wrong_side = false;           // chosen against the latched passing side
    std::uint16_t candidates_generated = 0;
    std::uint16_t candidates_evaluated = 0;
    std::uint16_t rejected_invariant = 0;  // by the check that turned them down
    std::uint16_t rejected_clean_stop = 0;
    std::uint16_t rejected_intent = 0;
    double cost = 0;                      // of the chosen candidate
    double requested_acceleration = 0;    // m/s^2, what the preference asked for
    double attainable_acceleration = 0;   // m/s^2, what planning allows in that direction
    double authority_scale = 1;           // Memory's scale, see Authority
    double tracking_error = 0;            // m, realised vs planned position at this tick

    // --- What limits it. "preferred" is what the preferred manoeuvre would have done,
    // "selected" what the chosen one is predicted to do. Gaps are surface gaps in metres
    // with the proxies as given; times are seconds from the snapshot instant.
    Entity limiter_kind = Entity::None;
    Id limiter_id = no_id;
    Check limiter_check = Check::None;  // the check the preferred manoeuvre failed
    double preferred_closest_time = infinity;
    double preferred_closest_gap = infinity;
    double selected_closest_time = infinity;
    double selected_closest_gap = infinity;
    double required_gap = 0;  // m, surface gap the limiter must be given, tolerances included

    // --- Latches.
    Entity pass_kind = Entity::None;  // passing side against the limiter, if latched
    Id pass_other = no_id;
    Vec3 pass_side{};                 // unit, reference axes
    Id detour_obstacle = no_id;       // contact being routed round
    Vec3 detour_normal{};             // unit normal of the detour plane
    std::uint32_t waypoint_index = 0;
    std::uint8_t stall_stage = 0;     // 0 none, 1 waiting, 2 sidestep, 3 flipped, 4 blocked
    double stalled_for = 0;           // s without progress

    // --- Persistent seeded traits in effect, after the berth fade.
    double speed_factor = 1;
    double response_factor = 1;
    double spacing_factor = 1;
    Vec3 lane_offset{};  // m

    std::uint32_t changed = 0;  // bits of namespace changed

    // --- Release B: the docking, for an agent that is committed to a socket or in a corridor.
    // The real shoe against the real socket at the snapshot instant.
    Id socket = no_id;
    double depth = 0;         // m, along the axis, outward from the socket
    double side = 0;          // m, off the axis
    double closing = 0;       // m/s, along the axis, inward
    double speed_error = 0;   // m/s, whole velocity of the shoe relative to the socket
    double angle_error = 0;   // rad
    double rate_error = 0;    // rad/s
    double retreat_margin = infinity;  // m, least room the certified way out keeps in the funnel
    double retreat_time = 0;  // s
};

}  // namespace flightweave
