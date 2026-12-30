// Solver policy: clearances, planning margins, look-ahead and timers.
//
// Art direction lives in Style, per group. Config is one value for the whole step and may be
// changed between ticks without resetting Memory: latches and committed plans are kept, and a
// change that tightens a clearance can put agents into a reported conflict until they have
// opened the new distance. The defaults suit the fixtures.
//
// Ranges in brackets are checked by validate(); a value outside rejects the tick
// (Problem::ConfigOutOfRange).
#pragma once

#include <cstdint>

#include "flightweave/math.h"

namespace flightweave {

// Hard limits and the margins guidance keeps inside them.
struct Safety {
    // m [0, 1e4]. Smallest surface gap between any two proxies, Contact::margin on top.
    double min_surface_gap = 1.0;
    // m [0, 100]. Allowance per guided agent for the pilot not being exactly on the planned
    // path. Added to every required separation, once per guided agent in the pair.
    double tracking_tolerance = 0.25;
    // (0, 1]. Guidance plans no faster than this share of Ability::max_speed ...
    double speed_fraction = 0.95;
    // (0, 1]. ... orders no more than this share of the attainable acceleration ...
    double acceleration_fraction = 0.90;
    // (0, 1]. ... certifies every contingency at this share of Ability::max_braking, which
    // is also Guidance::fallback_brake (it may be above acceleration_fraction: the expiry
    // brake and a Stop order are not held to that share) ...
    double contingency_brake_fraction = 0.85;
    // (0, contingency_brake_fraction]. ... and plans arrivals at this share of it.
    double arrival_brake_fraction = 0.60;
    // [0, 16]. Coordination ticks an order may outlive its own tick before the pilot must
    // brake. 0: one late step() makes every agent brake. Each extra tick lets agents hold the
    // velocity reached for one more period, and every contingency is certified with that
    // longer hold.
    std::uint32_t order_grace_ticks = 1;
    // s [0, 10]. Older snapshots are rejected (Problem::SnapshotStale). A snapshot age that
    // alone needs more than max_latency_ticks coordination periods is rejected first, as
    // Problem::LatencyTooLong: with dt 0.05 that is any age above 0.2 s, so the default only
    // takes effect for longer periods.
    double max_snapshot_age = 0.25;
    // s [1, 600]. Longest prediction of any kind.
    double max_horizon = 40.0;
    // s [0, max_horizon]. A contingency must stay clear of traffic, and of agents with another
    // rest velocity, until this long after both have come to rest.
    double traffic_dwell = 4.0;
    // m/s [0, 100]. Velocity uncertainty assumed for Uncontrolled agents, used like
    // Contact::velocity_uncertainty.
    double uncontrolled_uncertainty = 0.25;
    // [1, 4]. A holding agent is certified as a ball of its proxy radius plus this factor
    // times ArrivalPolicy::position_tolerance; it leaves the hold when it is further than
    // that from its slot.
    double hold_allowance_factor = 1.5;
    // m (0, 1]. Curved relative paths are subdivided until the chord error is below this;
    // the error is always subtracted, so a sweep never overstates a gap.
    double sweep_tolerance = 0.005;
};

// How degraded execution feeds back into planning. Memory keeps one authority scale per
// agent that multiplies its speed, acceleration and braking limits.
struct Authority {
    // (0, 1). Multiplies the scale on each tick with PilotStatus::Saturated, with an achieved
    // acceleration below `achieved_fraction` of the order, or with the realised position off
    // the planned one by more than half the tracking tolerance (and by more than 1e-6 m,
    // so that a tolerance of 0 does not derate on rounding).
    double derate = 0.8;
    // (0, 1]. The scale never drops below this.
    double floor = 0.25;
    // [0, 1]. See derate.
    double achieved_fraction = 0.6;
    // s [0, 60]. After this long without a derating tick ...
    double recovery_delay = 1.0;
    // [1, 2]. ... the scale is multiplied by this each tick, up to 1.
    double recovery_rate = 1.02;
};

// Choosing among attainable manoeuvres.
struct Selection {
    // m [0, 1e3]. Extra gap sought beyond the required one. A preference only.
    double comfort_margin = 2.0;
    // s [0, 10]. The comfort gap also grows by this times the closing speed.
    double closing_time_margin = 0.1;
    // s. The intent of each pair is compared over tau = anticipation_min + c / (2 eta a),
    // limited to anticipation_max: a reaction time plus the time to brake the closing speed c
    // at share eta = anticipation_brake_fraction of the pair's planning acceleration a
    // (the weaker one, weighted by its responsibility). So faster closing and weaker agents
    // look further ahead. [0.5, 60], [anticipation_min, max_horizon], (0, 1].
    double anticipation_min = 4.0;
    double anticipation_max = 30.0;
    double anticipation_brake_fraction = 0.7;
    // s [dt, 10]. A candidate that keeps its acceleration this long defines its intent velocity.
    double intent_time = 1.0;
    // (0, 1]. Size of the lateral nudges around the preferred acceleration, as a share of the
    // planning acceleration.
    double nudge_fraction = 0.5;
    // [1, 16]. Responsibility for comfort between cooperating agents is shared by planning
    // acceleration (the weaker one deviates less), times this per step of Agent::priority.
    double priority_ratio = 4.0;
    // Cost weights, all [0, 1e6]: deviation of the intent from the preferred velocity,
    // size of the acceleration, change of intent since the last tick, and comfort gaps.
    double weight_deviation = 1.0;
    double weight_effort = 0.05;
    double weight_change = 0.3;
    double weight_comfort = 4.0;
    // m/s [0, 10]. A velocity error this small is left alone and the agent coasts; coasting
    // ends above twice this.
    double coast_deadband = 0.05;
    // m [0, 10]. Below this miss distance an encounter counts as head-on and the passing side
    // comes from stable tie-breaks (group-outward, then seeded), not from the geometry.
    double side_min_miss = 0.05;
    // s [0, 60]. A passing side is released after the encounter has been over this long.
    double side_release_time = 1.0;
};

// Routes, detours and targets.
struct Routing {
    // s [1, 600]. Obstacles nearer than this at cruise speed can deflect the preferred velocity.
    double lookahead_time = 20.0;
    // m [0, 1e3]. A detour passes this far outside the required separation.
    double detour_margin = 3.0;
    // m [0, 1e3]. A detour is released once the straight line to the aim point clears the
    // detour radius by this much.
    double detour_release = 0.5;
    // [1, 8]. Obstacles one detour may chain around before the group needs a new route.
    std::uint32_t max_detour_passes = 3;
    // (0, 1]. Cruise speed is capped so that braking at the arrival rate takes no more than
    // this share of the leg (the longest distance to the target seen since the leg began).
    // The rest is room to turn back on course; it is what makes a weak agent fly slower
    // without being told to.
    double brake_leg_fraction = 0.2;
    // m/s [0, 10]. An obstacle moving this slowly relative to an agent's rest velocity can be
    // routed around; faster ones are left to avoidance.
    double static_speed_tolerance = 0.05;
    // s [0, 60]. A Frame older than this is stale.
    double max_target_age = 0.5;
};

// Noticing that an agent is stuck, and what is tried before the host is asked.
struct Progress {
    // m (0, 1e3]. Getting this much closer to the target counts as progress.
    double progress_epsilon = 0.5;
    // s, each [0, 3600] and in ascending order. Without progress for this long: the agent
    // reports Waiting; then it also tries a sidestep round whatever limits it; then it flips
    // its passing or detour side, once; then it reports Blocked and asks for host assistance.
    double waiting_after = 2.0;
    double sidestep_after = 4.0;
    double flip_after = 8.0;
    double blocked_after = 15.0;
    // s [0, 3600]. Shortest time between two flips by one agent. Sides change for no other
    // reason, so they cannot alternate.
    double flip_cooldown = 5.0;
    // (0, 1]. Size of the sidestep, as a share of cruise speed.
    double sidestep_fraction = 0.3;
};

// Release B: staging, the corridor and the way out. Read only for agents that have to do with a
// socket. What belongs to one socket (speed, funnel, tolerances) is in Socket. Distances from the
// owner are measured to its FULL size: its proxy radius or the reach of an agent like this one
// docked in any of its other sockets, whichever is larger, so nothing moves when a neighbour is
// latched.
struct DockingPolicy {
    // m [0, 1e3]. Gap between the bounding spheres of agent and full owner at the staging
    // point the library chooses. An agent can be held beside a turning owner only from about
    // 1.25 + comfort_margin + 0.1 * (spin * distance) on: 3.42 m in B01.
    double staging_gap = 4.0;
    // m [0, 1e3]. An agent whose turn it is not waits beside the owner, at rest relative to its
    // centre and not turning with it, on a sphere so large that nobody who leaves a corridor in
    // a hurry comes near: outside the farthest a retreat from ANY socket of that owner ends, by
    // the gap two agents keep and by this much. Several waiting at one owner stand on spheres a
    // berth apart.
    double waiting_distance = 4.0;
    // On station, to be let into the corridor: m (0, 10], m/s (0, 10], rad (0, 0.1], rad/s
    // (0, 0.1].
    double entry_position = 0.25;
    double entry_speed = 0.10;
    double entry_angle = 0.017453292519943295;  // 1 degree
    double entry_rate = 0.017453292519943295;   // 1 degree per second
    // (0, 1]. Closing in is braked at this share of the planning acceleration.
    double approach_brake_fraction = 0.35;
    // 1/s (0, 10]. How fast a position error dies away, and how fast a velocity error does.
    // With a long period less is used: at most 1 / (2 dt) of the second, and of the first at most
    // half the second.
    double position_gain = 1.0;
    double speed_gain = 2.0;
    // [0, 1]. The pilot's own share of the uncertainty the way out is certified against, as a share
    // of the contingency brake; on top of Socket::motion_uncertainty.
    double pilot_uncertainty = 0.02;
    // m/s (0, 100]. Speed along the axis on the way out when nothing presses.
    double withdraw_speed = 1.0;
    // s [0, 600]. Time the host is given to latch: a corridor is entered only if no body is
    // predicted to come through it until this long after the arrival.
    double latch_time = 10.0;
    // s [0, 3600]. A turn is counted from the moment it is given, whatever the agent is doing. One
    // that has come no nearer to its staging point for this long, or is there and could not enter,
    // lets the next one try, and tries again after as long. With nobody else at that owner it keeps
    // the turn on station, and three times as long on the way there. An agent in the corridor
    // that comes no nearer to the socket for this long backs out and steps back likewise.
    double turn_time = 20.0;
    // (0, 1]. An owner that spins faster than this share of the agent's turn_rate is not
    // approached (Reason::SpinTooFast): the rest of the rate is what it corrects errors with.
    double turn_share = 0.8;
    // (0, 1]. Nor one at which staying at the staging point, r from the owner's centre, would take
    // more than this share of the agent's planning acceleration (spin^2 * r) or of its speed cap
    // (spin * r): the rest is what it gets there with. At 0.87 not every agent arrived.
    double station_share = 0.7;
    // m [0, 1e3]. By how much more than the required gap the way out of an agent that is still
    // locked must be clear of everybody else, and of the ways out granted before it on the same
    // tick, before Phase::ReadyToRelease. It covers what the
    // others may change in the one tick until the host has let go.
    double release_margin = 1.0;
};

struct Config {
    Safety safety{};
    Authority authority{};
    Selection selection{};
    Routing routing{};
    Progress progress{};
    DockingPolicy docking{};
};

}  // namespace flightweave
