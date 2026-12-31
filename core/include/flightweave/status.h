// The vocabulary of results: order kinds, statuses, reasons, phases and problems.
//
// Two levels are kept apart. A tick is either COMMITTED or REJECTED (TickStatus, Problem).
// Inside a committed tick every agent has its own Status and Reason, and a bounded order
// whatever that status is.
#pragma once

#include <cstdint>

#include "flightweave/config.h"

namespace flightweave {

// What the pilot is to do. Exactly one per agent per tick; see guidance.h for the fields
// each kind uses and pilot.h for the reference motion they define.
enum class OrderKind : std::uint8_t {
    // No independent control: the agent is Uncontrolled or Excluded, or has lost control.
    // The pilot must not command this body on the library's behalf.
    None = 0,
    // Apply no force; keep the inertia. The present velocity already satisfies everything.
    Coast = 1,
    // Follow a velocity that ramps at a constant acceleration for one coordination period
    // and is then held.
    Velocity = 2,
    // Keep the control point on a point that moves with an anchor (slot, berth, station),
    // inside the caps. Issued only to an agent that has arrived there.
    Hold = 3,
    // Null the velocity relative to Guidance::rest_velocity at Guidance::fallback_brake.
    // Also what every other order turns into when it expires.
    Stop = 4,
    // Release B: follow a reference motion of the body origin that rides with a turning body,
    // at a requested attitude, and leave along the socket's axis when it expires. Issued to an
    // agent inside a corridor, on its way in, waiting there, or on its way out.
    Approach = 5,
};

// How good one agent's guidance is. In ascending order of severity; when several apply the
// most severe is reported and Reason says why.
enum class Status : std::uint8_t {
    Valid = 0,         // the order does what the group asks, safely
    NoControl = 1,     // OrderKind::None: not independently flown this tick
    Waiting = 2,       // safe, but giving way or making no progress for now
    LimitedAuthority = 3,  // execution is degraded; planning with reduced limits
    StaleTarget = 4,   // the group's target is too old; coasting under protection
    MissingTarget = 5,  // no target at all (unknown group, anchor or track); the same
    Blocked = 6,       // no progress for Config::progress.blocked_after; host should help
    UnavoidableConflict = 7,  // no attainable manoeuvre keeps the required clearance.
                              // The order is the best bounded response; see
                              // Guidance::time_to_violation and host_assist.
};

// Why the order is what it is.
enum class Reason : std::uint8_t {
    None,              // flying to its target, nothing in the way
    NoGoal,            // Active but with no group and no destination
    NotGuided,         // FlightState::Uncontrolled or Excluded
    ControlLost,       // Ability::authority is 0 or the pilot reported NoControl
    Detour,            // routing round an obstacle, or round berths that are taken
    AvoidAgent,        // deviating for a cooperating agent
    AvoidTraffic,      // deviating for traffic or an uncontrolled agent
    AvoidObstacle,     // deviating for an obstacle outside a routed detour
    YieldPriority,     // giving way to higher right of way
    ArrivalBraking,    // slowing for its slot
    SpeedCap,          // held by a waypoint, style or leg speed cap
    CorridorLimit,     // held inside a corridor, or slowing for a turn into one
    AuthorityReduced,  // tracking error or low achieved acceleration lowered the limits
    PilotSaturated,    // the pilot reported saturation
    ContingencyKept,   // nothing better was certifiable; continuing the last certified plan
    RestTransition,    // the group's velocity changed; keeping the old rest velocity until a
                       // brake-out to the new one is certifiable
    NoCleanStop,       // flying through is predicted clear, an emergency stop would not be
    Stalled,           // no progress; see Status Waiting / Blocked
    SideFlipped,       // stalled long enough to try the other side
    RouteBlocked,      // outside the corridor, or the detour leaves it or chains too far
    GoalInsideKeepOut,  // the slot is nearer to an obstacle than an agent holding it must keep;
                        // or it is inside the obstacle's detour radius, where nothing is
                        // routed round, and the agent has stalled short of it
    TargetStale,
    TargetMissing,
    ConflictImminent,  // UnavoidableConflict with traffic, an uncontrolled agent or an obstacle
                       // (whichever check failed, when the limiting body is a contact)
    InvariantLost,     // UnavoidableConflict between cooperating agents: tracking error, a
                       // fresh Memory or new arrivals broke the certified separation

    // --- Release B: an agent that has to do with a socket. Down to CannotDock, and NoWayOut to
    // OwnerCrowded, they are reasons of Status::Waiting while it is outside the corridor
    // (Aligning: Valid; SocketMissing: MissingTarget). SocketMissing, SocketTaken, CorridorSwept,
    // OwnerManoeuvring, OffApproach, Withdrawing and Stalled are also why one inside leaves.
    // On an agent that is locked, with command Withdraw, and is not granted ReadyToRelease, they
    // say why (Status::NoControl): SocketMissing, AxisInward, NoWayOut (none can be certified),
    // CorridorTaken (the limiting agent leaves first), CorridorSwept (the limiting body, moving or
    // not, is in its way out).
    SocketMissing,     // the socket or its owner is not in the snapshot, or the owner's track is
                       // older than Config::routing.max_target_age (Status::MissingTarget)
    SocketTaken,       // occupied, closed, locked, or another agent committed to it goes first
    CorridorTaken,     // another agent is in the corridor, or goes first
    CorridorSwept,     // a body is predicted to come through the corridor while it is needed
    Aligning,          // on station; not turned the right way or not still enough yet
    StagingTooClose,   // Socket::staging is nearer to the owner than an agent can be held
    SpinTooFast,       // the owner turns too fast for this agent to stay at the staging point
                       // of this socket: for its turn rate, its acceleration or its speed
    OwnerManoeuvring,  // the owner accelerates more than Socket::motion_uncertainty allows
    CannotDock,        // Ability::turn_rate or turn_acceleration is 0
    OffApproach,       // the shoe has left the funnel, is past the socket, or is turned away:
                       // backing out to try again
    Withdrawing,       // leaving, because the host said so
    NoWayOut,          // near its station; at no approach speed could a way out be certified: spin,
                       // latency, response time, a weak brake, a narrow funnel or a deep socket
    AxisInward,        // the socket's axis leads into its owner (docking.h, THE CORRIDOR)
    OwnerCrowded,      // the owner cannot grow to take this agent in while somebody is that near,
                       // or somebody stands in its way in; the limiting body is who. In the
                       // corridor too, while it stands still there because of another agent
    MakingRoom,        // an agent with nothing to do with the socket: led to a place beside its own,
                       // because one is docking or undocking there, or because the owner is larger
                       // with what is docked (Status::Waiting). The limiting body is the agent that
                       // docks, or the owner. It is not stalled
};

// Where an agent is in its flight. Diagnostic; orders never depend on a host reading it.
enum class Phase : std::uint8_t {
    Inactive = 0,  // OrderKind::None
    Transit = 1,   // cruising to the target or along the route
    Detour = 2,    // routing round an obstacle, or round berths that are taken
    Avoid = 3,     // deviating for traffic or another agent
    Approach = 4,  // on the arrival curve to its slot
    Hold = 5,      // on station
    Yield = 6,     // waiting, giving way, sidestepping
    Recover = 7,   // conflict response or kept contingency
    // Release B.
    Staging = 16,        // flying to, or waiting at, the staging or the waiting point
    Align = 17,          // on the staging point: turning, coming to rest there
    FinalApproach = 18,  // in the corridor
    ReadyToLatch = 19,   // inside every capture tolerance for hold_time: the host may latch now
    Withdraw = 20,       // in the corridor, on the way out
    // The one phase of an agent that is not guided: locked, with command Withdraw. Its way out is
    // clear of everybody, and of the ways out of the others that have this phase: the host may let
    // go before the next tick. It says nothing about the tick after.
    ReadyToRelease = 21,
};

// Outcome of step() as a whole.
enum class TickStatus : std::uint8_t {
    // Committed: orders written, `next` holds the new state.
    Ok,        // every guided agent is Valid
    Degraded,  // some agent or group is not; see Result::worst and the per-agent statuses
    // Rejected: no orders written, `next` equals `previous`, Workspace reports unchanged.
    InvalidInput,      // see Result::problem and validate()
    CapacityExceeded,  // a count exceeds what Memory, the Workspace or the output can hold;
                       // see Result::required
};
constexpr bool committed(TickStatus status) {
    return status == TickStatus::Ok || status == TickStatus::Degraded;
}

// Why a tick was rejected. Everything not in this list is handled inside a committed tick:
// unknown groups, missing anchors and stale tracks (MissingTarget / StaleTarget), coincident
// centres and lost separation (UnavoidableConflict with a bounded order), lost control
// (NoControl), empty groups, no agents at all.
enum class Problem : std::uint8_t {
    None,
    // --- InvalidInput
    NotFinite,              // a NaN or infinity where a finite number is required
    DtNotPositive,
    DtChanged,              // Clock::dt differs from Memory::dt
    TickNotIncreasing,      // Clock::tick <= Memory::tick
    SeedChanged,            // Clock::seed differs from Memory::seed
    FrameMismatch,          // Clock::frame_revision differs from Memory; call rebase()
    MemoryVersionMismatch,  // another memory_version, or entry counts beyond max_agents /
                            // max_groups: not a Memory this build could have written
    MemoryAliased,          // `previous` and `next` are the same object (step() only; it is
                            // named ahead of every other problem)
    SnapshotAgeInvalid,     // negative
    SnapshotStale,          // older than Config::safety.max_snapshot_age
    LatencyTooLong,         // command latency + snapshot age exceeds max_latency_ticks; reported
                            // once for the Clock when the snapshot age alone does
    InvalidId,              // an entity's own id is no_id
    DuplicateId,            // twice among agents, groups, contacts or sockets
    OrientationNotUnit,
    RadiusNotPositive,
    ProxyRangeInvalid,      // Proxy spheres outside Snapshot::proxy_spheres, or a sphere
                            // reaching beyond its owner's bounding radius
    WaypointRangeInvalid,   // Group route outside Snapshot::waypoints
    AbilityOutOfRange,      // an Active agent with a non-positive limit, or any field out of range
    AgentOutOfRange,        // a spacing that is negative or below min_spacing, and the like
    GroupOutOfRange,        // negative standoff, bad arrival policy, bad anchor kind
    ContactOutOfRange,      // negative margin, age or uncertainty
    WaypointOutOfRange,     // non-positive corridor radius or speed cap
    StyleOutOfRange,
    ConfigOutOfRange,
    // --- CapacityExceeded
    TooManyAgents,          // more than max_agents (reported against Entity::Memory)
    TooManyGroups,          // more than max_groups (likewise)
    WorkspaceUnbound,
    WorkspaceTooSmall,      // bound for smaller Limits than this snapshot (or this Memory) needs
    OutputTooSmall,         // fewer Guidance slots than agents in the snapshot
    // --- InvalidInput, release B (at the end so that no number above changed)
    SocketOutOfRange,       // a tolerance, speed, funnel or uncertainty outside its range,
                            // capture.position above funnel_radius, an axis that is not unit,
                            // an owner_kind other than Contact; and a docking
                            // command that is not one
    SocketLockedTwice,      // two Excluded agents name the same socket; reported for the socket
    // Not reported any more: builds that had the interface of release B and not the thing itself
    // refused a snapshot that used it. It stays so that no number changes.
    NotImplemented,
};
// The last enumerator, for loops over all of them.
inline constexpr Problem last_problem = Problem::NotImplemented;

// What happened to membership between the previous committed tick and this one. Membership
// is whatever the snapshot says; these events only make the difference visible.
enum class EventKind : std::uint8_t {
    Appeared,     // agent id not in Memory before; both group ids are no_id (a grouped
                  // newcomer also gets Joined)
    Disappeared,  // agent id in Memory but not in this snapshot; its memory is dropped;
                  // from_group is the group it was remembered in
    Joined,       // no group -> group
    Left,         // group -> no group
    Moved,        // group -> another group (split, merge, or leave and join in one tick)
    Retargeted,   // Group::revision changed; agent is no_id, to_group is the group
};

FLIGHTWEAVE_API const char* describe(OrderKind);
FLIGHTWEAVE_API const char* describe(Status);
FLIGHTWEAVE_API const char* describe(Reason);
FLIGHTWEAVE_API const char* describe(Phase);
FLIGHTWEAVE_API const char* describe(TickStatus);
FLIGHTWEAVE_API const char* describe(Problem);
FLIGHTWEAVE_API const char* describe(EventKind);

}  // namespace flightweave
