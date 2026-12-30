// Module "describe": names for the enumerations of flightweave/status.h and assign.h, for logs
// and traces.
// Complete (not a stub). The strings are part of the trace format; change them deliberately.
#include "flightweave/assign.h"
#include "flightweave/status.h"

namespace flightweave {

const char* describe(OrderKind kind) {
    switch (kind) {
        case OrderKind::None: return "none";
        case OrderKind::Coast: return "coast";
        case OrderKind::Velocity: return "velocity";
        case OrderKind::Hold: return "hold";
        case OrderKind::Stop: return "stop";
        case OrderKind::Approach: return "approach";
    }
    return "unknown";
}

const char* describe(Status status) {
    switch (status) {
        case Status::Valid: return "valid";
        case Status::NoControl: return "no control";
        case Status::Waiting: return "waiting";
        case Status::LimitedAuthority: return "limited authority";
        case Status::StaleTarget: return "stale target";
        case Status::MissingTarget: return "missing target";
        case Status::Blocked: return "blocked";
        case Status::UnavoidableConflict: return "unavoidable conflict";
    }
    return "unknown";
}

const char* describe(Reason reason) {
    switch (reason) {
        case Reason::None: return "none";
        case Reason::NoGoal: return "no goal";
        case Reason::NotGuided: return "not guided";
        case Reason::ControlLost: return "control lost";
        case Reason::Detour: return "detour";
        case Reason::AvoidAgent: return "avoiding an agent";
        case Reason::AvoidTraffic: return "avoiding traffic";
        case Reason::AvoidObstacle: return "avoiding an obstacle";
        case Reason::YieldPriority: return "yielding to priority";
        case Reason::ArrivalBraking: return "braking to arrive";
        case Reason::SpeedCap: return "speed cap";
        case Reason::CorridorLimit: return "corridor limit";
        case Reason::AuthorityReduced: return "authority reduced";
        case Reason::PilotSaturated: return "pilot saturated";
        case Reason::ContingencyKept: return "contingency kept";
        case Reason::RestTransition: return "rest velocity in transition";
        case Reason::NoCleanStop: return "no clean stop";
        case Reason::Stalled: return "stalled";
        case Reason::SideFlipped: return "side flipped";
        case Reason::RouteBlocked: return "route blocked";
        case Reason::GoalInsideKeepOut: return "goal inside keep-out";
        case Reason::TargetStale: return "target stale";
        case Reason::TargetMissing: return "target missing";
        case Reason::ConflictImminent: return "conflict imminent";
        case Reason::InvariantLost: return "invariant lost";
        case Reason::SocketMissing: return "socket missing";
        case Reason::SocketTaken: return "socket taken";
        case Reason::CorridorTaken: return "corridor taken";
        case Reason::CorridorSwept: return "corridor swept";
        case Reason::Aligning: return "aligning";
        case Reason::StagingTooClose: return "staging point too close";
        case Reason::SpinTooFast: return "spin too fast";
        case Reason::OwnerManoeuvring: return "owner manoeuvring";
        case Reason::CannotDock: return "cannot dock";
        case Reason::OffApproach: return "off the approach";
        case Reason::Withdrawing: return "withdrawing";
        case Reason::NoWayOut: return "no way out";
        case Reason::AxisInward: return "axis inward";
        case Reason::OwnerCrowded: return "owner crowded";
        case Reason::MakingRoom: return "making room";
    }
    return "unknown";
}

const char* describe(Phase phase) {
    switch (phase) {
        case Phase::Inactive: return "inactive";
        case Phase::Transit: return "transit";
        case Phase::Detour: return "detour";
        case Phase::Avoid: return "avoid";
        case Phase::Approach: return "approach";
        case Phase::Hold: return "hold";
        case Phase::Yield: return "yield";
        case Phase::Recover: return "recover";
        case Phase::Staging: return "staging";
        case Phase::Align: return "align";
        case Phase::FinalApproach: return "final approach";
        case Phase::ReadyToLatch: return "ready to latch";
        case Phase::Withdraw: return "withdraw";
        case Phase::ReadyToRelease: return "ready to release";
    }
    return "unknown";
}

const char* describe(TickStatus status) {
    switch (status) {
        case TickStatus::Ok: return "ok";
        case TickStatus::Degraded: return "degraded";
        case TickStatus::InvalidInput: return "invalid input";
        case TickStatus::CapacityExceeded: return "capacity exceeded";
    }
    return "unknown";
}

const char* describe(Problem problem) {
    switch (problem) {
        case Problem::None: return "none";
        case Problem::NotFinite: return "a number is not finite";
        case Problem::DtNotPositive: return "dt is not positive";
        case Problem::DtChanged: return "dt differs from the memory's";
        case Problem::TickNotIncreasing: return "tick does not follow the memory's";
        case Problem::SeedChanged: return "seed differs from the memory's";
        case Problem::FrameMismatch: return "frame revision differs from the memory's";
        case Problem::MemoryVersionMismatch: return "memory version is not supported";
        case Problem::MemoryAliased: return "previous and next are the same object";
        case Problem::SnapshotAgeInvalid: return "snapshot age is negative";
        case Problem::SnapshotStale: return "snapshot is too old";
        case Problem::LatencyTooLong: return "command latency is longer than can be planned";
        case Problem::InvalidId: return "id is no_id";
        case Problem::DuplicateId: return "duplicate id";
        case Problem::OrientationNotUnit: return "orientation is not a unit quaternion";
        case Problem::RadiusNotPositive: return "radius is not positive";
        case Problem::ProxyRangeInvalid: return "proxy spheres are out of range";
        case Problem::WaypointRangeInvalid: return "route is out of range";
        case Problem::AbilityOutOfRange: return "ability is out of range";
        case Problem::AgentOutOfRange: return "agent field is out of range";
        case Problem::GroupOutOfRange: return "group field is out of range";
        case Problem::ContactOutOfRange: return "contact field is out of range";
        case Problem::WaypointOutOfRange: return "waypoint field is out of range";
        case Problem::StyleOutOfRange: return "style is out of range";
        case Problem::ConfigOutOfRange: return "config is out of range";
        case Problem::TooManyAgents: return "more agents than max_agents";
        case Problem::TooManyGroups: return "more groups than max_groups";
        case Problem::WorkspaceUnbound: return "workspace is not bound";
        case Problem::WorkspaceTooSmall: return "workspace is bound for smaller limits";
        case Problem::OutputTooSmall: return "output has fewer slots than there are agents";
        case Problem::SocketOutOfRange: return "socket or docking field is out of range";
        case Problem::SocketLockedTwice: return "two agents are locked in one socket";
        case Problem::NotImplemented: return "sockets are not implemented in this build";
    }
    return "unknown";
}

const char* describe(EventKind kind) {
    switch (kind) {
        case EventKind::Appeared: return "appeared";
        case EventKind::Disappeared: return "disappeared";
        case EventKind::Joined: return "joined";
        case EventKind::Left: return "left";
        case EventKind::Moved: return "moved";
        case EventKind::Retargeted: return "retargeted";
    }
    return "unknown";
}

const char* describe(AssignStatus status) {
    switch (status) {
        case AssignStatus::Feasible: return "feasible";
        case AssignStatus::Infeasible: return "infeasible";
        case AssignStatus::InvalidInput: return "invalid input";
        case AssignStatus::CapacityExceeded: return "capacity exceeded";
        case AssignStatus::NotImplemented: return "not implemented";
    }
    return "unknown";
}

const char* describe(MatchReason reason) {
    switch (reason) {
        case MatchReason::New: return "new";
        case MatchReason::Kept: return "kept";
        case MatchReason::Moved: return "moved";
        case MatchReason::Pinned: return "pinned";
        case MatchReason::Locked: return "locked";
        case MatchReason::InCorridor: return "in its corridor";
        case MatchReason::NotEligible: return "not eligible";
        case MatchReason::NoSocketLeft: return "no socket left";
        case MatchReason::NotWorthIt: return "not worth it";
        case MatchReason::PinUnusable: return "pinned socket cannot be used";
        case MatchReason::NotAvailable: return "not available";
        case MatchReason::SeatLost: return "socket went to another in its corridor";
    }
    return "unknown";
}

const char* describe(SeatReason reason) {
    switch (reason) {
        case SeatReason::Matched: return "matched";
        case SeatReason::Locked: return "locked";
        case SeatReason::Occupied: return "occupied";
        case SeatReason::Closed: return "closed";
        case SeatReason::OwnerMissing: return "owner missing";
        case SeatReason::NoEligibleAgent: return "no eligible agent";
        case SeatReason::TooFewAgents: return "too few agents";
        case SeatReason::LeftEmpty: return "left empty";
    }
    return "unknown";
}

}  // namespace flightweave
