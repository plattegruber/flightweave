// Everything the host supplies for one coordinated decision.
//
// One snapshot holds ALL groups and all traffic of an interaction region, sampled at one
// instant. Positions are metres and velocities metres per second in one non-rotating
// reference frame, which may translate with the fleet. Orientations are unit quaternions
// (w, x, y, z; active; right-handed; body axes to reference axes) and angular velocities are
// rad/s in reference axes. The library reads the snapshot and never keeps a pointer into it.
//
// Array order never matters: results depend on ids only.
//
// Every number must be finite, including those of optional parts that are switched off (a
// slot without has_slot, axis limits without has_axis_limits, a Frame behind an anchor),
// except where a field says it accepts infinity. No magnitude may exceed 1e12 in its own
// unit; beyond that the snapshot is rejected with the entity's OutOfRange problem.
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/docking.h"
#include "flightweave/math.h"
#include "flightweave/style.h"
#include "flightweave/types.h"

namespace flightweave {

struct Clock {
    // Coordination tick of this snapshot. Must be greater than Memory::tick unless the
    // Memory is fresh. Ticks may be skipped; the time that passed is (tick difference) * dt.
    Tick tick = 0;
    // s, > 0. The fixed coordination period (0.05 in the fixtures). Must equal Memory::dt
    // unless the Memory is fresh.
    double dt = 0;
    // Seed of the persistent variation and of every tie-break direction. Must equal
    // Memory::seed unless the Memory is fresh.
    std::uint64_t seed = 0;
    // Identifies the reference frame. Change it whenever the origin or the frame velocity
    // is rebased, and call rebase() on the Memory with the same revision; a mismatch is
    // rejected (Problem::FrameMismatch) so frames are never mixed silently.
    std::uint32_t frame_revision = 0;
    // s, >= 0. How old the snapshot is when step() is called. It is planned as extra command
    // latency for every agent. Above Config::safety.max_snapshot_age the tick is rejected.
    double snapshot_age = 0;
};

// A conservative motion envelope. It needs nothing from jetselect; hosts that have it can
// fill the limits from jetselect::analyze() and the feedback from estimate_stop().
// Every limit must be attainable for real: the library plans inside these numbers (by the
// fractions in Config::safety) and never invents authority beyond them.
struct Ability {
    // The three limits must be > 0 for an Active agent; an Uncontrolled or Excluded one,
    // which is never planned for, may leave them 0.
    // m/s, > 0. Speed cap relative to the agent's rest velocity (its group frame; zero for a
    // fixed destination).
    double max_speed = 0;
    // m/s^2, > 0. Attainable in any direction that does not oppose the velocity relative to
    // the rest velocity.
    double max_acceleration = 0;
    // m/s^2, > 0. Attainable against that velocity. Directions in between are limited by the
    // ellipse through both values.
    double max_braking = 0;
    // Optional direction-dependent limits: an axis-aligned box in body axes, in m/s^2, as
    // magnitudes along +X, +Y, +Z and -X, -Y, -Z. When set, a request is limited by the box
    // (at the snapshot orientation) as well as by the two values above, and the expiry brake,
    // which may have to act in any direction, by its smallest face. All six must be > 0.
    bool has_axis_limits = false;
    Vec3 axis_positive{};
    Vec3 axis_negative{};
    // s, >= 0. Turn response: how long the pilot takes to swing its thrust to a new demand.
    // Planned as a delay before the braking of every contingency, and allowed for before an
    // achieved acceleration is compared with a changed order (Feedback). Release B certifies the
    // way out of a corridor for a retreat that begins at once and for one that begins this much
    // later: with about 0.5 s and more an agent is not let in (Reason::NoWayOut).
    double response_time = 0;
    // s, >= 0. Wake-up latency from issuing an order to thrust changing. Planned in whole
    // coordination ticks, rounded up together with Clock::snapshot_age; at most
    // max_latency_ticks.
    double command_latency = 0;
    // [0, 1]. Degraded performance reported by the host; scales all three limits. 0 means
    // control is lost for now: the agent gets OrderKind::None and is treated as traffic that
    // does not yield, exactly like FlightState::Uncontrolled.
    double authority = 1.0;

    // --- Release B: what the pilot can do about attitude, relative to nothing but the reference
    // frame. Both must be > 0 for an agent that is to be brought to a socket; with either at 0 its
    // attitude is not the library's to ask for, and an approach is refused (Reason::CannotDock).
    double turn_rate = 0;          // rad/s, >= 0: held in any direction
    double turn_acceleration = 0;  // rad/s^2, >= 0
};

// What the pilot reported about the previous order. All of it is optional.
enum class PilotStatus : std::uint8_t {
    Unknown,    // nothing reported
    Tracking,   // following the order within its limits
    Saturated,  // thrusters at their limits; the order is not being met
    Arrived,    // a Hold is inside its tolerances
    NoControl,  // the pilot is not flying this body right now
};

struct Feedback {
    PilotStatus status = PilotStatus::Unknown;
    // m/s^2, reference axes. Achieved acceleration averaged over the last coordination period.
    bool has_achieved_acceleration = false;
    Vec3 achieved_acceleration{};
    // m, >= 0. Distance needed to null the velocity relative to the rest velocity, as measured
    // or estimated by the pilot (jetselect::estimate_stop). When it shows less braking than
    // Ability::max_braking promises, the library plans with the lower value.
    bool has_stopping_distance = false;
    double stopping_distance = 0;
};

enum class FlightState : std::uint8_t {
    // Independently piloted. Receives guidance.
    Active,
    // Moving, but not ours to steer right now: busy, unavailable, tumbling, or flown by
    // someone else. No order. It is traffic that never yields, predicted at constant velocity.
    Uncontrolled,
    // Parked, locked or otherwise part of another body. No order, and not traffic: its
    // geometry must be covered by its owner's Contact proxy. With docking.socket set it is
    // LOCKED in that socket, the change to this state is the host's lock acknowledgement, and
    // the owner is made large enough by the library (docking.h, THE OWNER'S SIZE). If the
    // library had let it into the corridor, the owner has that size already.
    Excluded,
};

struct Agent {
    Id id = no_id;     // persistent; unique among agents
    Id group = no_id;  // no_id: ungrouped. An id that is not in Snapshot::groups gives
                       // Status::MissingTarget for this agent, not a rejected tick.
    FlightState state = FlightState::Active;

    Vec3 position{};          // m, body origin
    Vec3 velocity{};          // m/s, body origin
    Quat orientation{};       // unit; body axes to reference axes
    Vec3 angular_velocity{};  // rad/s, reference axes

    // Collision geometry, centred on the body origin.
    Proxy proxy{};
    // m, body axes. The point that is guided to the slot, e.g. a shoe. Guidance moves the
    // body so that position + R * control_point reaches the target; attitude is the pilot's.
    Vec3 control_point{};

    Ability ability{};
    // m, 0 or >= min_spacing (style.h). Preferred centre spacing; 0 uses the group's
    // Style::spacing.
    double spacing = 0;
    // Right of way among cooperating agents: the higher value decides first and is given way
    // to. Equal values tie-break by id, lower first.
    std::int32_t priority = 0;

    // Slot or berth: m, offset from the group frame origin, in the frame's axes. Without a
    // slot a member keeps the offset it had when it joined (see Group).
    // A slot may be given a new value at any time, with or without a new Group::revision:
    // the member flies to the new one, and a jump of more than it could have flown in a tick
    // starts its progress record (Waiting / Blocked timing) afresh.
    bool has_slot = false;
    Vec3 slot{};
    // Fixed destination in the reference frame for an agent WITHOUT a group: m. An ungrouped
    // Active agent with no destination coasts under protection (Reason::NoGoal).
    // It may be given a new value at any time, on the same terms as a slot.
    bool has_destination = false;
    Vec3 destination{};

    Feedback feedback{};

    // Release B: the socket the host has committed this agent to, or locked it in. While a
    // docking is under way it takes the place of the slot or destination; the group, if any, is
    // where the agent goes back to. See docking.h.
    Docking docking{};
};

// Where a group is going: a destination, a leader or a moving home.
//
// Either a track given here, or the body of an agent or contact in this snapshot (anchor).
// With an anchor the pose fields below are ignored and the anchor's own state is used; if the
// anchor is not in the snapshot the group has no target (Status::MissingTarget). A track
// with valid == false means "I have no track right now" and is handled the same way.
// A target is NEVER replaced by the origin of the reference frame.
struct Frame {
    Entity anchor_kind = Entity::None;  // None, Agent or Contact
    Id anchor = no_id;

    bool valid = true;
    Vec3 position{};          // m, frame origin
    Vec3 velocity{};          // m/s; also the rest velocity of the group's members
    Vec3 acceleration{};      // m/s^2, feedforward; zero if unknown
    Quat orientation{};       // unit; frame axes to reference axes
    Vec3 angular_velocity{};  // rad/s, reference axes
    // s, >= 0. Age of this track at the snapshot instant. It is advanced by this much at
    // constant velocity and acceleration. Older than Config::routing.max_target_age the
    // target is stale (Status::StaleTarget) and members coast under protection.
    double age = 0;
};

// One point of a host-supplied route, in the reference frame. Members fly the waypoints in
// order, then to their slots. The straight run TO this waypoint is a corridor of this radius;
// it applies until the member starts to steer for the next waypoint, which is up to
// min(Style::spacing, corridor radius) before this one (see speed_cap), and the run to the
// first waypoint has no corridor that binds: the library does not know where it began.
// Members slow before a waypoint so that the turn there keeps the corridor of the next run;
// a member that is outside the corridor of its run has Reason::RouteBlocked and its group
// reports needs_new_route.
//
// A corridor is advisory: it shapes what a member prefers and is not part of the clearance
// check. A member does leave it when the way round an obstacle lies outside (the request for
// a new route is raised as soon as the detour is planned, seconds before, and stays up until
// the member is back inside), when avoidance pushes it out, or when it has no room to slow
// for a turn. Its Status stays Valid while it does: the order is safe and the member gets
// on. Do not use a corridor to keep members out of something; give that as a Contact.
struct Waypoint {
    Vec3 position{};                     // m
    double corridor_radius = infinity;   // m, > 0; infinity: no corridor
    // m/s, > 0, on the run to this waypoint. Like Style::cruise_speed it caps the speed a
    // member prefers, not the speed of an avoidance.
    //
    // Where the run ends. A member starts to steer for the next waypoint (and
    // GroupReport::waypoint_index and the corridor move on) a little before this one: when
    // it is within Style::spacing of its lane's point at the waypoint (within the corridor
    // radius, if that is less), and on the run to the first waypoint also when the group's
    // frame, as placed by this member's slot, is that near, so that a member whose slot
    // trails turns with its group. The cap does not end there. It holds until the member is
    // through the plane at this waypoint that halves the turn (on a straight route, the
    // plane across the run), and from where the member starts to steer for the next
    // waypoint until then the lower of this cap and the next one applies. Two exceptions:
    // at the FIRST waypoint the plane is the one across the run that follows, so at a turn
    // there a member on the inside of the turn loses the cap when it starts to steer on;
    // and where the route doubles back exactly the cap ends when the member starts to
    // steer on.
    double speed_cap = infinity;
};

enum class GroupMode : std::uint8_t {
    // Loose: slots, if any, are berths that matter at the end; the flock terms of Style act
    // on the way. A member without a slot keeps its offset from the group centroid.
    School,
    // Every member tracks its slot in the moving, rotating frame all the time.
    Formation,
    // Loose shell around the frame origin: a member without a slot holds its own bearing at
    // distance `standoff`. An agent the frame is anchored to must not be a member of the
    // group itself: it would be given a station `standoff` away from its own position.
    Escort,
};

// When a member counts as arrived, and the group as ready.
struct ArrivalPolicy {
    double position_tolerance = 0.5;  // m, > 0; guided point to slot
    double speed_tolerance = 0.10;    // m/s, > 0; relative to the slot
    double hold_time = 2.0;           // s, >= 0; continuously inside both
};

struct Group {
    Id id = no_id;  // persistent; unique among groups
    GroupMode mode = GroupMode::School;
    Frame frame{};
    // Route: Snapshot::waypoints[first_waypoint, first_waypoint + waypoint_count).
    std::uint32_t first_waypoint = 0;
    std::uint32_t waypoint_count = 0;
    double standoff = 0;  // m, >= 0; Escort shell radius
    Style style = Style::loose();
    ArrivalPolicy arrival{};
    // Bump when the group is given a new destination or leader. Members then start a new leg:
    // route position, progress and arrival latches reset; passing sides, authority and the
    // committed plan are kept, so motion stays continuous. A target that merely moves does
    // not need a bump, and neither does one that is put somewhere else (a frame, slot or
    // destination that jumps): progress is then measured afresh, and the route position is
    // kept. Bump it to fly the route again from its first waypoint.
    std::uint32_t revision = 0;
};

enum class ContactKind : std::uint8_t {
    // A body whose motion is certain: it keeps `velocity` exactly (usually zero). Checked
    // without a time limit, and routed around when it stands still relative to a group.
    Obstacle,
    // A mover that is not ours: player, capital ship, debris. A timestamped constant-velocity
    // assumption that widens with time by the two uncertainty values below.
    Traffic,
};

// Anything that is not an agent: obstacles, player traffic, capital ships, bodies with
// attached drones. A contact never cooperates and is never assumed to yield; agents take the
// whole responsibility for staying clear of it.
struct Contact {
    Id id = no_id;  // persistent; unique among contacts
    ContactKind kind = ContactKind::Obstacle;

    Vec3 position{};          // m, body origin
    Vec3 velocity{};          // m/s
    Quat orientation{};       // unit
    Vec3 angular_velocity{};  // rad/s, reference axes; only used for compound proxies

    Proxy proxy{};
    double margin = 0;  // m, >= 0. Extra surface clearance for this contact.
    // s, >= 0. Age of the track at the snapshot instant; advanced at constant velocity.
    double age = 0;
    // Traffic only. The keep-out radius grows by velocity_uncertainty * t (m/s, >= 0) and by
    // acceleration_bound * t^2 / 2 (m/s^2, >= 0) over prediction time t, age included. This
    // is the allowance for turns and missed updates.
    double velocity_uncertainty = 0;
    double acceleration_bound = 0;

    // Release B; read only for the owner of a socket. What the host knows of how its motion
    // changes, reference axes. It is not planned with: it is compared with the owner's
    // Socket::motion_uncertainty, and an owner that manoeuvres harder than that is not
    // approached, or is left (Reason::OwnerManoeuvring). Leave them 0 if they are not known; then
    // motion_uncertainty has to cover whatever the owner may do.
    Vec3 acceleration{};          // m/s^2
    Vec3 angular_acceleration{};  // rad/s^2
};

struct Snapshot {
    Clock clock{};
    std::span<const Agent> agents;              // every agent of every group, any order
    std::span<const Group> groups;
    std::span<const Contact> contacts;
    std::span<const ProxySphere> proxy_spheres;  // compound proxies
    std::span<const Waypoint> waypoints;         // routes
    // Release B. NOT IMPLEMENTED YET: a snapshot with sockets, or with an agent that has a
    // docking.command or a docking.socket, is refused with Problem::NotImplemented.
    std::span<const Socket> sockets;
};

}  // namespace flightweave
