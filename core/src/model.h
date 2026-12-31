// Internal. The working model of one tick: what the snapshot, Config and Memory resolve to
// before anything is decided. Every module reads these types; none of them owns storage.
// All arrays live in the Workspace (arena.h) and are indexed in ascending id.
//
// Conventions used throughout core/src:
//   * "decision instant" is the snapshot instant; tracks and contacts are advanced to it by
//     their age. Path time t = 0 is the decision instant.
//   * positions and velocities are body-origin values in the reference frame unless a name
//     says "point" (the guided control point).
//   * every loop and every floating-point sum runs in ascending id, or in decision order
//     where stated. Nothing may depend on input array order or on addresses.
//   * + - * / and sqrt only. No transcendental functions.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "flightweave/config.h"
#include "flightweave/debug.h"
#include "flightweave/math.h"
#include "flightweave/memory.h"
#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "flightweave/status.h"
#include "flightweave/types.h"

namespace flightweave::detail {

inline constexpr std::uint32_t npos = ~std::uint32_t{0};

// --- Paths -----------------------------------------------------------------------------

// Orders in flight, the commit, then either hold and brake (a contingency) or ramp, hold and
// brake for the target (an intent).
inline constexpr std::size_t max_path_segments = max_latency_ticks + 4;

struct Segment {
    double duration = 0;  // s, > 0
    Vec3 acceleration{};  // m/s^2, constant
};

// A predicted motion: constant acceleration per segment, then constant velocity for ever.
// Used for contingencies (certified plans), intents (announced motion) and contacts.
struct Path {
    Vec3 position{};  // m, at t = 0
    Vec3 velocity{};  // m/s, at t = 0
    std::array<Segment, max_path_segments> segments{};
    std::uint32_t count = 0;  // segments in use
    double rest_time = 0;     // s, sum of the durations: unaccelerated from here on
    // m. Bounding radius about the path point, hold allowance included. The keep-out grows
    // with time for uncertain movers: radius + growth * t + growth2 * t^2 / 2.
    double radius = 0;
    double growth = 0;   // m/s
    double growth2 = 0;  // m/s^2
};

struct PathState {
    Vec3 position{};
    Vec3 velocity{};
};

// What a path is known by when pairs are tested before they are swept (bounds.h): samples at
// common instants, and what is needed to say how far the path can be from the chord between any
// two of them.
inline constexpr std::size_t path_nodes = 11;
struct PathBounds {
    // At node_time[k]. Most tests read this of two instants, the start and the end, and no more.
    struct Node {
        Vec3 at{};              // m, the position
        double from_start = 0;  // m, the error (1) of bounds.h for the chord from the start
    };
    // The size of the acceleration integrated from the start: |a| and |a| t. The integral of
    // |a| t^2 follows from them and Node::from_start.
    struct Moments {
        double zeroth = 0;  // m/s
        double first = 0;   // m
    };
    double radius = 0;    // m, with room for rounding
    bool usable = false;  // false: tests show nothing, every pair is swept
    std::array<Node, path_nodes> nodes{};
    std::array<Moments, path_nodes> bending{};

    const Node& node(std::size_t k) const { return nodes[k]; }
    const Moments& moments(std::size_t k) const { return bending[k]; }
};

// One sphere of a compound proxy in reference axes (R * ProxySphere::center), attitude taken
// as constant over the prediction.
struct SphereAt {
    Vec3 offset{};      // m, from the path point
    // m, at t = 0. It replaces Path::radius for this sphere, so whatever the caller folded
    // into Path::radius beyond the proxy (hold allowance, growth accrued over a contact's
    // age) must be added here as well. The path's growth and growth2 apply to every sphere.
    double radius = 0;
};

// --- Resolved inputs -------------------------------------------------------------------

// Planning limits of one agent this tick, after Config fractions, Ability::authority, the
// remembered authority scale and stopping-distance feedback.
struct Planning {
    double speed_cap = 0;          // m/s relative to the rest velocity
    double acceleration = 0;       // m/s^2, largest ordered acceleration (isotropic part)
    double contingency_brake = 0;  // m/s^2, Guidance::fallback_brake
    // m/s^2, release B: what a way out may push with in any direction, whatever the motion.
    double retreat_push = 0;
    double arrival_brake = 0;      // m/s^2, arrival curve
    std::uint32_t latency_ticks = 0;  // whole ticks, snapshot age included
    double response_delay = 0;     // s, Ability::response_time
    double scale = 1;              // Ability::authority * remembered scale
};

// Where one agent is going, at the decision instant.
struct Target {
    // Valid: fly to it. StaleTarget / MissingTarget: coast under protection. NoControl is not
    // used here.
    Status status = Status::MissingTarget;
    bool has_goal = false;    // false with Status::Valid: Active, ungrouped, no destination
    Vec3 position{};          // m, where the guided point belongs (slot, berth, destination)
    Vec3 velocity{};          // m/s, of that point, w x r included
    Vec3 acceleration{};      // m/s^2 feedforward: frame acceleration plus w x (w x r)
    Vec3 offset{};            // m, slot offset in frame axes (Guidance::target_offset)
    Vec3 rest_velocity{};     // m/s, the rest velocity the target asks for (frame velocity)
    Entity anchor_kind = Entity::None;
    Id anchor = no_id;
};

// Either an agent or a contact, by index into the World arrays.
struct BodyRef {
    Entity kind = Entity::None;
    std::uint32_t index = npos;

    constexpr bool operator==(const BodyRef&) const = default;
};

// Giving way (giveway.h): the agent's station lies in the way of a body that moves relative
// to it and will not go round, and has been given up until that body has gone by.
struct GiveWay {
    bool active = false;
    // Release B: out of the room a docking needs (room.h, make_room). `body` is the one that docks,
    // or the owner. Reason MakingRoom.
    bool room = false;
    // Release B: beside an owner: to where it is clear of the body and of the owner until the body
    // is gone (dodge.h, refuge), and not only of the body's track.
    bool refuge = false;
    BodyRef body{};   // what it gives way to
    Vec3 station{};   // m, the target position it gave up
    Vec3 offset{};    // m, reference axes: stand-off = station + offset
    Vec3 velocity{};      // release B. m/s, m/s^2: by how much the stand-off moves otherwise than the
    Vec3 acceleration{};  // station, because it turns with an owner too
};

struct AgentView {
    const Agent* in = nullptr;
    std::uint32_t group = npos;      // index into World::groups; npos if none or unknown
    bool guided = false;             // Active with authority > 0 and a pilot in control
    bool body = false;               // takes part as a body: every state but Excluded
    bool rides = false;              // release B: its station turns with an owner of sockets (room.h)
    Vec3 position{};                 // m, body origin
    Vec3 velocity{};                 // m/s
    Vec3 arm{};                      // m, R * control_point, reference axes
    Vec3 point{};                    // m, guided point = position + arm
    Vec3 point_velocity{};           // m/s, velocity + w x arm
    double radius = 0;               // m, Proxy::radius
    // The compound proxy, as World::proxy_spheres[first_sphere, first_sphere + sphere_count).
    // sphere_count is 0 for a body that is its bounding sphere: one given without spheres,
    // and one that spins (its spheres would not stay where the snapshot has them).
    std::uint32_t first_sphere = 0;
    std::uint32_t sphere_count = 0;
    Planning planning{};
    Target target{};                 // while giving way: at the stand-off, not the station
    GiveWay give_way{};
    Vec3 rest_velocity{};            // m/s, the rest velocity already certified: Memory's
                                     // if it holds a plan, else the target's, else (no
                                     // plan and no valid target, or not guided) the present
                                     // velocity. select() overwrites it with the rest
                                     // velocity of the contingency it publishes, so agents
                                     // deciding later classify this one by the plan they see
    double spacing = 0;              // m, preferred spacing before the trait factor
    std::uint32_t dock = npos;       // index into World::docks; npos: nothing to do with a socket
    // Release B: index into World::contacts of the owner beside which it stays, called back and
    // with nowhere else to go (dock.h, dock_targets); npos.
    std::uint32_t beside = npos;
};

struct ContactView {
    const Contact* in = nullptr;
    Vec3 position{};   // m, advanced by Contact::age
    Vec3 velocity{};   // m/s
    double radius = 0;  // m, Proxy::radius
    // The compound proxy, as for AgentView: sphere_count 0 means "its bounding sphere".
    std::uint32_t first_sphere = 0;
    std::uint32_t sphere_count = 0;
    double margin = 0;  // m
    double growth = 0;  // m/s; 0 for obstacles
    double growth2 = 0;  // m/s^2
    double age_growth = 0;  // m, keep-out growth already accrued over Contact::age
    bool obstacle = false;
    // Release B (dock.h, "The owner's size"). `radius` and `sphere_count` are what the agent whose
    // turn it is sees; these are what they are set from. Without docks nobody reads them.
    double plain_radius = 0;            // m, as resolved: Proxy::radius
    std::uint32_t plain_spheres = 0;    // as resolved
    double grown_radius = 0;            // m, with everybody docked who counts (dock.h)
};

struct GroupView {
    const Group* in = nullptr;
    Status target_status = Status::MissingTarget;  // Valid, StaleTarget or MissingTarget
    Vec3 position{};          // m, frame origin at the decision instant
    Vec3 velocity{};          // m/s
    Vec3 acceleration{};      // m/s^2
    Quat orientation{};
    Vec3 angular_velocity{};  // rad/s
    // Statistics over members that are bodies, in ascending id.
    std::uint32_t members = 0;
    Vec3 centroid{};          // m, of body origins; zero if no members
    Vec3 mean_velocity{};     // m/s
};

// --- Release B: sockets and the agents that have to do with one --------------------------

// The state of a rigid body at one instant, reference frame.
struct RigidState {
    Vec3 position{};          // m
    Vec3 velocity{};          // m/s
    Quat orientation{};
    Vec3 angular_velocity{};  // rad/s
};

struct SocketView {
    const Socket* in = nullptr;
    std::uint32_t owner = npos;   // index into World::contacts; npos: not in the snapshot
    std::uint32_t locked = npos;  // index into World::agents of the agent latched in it
};

// The part of a socket that is flown by, owner axes: from the snapshot while an agent is
// outside, from DockMemory once it is in the corridor.
struct SocketShape {
    Vec3 position{};           // m
    Vec3 axis{};               // unit, outward
    Quat orientation{};        // docked body axes to owner axes
    double funnel_radius = 0;  // m
    double funnel_slope = 0;
    double funnel_depth = 0;   // m, how far past the socket the shoe may be
};

// The real shoe against the real socket, seen in the owner's axes.
struct ShoeState {
    double depth = 0;        // m along the axis, outward
    double side = 0;         // m off the axis
    double closing = 0;      // m/s along the axis, inward
    double distance = 0;     // m, shoe to socket
    double speed_error = 0;  // m/s, of the two points
    double angle_error = 0;  // rad, less than pi
    double rate_error = 0;   // rad/s
};

struct DockView {
    std::uint32_t agent = npos;   // index into World::agents
    std::uint32_t socket = npos;  // index into World::sockets; npos: gone
    std::uint32_t contact = npos;  // the owner, index into World::contacts; npos: gone
    RigidState owner{};           // at the decision instant; remembered and advanced if gone
    SocketShape shape{};
    // m, owner axes: where the body origin is with the shoe in the socket, turned as docked.
    Vec3 seat{};
    double full_radius = 0;       // m, of the owner, for S and the staging point (dock.h)
    double seen_radius = 0;       // m, of the owner as this agent sees it while it is outside
    double keep_out = 0;          // m, S: centre distance from which release A's own checks hold
    double staging_depth = 0;     // m, depth of the shoe at the staging point
    double waiting_radius = 0;    // m, of the innermost sphere agents wait on
    double uncertainty = 0;       // m/s^2, the socket's motion_uncertainty and the pilot's share
    double approach_speed = 0;    // m/s
    CaptureTolerance capture{};
    ShoeState shoe{};
    bool wanted = false;          // the host wants it in, and nothing speaks against it
    bool aligned = false;         // on station, still and turned (stage Staged)
    bool swept = false;           // corridor_forecast found a body in the way
    Reason reason = Reason::None;  // why it is not wanted in, or not let in
    // SocketTaken, CorridorTaken: who has it or goes first. OwnerCrowded: who is in the way.
    BodyRef blocker{};
    // Inside, wanted, and standing still short of the socket: the agent the way on is not clear of.
    BodyRef held_up{};
    Quat orientation{};           // the attitude to have at the decision instant
    double retreat_margin = infinity;  // of the plan chosen this tick (AgentDebug)
    // m. How far it may be from the end of its published way out (Retreat::astray); 0 outside a
    // corridor. The others keep clear of it on top of what they keep (select.h, late_by).
    double astray = 0;
};

// --- Preference ------------------------------------------------------------------------

// Persistent per-agent differences, pure functions of (seed, id), already faded.
struct Traits {
    double speed_factor = 1;     // (0.94, 1]
    double response_factor = 1;  // [0.8, 1.2]
    double spacing_factor = 1;   // [0.85, 1.15]
    double detour_factor = 1;    // [1, 1.25]
    Vec3 lane_offset{};          // m, reference axes
};

// The preferred velocity of one agent and how it came about.
struct Preference {
    Vec3 velocity{};       // m/s, reference frame: what the agent would do if alone
    Vec3 feedforward{};    // m/s^2: target acceleration plus the arrival curve's own
    double cruise = 0;     // m/s, speed cap in force relative to the rest velocity
    double distance = 0;   // m, guided point to target
    double response_time = 1;  // s, style response with the trait factor
    Phase phase = Phase::Transit;
    Reason reason = Reason::None;
    bool wants_hold = false;        // inside the arrival tolerances: offer the Hold candidate
    bool route_blocked = false;     // detour failed: group needs a new route
    // The aim is nearer to an obstacle than an agent parked on it must keep: it cannot be
    // reached. Group needs a new route or target.
    bool goal_inside_keep_out = false;
    // The aim can be held but lies inside an obstacle's detour radius, so nothing is routed
    // round that obstacle. Not a fault while the agent gets there; the cause if it stalls.
    bool goal_near_obstacle = false;
    // Stalled (stage 3 and above), or on its way through a gap another agent made: the comfort
    // terms against other agents are left out of the cost (select.h). The checks are not touched.
    bool squeeze = false;
    BodyRef route_blocker{};        // contact responsible for any of the flags
    // Parts, for AgentDebug.
    Vec3 goal_velocity{};
    Vec3 cohesion{};
    Vec3 alignment{};
    Vec3 separation{};
    Vec3 sidestep{};
    Traits traits{};
};

// --- Choice ----------------------------------------------------------------------------

inline constexpr std::size_t max_candidates = 32;

// Fixed candidate indices; ties always go to the lower index. See candidates.h.
namespace candidate {
inline constexpr std::uint8_t hold = 0;       // keep station (only when Preference::wants_hold)
inline constexpr std::uint8_t preferred = 1;  // close the velocity error
inline constexpr std::uint8_t repeat = 2;     // last tick's acceleration and intent again
inline constexpr std::uint8_t coast = 3;      // zero acceleration
inline constexpr std::uint8_t brake = 4;      // brake to the rest velocity now
inline constexpr std::uint8_t keep = 5;       // the remainder of the last certified plan
inline constexpr std::uint8_t tangent = 6;    // 6, 7: analytic pass round the limiter(s)
inline constexpr std::uint8_t nudge = 8;      // 8..15: preferred plus a lateral nudge
inline constexpr std::uint8_t axis = 16;      // 16..21: +e1 -e1 +e2 -e2 +e3 -e3, full size
inline constexpr std::uint8_t corner = 22;    // 22..29: the eight corners, full size
inline constexpr std::uint8_t count = 30;
}  // namespace candidate
static_assert(candidate::count <= max_candidates);

struct Candidate {
    std::uint8_t index = 0;
    bool valid = false;
    Vec3 acceleration{};     // m/s^2 for the commit, already clamped to what is attainable
    Vec3 intent_velocity{};  // m/s, where carrying on leads
    Vec3 rest_velocity{};    // m/s, where its contingency brakes to
    Tick brake_tick = 0;     // Guidance::valid_until_tick it would carry
    double hold_time = 0;    // s between the end of the commit and the start of braking
    double base_cost = 0;    // cost without neighbours: deviation + effort + change
};

// Tiers, best first. I: the contingency clears every cooperating plan with the same rest
// velocity and every obstacle at rest in that frame, for ever. F: it clears traffic,
// uncontrolled agents and bodies with another rest velocity until the dwell time after rest.
// N: the intent keeps the required gap from every body over the pair's anticipation time.
namespace tier {
inline constexpr std::uint8_t clear = 0;          // I, F and N hold
inline constexpr std::uint8_t no_clean_stop = 1;  // I and N hold, F does not
inline constexpr std::uint8_t correct_later = 2;  // I and F hold, N does not
inline constexpr std::uint8_t conflict = 3;       // I holds, F and N do not
inline constexpr std::uint8_t invariant_lost = 4;  // I does not hold
}  // namespace tier

// What one candidate is predicted to do.
struct Evaluation {
    std::uint8_t tier = tier::invariant_lost;
    bool wrong_side = false;   // passes a body against the latched side, inside comfort
    double cost = 0;           // base_cost + comfort terms
    BodyRef limiter{};         // body with the smallest predicted gap over all three checks
    double closest_time = infinity;  // s
    double closest_gap = infinity;   // m, surface gap with the proxies as given
    double required_gap = 0;         // m, what the limiter must be given
    double violation_time = infinity;  // s, first predicted loss of a required gap
    double violation_gap = infinity;   // m, smallest gap minus required, over failed checks
    double closing_speed = 0;          // m/s at that minimum
    // m, <= 0. What is still missing of the required gap at the END of the interval of a
    // failed check (the largest such shortfall; 0 if the manoeuvre ends clear): where it
    // leaves the pair. Decides between candidates equal on the three above.
    double end_gap = 0;
    Check failed = Check::None;        // first check that failed: Invariant, CleanStop, Intent
};

// One other body as one agent sees it this tick; built once per agent, before its candidates.
struct ActiveBody {
    BodyRef body{};
    double required_gap = 0;   // m, surface gap this pair must keep (select.h)
    // m. Check F: the gap a contingency must keep from this body to count as a clean stop
    // from it. required_gap, unless the preferred manoeuvre shows that stopping would be the
    // closer call (select.h, "the stop that is the closer call").
    double stop_gap = 0;
    double comfort_gap = 0;    // m, surface gap this agent would like
    double anticipation = 0;   // s, how far the intents are compared
    double horizon = infinity;  // s, how far the contingency is checked; infinity under I
    double share = 1;          // 0..1, this agent's share of the comfort gap
    bool invariant = false;    // under check I (else under check F)
    bool check_contingency = true;  // false: provably clear for every candidate (culled)
    bool check_intent = true;       // false: provably beyond comfort for every candidate
    // A holding agent ignores the intent of this body: a cooperating agent that goes round
    // it (same rest velocity, or not on station itself; select.cpp, list_bodies).
    bool intent_exempt = false;
    bool has_side = false;
    // Release B, a pair with a dock in it: its new contingencies keep more, what late_by() says of
    // both (select.h). Such a pair is never culled.
    bool has_dock = false;
    Vec3 side{};               // unit: pass with this agent displaced along +side
};

// The outcome for one agent.
struct Decision {
    Candidate chosen{};
    Evaluation evaluation{};
    Evaluation preferred{};          // what candidate::preferred would have done
    bool kept_rest_velocity = false;  // chose a contingency to the old rest velocity
    std::uint16_t generated = 0;
    std::uint16_t evaluated = 0;
    std::uint16_t rejected_invariant = 0;
    std::uint16_t rejected_clean_stop = 0;
    std::uint16_t rejected_intent = 0;
    std::uint32_t pair_checks = 0;
    std::uint32_t side_evictions = 0;
};

// --- The world of one tick ---------------------------------------------------------------

struct World {
    const Snapshot* snapshot = nullptr;
    const Config* config = nullptr;
    Tick tick = 0;
    double dt = 0;                    // s
    std::uint64_t seed = 0;
    bool fresh = true;                // previous Memory had nothing committed
    std::uint32_t elapsed_ticks = 1;  // ticks since the previous commit; 1 when fresh

    std::span<AgentView> agents;      // ascending id
    std::span<ContactView> contacts;  // ascending id
    std::span<GroupView> groups;      // ascending id
    // Agent memory carried into this tick (membership.h), one per agent, same order. It is
    // the `agents` prefix of step()'s `next`.
    std::span<AgentMemory> memory;
    // Per agent, same order. Until an agent has decided these hold the remainder of its last
    // plan and its last intent; afterwards its new ones. `decided` tells which.
    std::span<Path> contingency;
    std::span<Path> intent;
    std::span<std::uint8_t> decided;
    // Bounds of the two paths above, kept with them (bounds.h). Empty in a World built without
    // them: every pair is then swept, with the same results.
    std::span<PathBounds> contingency_bounds;
    std::span<PathBounds> intent_bounds;

    // Compound proxies. `proxy_spheres` is Snapshot::proxy_spheres (body axes); the views'
    // sphere ranges index it. `sphere_scratch` is room for the spheres of two bodies in
    // reference axes, at least twice the longest range in use; a pair whose spheres do not
    // fit is checked as bounding spheres, which is conservative.
    std::span<const ProxySphere> proxy_spheres;
    std::span<SphereAt> sphere_scratch;

    // Release B. Sockets by ascending id; docks by ascending agent id, and their memory in the
    // same order (the `docks` prefix of step()'s `next`). Empty without sockets.
    std::span<const SocketView> sockets;
    std::span<DockView> docks;
    std::span<DockMemory> dock_memory;
};

// --- Helpers more than one module needs --------------------------------------------------
// They live here, once, and not in an unnamed namespace of each module: the core must also
// compile as a single translation unit (a unity build, which UnrealBuildTool makes of a
// module by default), where two unnamed-namespace helpers of one name collide.

// A goal that can be steered to: a target that resolved, with a position.
inline bool has_goal(const AgentView& agent) {
    return agent.target.status == Status::Valid && agent.target.has_goal;
}

// A body under its public name.
struct Named {
    Entity kind = Entity::None;
    Id id = no_id;
};

// The public name of a body the working model refers to by index; {None, no_id} for none.
inline Named name_of(const World& world, const BodyRef& body) {
    if (body.kind == Entity::Agent && body.index < world.agents.size() &&
        world.agents[body.index].in != nullptr) {
        return {Entity::Agent, world.agents[body.index].in->id};
    }
    if (body.kind == Entity::Contact && body.index < world.contacts.size() &&
        world.contacts[body.index].in != nullptr) {
        return {Entity::Contact, world.contacts[body.index].in->id};
    }
    return {};
}

}  // namespace flightweave::detail
