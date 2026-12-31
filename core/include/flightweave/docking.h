// Sockets, and what the host asks of an agent about one.
//
// A socket is a place on a moving, turning body where the control point of an agent (a shoe)
// is latched. The HOST owns the sockets, the match and the latch; the library brings the agent
// there, says when it is ready, and takes it away again:
//
//   1. The host puts the sockets into Snapshot::sockets, every tick, in the axes of their
//      owner. It decides which agent goes to which one, with or without assign() (assign.h).
//   2. It commits the match by setting Agent::docking = {.socket = K, .command = Approach} on
//      every tick from then on. That is the only thing that starts an approach.
//   3. step() flies the agent to a staging point on the socket's axis, turns it, lets one agent
//      at a time into the corridor, matches velocity, closes in, and reports
//      Phase::ReadyToLatch once the capture tolerances have been held for their time.
//   4. The host closes its latch and says so: FlightState::Excluded, with docking.socket still
//      naming the socket. That is the lock acknowledgement; it is accepted in any phase. Guidance
//      of the agent ends. From then on it is part of its owner: see THE OWNER'S SIZE.
//   5. To cancel, the host sets command = Withdraw with the same socket. The agent leaves along
//      the axis and is an ordinary agent, with its own group and slot, as soon as it is outside.
//      One without a group and without a destination then stays beside the owner, at the distance
//      at which others wait or where it is if that is further, for as long as the command stands.
//   6. To undock, the host first sets command = Withdraw on the agent that is still locked. Its
//      Guidance then reports Phase::ReadyToRelease on every tick on which the way out is clear.
//      On the next tick the host lets go: FlightState::Active, command and socket as they were.
//      (Letting go unasked is accepted too; the agent then does the best it can.)
//      While it is not clear, reason and limiting_id say why: CorridorTaken, CorridorSwept (that
//      body is too near to the way out), NoWayOut, AxisInward, SocketMissing.
//      A grant holds for the NEXT snapshot and lapses with it: an agent that is still locked
//      there is asked about afresh, and only the phase of the last step() counts. Several agents
//      may be granted on one tick; their ways out are clear of each other, so the host may let
//      go any of them. Of two that would be in each other's way the one with the higher
//      priority, then the lower id, is granted, the other once the first is out of the way. An
//      agent that has the grant and is not let go keeps those behind it waiting: take its
//      command back (None) if it is to stay.
//
// THE OWNER'S SIZE. A contact counts as large enough to cover, docked, every agent that is locked
// in a socket of it, in the corridor of one, or let in next. The library works that out from the
// slot pose, so the host leaves the proxy as it is when it latches. A commitment alone changes
// nothing: the contact grows when the agent is on its way in, and only at a moment at which every
// other agent's way of stopping keeps clear of the larger sphere. Agents whose station is too
// near for that, or in the way in or out, are led aside first and return later
// (Reason::MakingRoom). One without a goal is not moved. While somebody does not leave, the agent
// that wants in waits with Reason::OwnerCrowded and that one as the limiting body. While the size
// is more than the proxy covers, the contact is one sphere, also if its proxy is a compound one.
// An agent whose socket is no longer in the snapshot must be covered by the proxy. An agent the
// host locks although the library had not let it in counts from that tick on; then the sphere may
// grow over somebody, and that is the host's doing.
//
// THE CORRIDOR. Release A keeps the bounding spheres of two bodies a gap apart, which no
// latching can. So one pair of bodies, an agent and the owner of the socket it is committed
// to, may come closer than that, in one region only: while the shoe is in the FUNNEL of the
// socket. With the shoe at p + axis * x + side (owner axes, side perpendicular to the axis) that
// region is
//
//      x >= -capture.position      |side| <= funnel_radius + funnel_slope * max(x, 0)
//
// Every other pair, and this pair everywhere else, keeps the gap release A keeps. The axis must
// lead away from the owner: with s the place of the body origin when docked (owner axes), a
// socket with s . axis < 0 is refused (Reason::AxisInward), because its funnel would lead
// through the owner. THE HOST PROMISES that the hull of an agent whose shoe is in the funnel,
// turned as `orientation` says to within capture.angle * (1 + min(x, 1 m) / 1 m), touches nothing
// that is fixed to the owner, DOCKED NEIGHBOURS INCLUDED. The library cannot see hulls, and it
// does not check an agent in the corridor against agents locked in other sockets of that owner:
// their spheres may overlap where the hulls have room (seats 7 m apart leave spheres of 3.3 m
// 0.4 m). An agent that is off by more, in place or in attitude, is taken out again
// (Reason::OffApproach).
#pragma once

#include <cstdint>

#include "flightweave/math.h"
#include "flightweave/types.h"

namespace flightweave {

// What the host says about a socket. A socket whose agent is locked (FlightState::Excluded
// with docking.socket naming it) counts as taken whatever this says; there is no need to
// change it as well.
enum class SocketState : std::uint8_t {
    Open,      // may be approached
    Occupied,  // something else is in it
    Closed,    // out of service for now
};

// When an agent is ready to be latched: all four at once, for hold_time without a break,
// measured on the real shoe against the real socket. The defaults are those of B01. An agent is
// only called ready while it is within 95% of `position` and 80% of `speed`, `angle` and `rate`:
// the library sees it once a tick, and neither what happens in between nor rounding is to break the
// hold. What the host measures wrong is not in that: where the error can be more than 5% of
// `position` or 20% of one of the others, a judge that knows the truth may see the hold
// interrupted.
struct CaptureTolerance {
    // m (0, funnel_radius]. The end of the funnel lies this far past the socket, and the way out
    // is certified with the shoe swung by `angle` about the body origin: with a control point
    // |c| from the origin, angle * |c| must stay clearly below `position`, or nobody gets in
    // (Reason::NoWayOut).
    double position = 0.05;
    double speed = 0.05;                   // m/s, > 0; of the two points, spin included
    double angle = 0.017453292519943295;   // rad (0, 0.1]; 1 degree
    double rate = 0.008726646259971648;    // rad/s, > 0; 0.5 degrees per second
    double hold_time = 0.5;                // s, >= 0

    constexpr bool operator==(const CaptureTolerance&) const = default;
};

struct Socket {
    Id id = no_id;  // persistent; unique among sockets
    // The body it is fixed to: a Contact of the same snapshot. (Entity::Agent is reserved; it
    // is refused with Problem::SocketOutOfRange.) An owner that is not in the snapshot is not
    // a problem: its sockets cannot be used (Reason::SocketMissing).
    Entity owner_kind = Entity::Contact;
    Id owner = no_id;

    // The local slot pose, in the owner's axes. An agent in the corridor flies by the pose of the
    // tick it entered on. A socket has MOVED, and the agent leaves by the old pose, when it names
    // another owner, or its position is more than 0.01 * capture.position from that pose, or its
    // axis or its orientation differs by more than 0.01 * capture.angle (q and -q are the same
    // orientation). Less than that is rounding and is ignored. Of the rest, corridor,
    // approach_speed, funnel_radius, funnel_slope, capture.position as the funnel's end, and
    // motion_uncertainty are those of the entry until the agent is out; state and the capture
    // tolerances count as the snapshot has them. staging matters only outside.
    Vec3 position{};         // m: where the control point belongs
    Vec3 axis{1, 0, 0};      // unit: the way OUT. The approach is flown against it.
    Quat orientation{};      // unit; the docked agent's body axes to the owner's axes

    SocketState state = SocketState::Open;
    // assign(): the formation is not feasible unless this socket is filled.
    bool required = false;
    // assign(): only an agent whose Docking::traits has all of these bits may be matched here.
    std::uint64_t needs = 0;
    // Sockets that share this value are entered one agent at a time. no_id: a corridor of its
    // own. Give neighbouring sockets one corridor when two agents side by side in them would
    // come closer than two agents may (1.5 m between the spheres with the defaults).
    Id corridor = no_id;

    // m, >= 0. Depth of the staging point: how far out along the axis the shoe waits. 0: the
    // library places it (Config::docking.staging_gap). One too close for an agent to be held
    // there is not used: Reason::StagingTooClose.
    double staging = 0;
    // m/s, > 0. Fastest closing speed inside the corridor. An agent that is called back while it is
    // still outside the clearance everybody keeps (Safety::min_surface_gap), and no longer has any
    // business inside it, cannot stop on the spot. It may come nearer than that by up to
    //     v (L dt + t) + v^2 / (2 a)
    // with v the speed it closes at then, this one at most; L the ticks its orders are late
    // (command_latency and snapshot_age, rounded up); t its response_time; and a the smaller of
    // acceleration_fraction times its max_braking and speed_gain times withdraw_speed. With the
    // defaults and 2 m/s^2: 0.07 m; 0.14 m with 3 ticks of 0.05 s, but 0.58 m at 1.2 m/s. One that
    // cannot accelerate as hard as a out along the axis (Ability::has_axis_limits, authority) comes
    // as much nearer as it takes longer. It is in its funnel all the while, so the hulls stay apart.
    // While a body comes by, one that is called back may also go on in, further than that, and wait
    // in its corridor until the body has passed.
    double approach_speed = 0.5;
    double funnel_radius = 0.10;  // m (0, 1]
    double funnel_slope = 0.25;   // [0, 1]
    // m/s^2, >= 0. How far the owner's motion may depart from constant velocity and constant
    // angular velocity, at the distance of an approaching agent: its linear acceleration plus
    // angular acceleration times that distance. The way out is certified against this much for as
    // long as it takes. A slow precession counts: 0.0032 rad/s^2 at 19.5 m is 0.062.
    double motion_uncertainty = 0.05;

    CaptureTolerance capture{};

    constexpr bool operator==(const Socket&) const = default;
};

enum class DockingCommand : std::uint8_t {
    None,      // nothing to do with a socket. For an agent that is in a corridor: Withdraw.
    Approach,  // go to `socket`, align, close in, report ready, hold until locked
    Withdraw,  // leave the corridor of `socket`; an ordinary agent once outside
};

// The host's side of a docking, part of every Agent.
struct Docking {
    // The match the host has committed: the socket the command is about. For a locked agent
    // (FlightState::Excluded) the socket it is locked in, which is what makes that one taken.
    Id socket = no_id;
    DockingCommand command = DockingCommand::None;
    // The rest is for assign() only; step() does not read it.
    bool seeking = false;      // assign() may give this agent a socket
    // assign() keeps `socket` for this agent, unless somebody with a better claim to it is there:
    // locked, then in its corridor, then pinned, then the lower id.
    bool pinned = false;
    std::uint64_t traits = 0;  // what it can offer; see Socket::needs

    constexpr bool operator==(const Docking&) const = default;
};

}  // namespace flightweave
