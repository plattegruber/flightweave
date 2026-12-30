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
//      One without a group then stays with the owner's velocity for as long as the command stands.
//   6. To undock, the host first sets command = Withdraw on the agent that is still locked. Its
//      Guidance then reports Phase::ReadyToRelease on every tick on which the way out is clear.
//      On the next tick the host lets go: FlightState::Active, command and socket as they were.
//      (Letting go unasked is accepted too; the agent then does the best it can.)
//
// THE OWNER'S SIZE. A contact counts as large enough to cover every socket of it that an agent
// is committed to or locked in, with that agent docked: the library works that out from the slot
// pose, so the host leaves the proxy as it is when it latches. While that is more than the proxy
// covers, the contact is one sphere, also if its proxy is a compound one. An agent whose socket
// is no longer in the snapshot must be covered by the proxy.
//
// THE CORRIDOR. Release A keeps the bounding spheres of two bodies a gap apart, which no
// latching can. So one pair of bodies, an agent and the owner of the socket it is committed
// to, may come closer than that, in one region only: while the shoe is in the FUNNEL of the
// socket. With the shoe at p + axis * x + side (owner axes, side perpendicular to the axis) that
// region is
//
//      x >= -capture.position      |side| <= funnel_radius + funnel_slope * max(x, 0)
//
// Every other pair, and this pair everywhere else, keeps the gap release A keeps. THE HOST
// PROMISES that the hull of an agent whose shoe is in the funnel, turned as `orientation`
// says to within capture.angle * (1 + min(x, 1 m) / 1 m), touches nothing that is fixed to the
// owner, docked neighbours included. The library cannot see hulls; it only sees spheres. An agent
// that is off by more, in place or in attitude, is taken out again (Reason::OffApproach).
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
// measured on the real shoe against the real socket. The defaults are those of B01.
struct CaptureTolerance {
    double position = 0.05;                // m, > 0
    double speed = 0.05;                   // m/s, > 0; of the two points, spin included
    double angle = 0.017453292519943295;   // rad, > 0; 1 degree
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

    // The local slot pose, in the owner's axes. A socket is where these say: one that is given
    // other numbers has moved, and an agent in its corridor leaves by the old ones.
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
    double approach_speed = 0.5;  // m/s, > 0. Fastest closing speed inside the corridor.
    double funnel_radius = 0.10;  // m, > 0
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
    bool pinned = false;       // assign() must keep `socket` for this agent
    std::uint64_t traits = 0;  // what it can offer; see Socket::needs

    constexpr bool operator==(const Docking&) const = default;
};

}  // namespace flightweave
