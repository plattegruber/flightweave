// Internal. The way to a berth round berths that are taken.
//
// A holding agent is certified as a ball of its radius plus the hold allowance (arrival.h),
// and a mover must keep the required gap from that ball. In a lattice of berths that is
// tight enough to be worth flying (the benchmark's: 12 m pitch, 3.3 m bodies, 8.85 m between
// the centres of a mover and a holder) there is no way THROUGH: the widest opening, the
// middle of four berths, is 8.49 m from each. An agent whose straight line to its berth runs
// through taken berths flew into the block, came to rest in a pocket between the layers and
// stayed there, Blocked, while its neighbours parked round it.
//
// So the preference leads it round: out along a direction in which its own berth is open,
// to where every taken berth lies behind, across, and in along that direction. Like the
// detour round obstacles (detour.h) this is part of the PREFERENCE and nothing else. The
// selection (select.h) checks every body regardless; no check, tier or gap depends on it.
//
// It reads the snapshot's states, the targets as resolved for this tick and the `holding`
// flags and stand-offs as they were before any agent chose, never another agent's choice of the same tick, so the result
// does not depend on the order agents are processed in. Fixed storage, no heap.
#pragma once

#include <cstdint>

#include "model.h"

namespace flightweave::detail {

struct BerthRoute {
    // The straight line from the guided point to the berth is closed by a taken berth.
    bool blocked = false;
    // ... and there is a way round: `aim` and `remaining` are set. Blocked without a way
    // round, the agent is left to its straight preference and the stall ladder
    // (progress.h): the berth cannot be reached until the host changes something.
    bool active = false;
    Vec3 aim{};            // m, where to head now
    double remaining = 0;  // m, the way to the berth along the route, from the guided point
    // 1 + the index of the frame axis the berth is approached along (+x -x +y -y +z -z), 0 if
    // it is none of them or there is no route. Fed back as `kept` on the next tick.
    std::uint8_t direction = 0;
    // The route leads through the berth of an agent that has backed out for this one
    // (progress.h, STAND-OFF): `aim` is that berth, and `direction` belongs to the way on.
    bool through_gap = false;
    std::uint32_t blocker = npos;  // agent whose taken berth closes the line (the first along it)
};

// The route of guided agent `agent`, on its final leg, to `berth` (its target position).
//
// OWNERS. Another guided agent with a goal counts if it has the same rest velocity (within
// Routing::static_speed_tolerance), a target at rest in that frame, and is not giving way;
// one that does not hold its berth yet only if its group has no route left to fly. Its
// berth is HELD if it is holding it (Memory, as the tick began) and TAKEN if it is held or
// the owner has less far to go to it than this agent has to its own: it will be there
// first. An owner that still flies also has a LANE, the segment from where it is to its
// berth.
// With b = both radii + the owner's hold allowance + the pair's required gap (what a mover
// must keep from the holder, centre to centre), r = Routing::detour_release and d the
// distance between the two berths, a berth with d >= b is given
//   the closing radius   min(b + r, d - 2 r)    for the legs of a route
//   the ray radius       min(b + 2 r, d - r)    for the last leg, in to the berth
//   the plane distance   b + Routing::detour_margin
//   the wide radius      the mean of the closing radius and the plane distance
// and its lane both radii. A berth with d < b cannot be held beside this agent's own and
// is left to the selection.
//
// BLOCKED. Each berth is tested against the part of the straight line that is still to be
// flown when its owner gets there: all of it for a holder, the last (reach - to go) metres
// for an owner on its way, nothing for one with further to go than this agent. Blocked if
// that part comes within the closing radius; a berth the line starts inside the radius of
// closes it only if the line leads toward it. `latched` is the answer of the last tick:
// then the ray radius is used and two releases more of the line (hysteresis).
//
// THE ROUTE. Directions on offer: the six axes of the group frame (reference axes for an
// agent without a group), away from each of the six taken berths nearest to this one, away
// from all of those that are about as near as the nearest, and away from the taken berths
// the agent is itself within the plane distance of. For a direction n, the plane P(n) lies
// the plane distance beyond every taken berth within reach (plus two plane distances) of
// this one: beyond P(n) every straight line is clear of those. The berth is OPEN along n
// if the segment from it to P(n) along n keeps the ray radius from every taken berth; the
// point where it meets P(n) is the gate. A route is
//   guided point -> W: straight along u to P(u)       (u.n >= 0)
//                -> E: along n to P(n)
//                -> G: across P(n) to the gate
//                -> the berth, along -n
// over all open n and all u on offer. W..E and E..G must keep the closing radius from every
// taken berth; the way out to W only from the berths that are held now, since through
// berths that are about to be taken it is a way out still. The route chosen is the one of
// least cost: its length, with the way out to W counted five times over, and W..E as well
// if the way out or W..E comes within a taken berth or an owner's lane (the route is then
// "among" them: it leads through their traffic, and the sooner it is over the better).
// The cost of a route along the frame axis `kept` (BerthRoute::direction of the last tick)
// is taken at four fifths, so that two routes of about one length do not alternate.
//
// THE AIM is the furthest of G, three points between E and G, E and the middle of W..E
// that is more than r away and can be reached in a straight line that keeps the wide radius
// from every taken berth, and, unless the route is among them, both radii from every lane.
// If none can, it is the next corner of the route that is more than r away. `remaining` is
// the way to the berth through the aim and on along the route. When the straight line to
// the berth is no longer closed the route is over.
BerthRoute berth_route(const World& world, std::uint32_t agent, Vec3 berth, bool latched,
                       std::uint8_t kept);

}  // namespace flightweave::detail
