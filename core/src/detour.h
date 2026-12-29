// Internal. Local detours round obstacles (A6): the reason a group fans out and regroups
// without hand-authored lanes.
//
// The detour is part of the PREFERENCE, applied last so that nothing in the style can steer
// back into the obstacle. It turns the preferred direction out of the obstacle's tangent
// cone; it never touches speed. Safety does not rely on it: the selection in select.h checks
// every obstacle regardless. Its job is to deflect early, while a small heading change is
// enough.
#pragma once

#include <cstdint>

#include "model.h"
#include "route.h"

namespace flightweave::detail {

// The rest velocity a preference is built about: the one the target asks for while the agent
// has a valid goal (the preferred velocity heads for that target), else the one it has
// certified. Used for "at rest in the agent's rest frame" here and for the cap in preferred.h.
inline Vec3 preference_rest_velocity(const AgentView& agent) {
    return agent.target.status == Status::Valid && agent.target.has_goal
                   ? agent.target.rest_velocity
                   : agent.rest_velocity;
}

// True if the segment from `from` to `to` comes within `radius` of `center`.
bool segment_blocked(Vec3 from, Vec3 to, Vec3 center, double radius);

// The tangent direction from a point outside a sphere: with c = `to_center` (|c| > radius),
// sin = radius / |c|, cos = sqrt(1 - sin^2) and n = unit(plane_normal x c), the unit vector
//   unit(c) * cos + n * sin.
// `plane_normal` is the latched unit normal of the detour plane; it fixes the side for the
// whole pass, so the direction turns smoothly as the agent goes round. Inside the sphere
// (|c| <= radius) the result is unit(n - 0.5 * unit(c)): along the surface and outward.
Vec3 tangent_direction(Vec3 to_center, double radius, Vec3 plane_normal);

struct DetourResult {
    Vec3 velocity{};      // the preferred velocity, turned if need be, same length
    bool active = false;  // a detour is in force (Phase::Detour, Reason::Detour)
    bool blocked = false;  // it cannot be completed locally: Reason::RouteBlocked
    // The aim lies inside the detour radius of an obstacle: nothing is routed round it.
    bool goal_inside = false;
    // ... and nearer to it than an agent parked on the aim must keep: it cannot be held.
    bool goal_too_close = false;
    std::uint32_t obstacle = npos;  // index into World::contacts of the obstacle in force
    // With goal_inside: the obstacle whose detour radius contains the aim (the one it is
    // too close to, with goal_too_close).
    std::uint32_t goal_obstacle = npos;
};

// Applies the detour to `preferred` (m/s, reference frame) for an agent heading for `aim`.
//
// Obstacles considered: contacts of kind Obstacle whose velocity is within
// Routing::static_speed_tolerance of the agent's rest velocity, nearer than
// lookahead_time * cruise, in ascending distance (ties by id). For each, with
//   rho = obstacle radius + agent radius + min_surface_gap + margin + tracking_tolerance
//         + detour_margin * Traits::detour_factor
// An obstacle blocks if the segment from the guided point to the aim comes within rho of its
// centre. An obstacle with a compound proxy (and no spin) blocks only if the segment also
// comes that close to one of its spheres, each taken with its own radius in place of the
// bounding one: a line through a gap between its spheres is not blocked, and such an
// obstacle is not routed round at all. Once its spheres do block, it is routed round as its
// bounding sphere. Once latched it keeps blocking until the
// segment clears rho + detour_release. For the nearest blocking obstacle:
//   * the plane normal is taken from memory if this obstacle is latched, else it is
//     unit(c x s) with s the first non-degenerate of: the part of (aim - point) perpendicular
//     to c; the agent's offset from its group centroid; its lateral axis;
//     hashed_perpendicular(c, seed, agent id, obstacle id, channel::detour_side). It is then
//     latched (memory.detour_obstacle, memory.detour_normal).
//   * if the direction of `preferred` relative to the obstacle lies inside the tangent cone
//     (unit(preferred) . unit(c) > cos), it is replaced by tangent_direction; otherwise it is
//     left alone. Inside rho the outward part of the escape direction grows with the depth,
//     unit(n - k * unit(c)) with k from 0 at the surface to tangent_direction's 0.5 once the
//     detour margin is used up, so the preference has no step where an agent grazes rho.
// The turned direction is tested against the other obstacles in the same way, at most
// Routing::max_detour_passes in all. Still blocked after that, or the tangent point lies
// outside the corridor of `corridor` (route.h), sets `blocked`.
//
// AN AIM BESIDE AN OBSTACLE. An aim inside rho of a considered obstacle (of one of its
// spheres, for a compound proxy) sets `goal_inside` and names it in `goal_obstacle`. That
// alone is not a fault: a berth 3 m from a hull is inside rho and can be held.
// `goal_too_close` is set as well when the aim is nearer to that obstacle than
//   obstacle radius + agent radius + min_surface_gap + margin + tracking_tolerance
//   + `hold_allowance`
// which is what an agent holding on the aim has to keep (arrival.h; pass 0 for an aim that
// is not a berth). Only then can the aim not be reached at all: the preference is left
// alone, the agent flies straight at the aim and the selection keeps it clear. The same
// goes for an aim inside rho of a compound obstacle.
// An aim that can be held and is nearer to a one-sphere obstacle than rho + detour_release
// is routed to with other radii for that obstacle: the agent is led round at the aim's own
// distance d from the centre (at rho, if d is more), and the obstacle blocks only while
// the straight line to where the agent is heading comes within d - detour_release of the
// centre, or within the parked distance above if that is more (a further detour_release
// less before it is latched). From where the line is clear the agent flies straight in.
// With nothing blocking, the latch is cleared.
// With nothing blocking, the latch is cleared.
DetourResult apply_detour(const World& world, std::uint32_t agent, Vec3 aim, Vec3 preferred,
                          double cruise, const Traits& traits, const RouteAim* corridor,
                          double hold_allowance, AgentMemory& memory);

}  // namespace flightweave::detail
