// Internal. Host-supplied routes: waypoints in order, each run inside a corridor.
// The route says where to aim next. It is not a path planner; when the route cannot be
// flown the group reports that it needs a new one.
#pragma once

#include <span>

#include "flightweave/snapshot.h"
#include "model.h"

namespace flightweave::detail {

struct RouteAim {
    Vec3 position{};              // m, where the guided point should head now
    Vec3 velocity{};              // m/s, of that point (zero at a waypoint)
    Vec3 acceleration{};          // m/s^2
    bool final_leg = true;        // aiming at the target itself: use the arrival curve
    double speed_cap = infinity;  // m/s, Waypoint::speed_cap of the run in progress
    // The corridor of the run in progress, if any: from `corridor_from` to `corridor_to`.
    bool has_corridor = false;
    Vec3 corridor_from{};
    Vec3 corridor_to{};
    double corridor_radius = infinity;
};

// The aim of one agent. With no route, or with every waypoint passed, it is the target.
// Otherwise it is waypoint[memory.waypoint_index] shifted sideways by the agent's slot offset
// (R * target.offset, the part perpendicular to the run, shortened to at most 0.8 of the
// corridor radius) so that members fly the route side by side.
//
// memory.waypoint_index advances, by at most one per call and never back, when the guided
// point has crossed the plane through the waypoint perpendicular to the run toward it, or is
// within min(corridor_radius, spacing) of the aim. The run to waypoint k starts at waypoint
// k - 1, or for k = 0 at the agent's position when the leg began (the first call).
RouteAim route_aim(const Group& group, std::span<const Waypoint> waypoints,
                   const AgentView& agent, AgentMemory& memory);

// Keeps a preferred velocity inside the corridor: if the guided point is further than 0.9 of
// the radius from the corridor axis, the outward part of `velocity` is removed and an inward
// speed of (excess / response_time) added, no larger than |velocity|. Unchanged otherwise.
Vec3 corridor_limit(const RouteAim& aim, Vec3 point, Vec3 velocity, double response_time,
                    bool& limited);

// True if `point` lies outside the corridor of `aim` by more than its radius.
bool outside_corridor(const RouteAim& aim, Vec3 point);

}  // namespace flightweave::detail
