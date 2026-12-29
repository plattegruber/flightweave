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
// point has crossed the plane through the aim perpendicular to the run toward it, or is
// within min(corridor_radius, spacing) of the aim. The run to waypoint k starts at waypoint
// k - 1. AgentMemory does not record where a leg began, so the run to waypoint 0 starts where
// the frame origin would be if the agent were on its station now (point - R * target.offset):
// a member heading for its aim flies parallel to that line, members get parallel first runs,
// and waypoint 0 also counts as reached when that origin is within the same distance of it.
// The corridor of the first run is drawn from the agent's own point and so cannot bind.
// `group.frame.orientation` must be the orientation in force (the anchor's for an anchored
// frame); `waypoints` is Snapshot::waypoints, indexed through Group::first_waypoint.
RouteAim route_aim(const Group& group, std::span<const Waypoint> waypoints,
                   const AgentView& agent, AgentMemory& memory);

// The aim agent `agent` is being flown at, read without advancing its route: route_aim for
// memory.waypoint_index as it stands (the waypoint of the run in progress, shifted by the
// slot offset as there), or the target when the agent has no group, the group has no route
// or every waypoint is passed. The stall ladder measures progress against it (progress.h).
RouteAim route_peek(const World& world, const AgentView& agent, const AgentMemory& memory);

// Keeps a preferred velocity inside the corridor: if the guided point is further than 0.9 of
// the radius from the corridor axis, the outward part of `velocity` is removed and an inward
// speed of (excess / response_time) added, no larger than |velocity|. Unchanged otherwise.
Vec3 corridor_limit(const RouteAim& aim, Vec3 point, Vec3 velocity, double response_time,
                    bool& limited);

// True if `point` lies outside the corridor of `aim` by more than its radius.
bool outside_corridor(const RouteAim& aim, Vec3 point);

}  // namespace flightweave::detail
