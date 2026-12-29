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
    // m/s, Waypoint::speed_cap of the run in progress, and of the run before it until the
    // agent has passed the waypoint between them (see route_aim).
    double speed_cap = infinity;
    // The corridor of the run in progress, if any: from `corridor_from` to `corridor_to`.
    bool has_corridor = false;
    Vec3 corridor_from{};
    Vec3 corridor_to{};
    double corridor_radius = infinity;
    // The turn at the end of the run in progress, when the run after it has a corridor (the
    // final leg has none): the direction of that run, its corridor radius, how far from its
    // axis this member's lane lies on it, and how near the aim counts as reached.
    bool has_turn = false;
    Vec3 turn_along{};              // unit
    double turn_radius = infinity;  // m
    double turn_across = 0;         // m
    double reach = 0;               // m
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
//
// The speed cap of the run to waypoint k - 1 outlasts the advance to k (to the target, after
// the last): speed_cap is the lower of the two until the guided point is through the plane at
// waypoint k - 1 whose normal is the sum of the unit directions of the run to it and of the
// run from it (to waypoint k, or to the target). For k - 1 == 0, where the run to it has no
// stable direction, the normal is the direction of the run from it alone. With no such plane
// (the runs exactly opposed, or the next aim on the waypoint) nothing is carried.
// `group.frame.orientation` must be the orientation in force (the anchor's for an anchored
// frame); `waypoints` is Snapshot::waypoints, indexed through Group::first_waypoint.
RouteAim route_aim(const Group& group, std::span<const Waypoint> waypoints,
                   const AgentView& agent, AgentMemory& memory);

// The aim agent `agent` is being flown at, read without advancing its route: route_aim for
// memory.waypoint_index as it stands (the waypoint of the run in progress, shifted by the
// slot offset as there), or the target when the agent has no group, the group has no route
// or every waypoint is passed. The stall ladder measures progress against it (progress.h).
RouteAim route_peek(const World& world, const AgentView& agent, const AgentMemory& memory);

// The speed (m/s, relative to the waypoints) at which the turn at the end of the run in
// progress may be entered so that the corridor of the next run is kept; infinity when there
// is no turn (RouteAim::has_turn), or when `heading` (unit, the direction the agent flies to
// its aim) is the direction of the next run.
//
// With t the angle between `heading` and the next run, a body entering the turn at speed v
// and turning as fast as it can (acceleration b along the change of velocity) swings out
// from the next run's axis by v_x^2 / (2 b_x), where
//   t <= 90 degrees:  v_x = v sin t (the speed across the next run), b_x = b cos(t / 2)
//   t >  90 degrees:  v_x = v, b_x = b / sqrt((4 sin^2(t/2) cos(t/2))^2 + (cos^2 t / sin(t/2))^2)
//                     (it also runs on behind the start of the next run, and the corridor is
//                     a tube round a segment)
// and its velocity follows the preference with the lag `response_time`. The room for that is
//   0.9 * turn_radius - turn_across - lane   (at least 0.1 * turn_radius)
// from the member's lane to where corridor_limit starts to push back; `lane` (m) is whatever
// else displaces the lane from the aim. So v_x = arrival_speed(room, b_x, response_time):
// the same curve as an arrival, sqrt(2 b_x room) with plenty of room and room /
// response_time with little.
double turn_speed(const RouteAim& aim, Vec3 heading, double lane, double brake,
                  double response_time);

// Keeps a preferred velocity inside the corridor: if the guided point is further than 0.9 of
// the radius from the corridor axis, the outward part of `velocity` is removed and an inward
// speed of (excess / response_time) added, no larger than |velocity|. Unchanged otherwise.
Vec3 corridor_limit(const RouteAim& aim, Vec3 point, Vec3 velocity, double response_time,
                    bool& limited);

// True if `point` lies outside the corridor of `aim` by more than its radius.
bool outside_corridor(const RouteAim& aim, Vec3 point);

}  // namespace flightweave::detail
