// Module "route": the aim point along a host-supplied route and the corridor of its runs.
#include "route.h"

#include <cmath>

namespace flightweave::detail {

namespace {

RouteAim target_aim(const AgentView& agent) {
    RouteAim aim;
    aim.position = agent.target.position;
    aim.velocity = agent.target.velocity;
    aim.acceleration = agent.target.acceleration;
    aim.final_leg = true;
    return aim;
}

// The aim for waypoint `to` of the route; `from` is the previous waypoint or null on the first
// run. `along` receives the unit direction of the run (zero if it has none) and `origin` the
// point the run is measured from.
//
// AgentMemory has no field for where the leg began, so the first run cannot start "at the
// agent's position when the leg began". It starts instead where the frame origin would be
// were this agent on its station now: point - R * offset. A member flying for its aim then
// flies parallel to that line, so the direction does not drift as it goes, all members of a
// formation get parallel runs, and the offset across the run does not collapse on the way in.
RouteAim waypoint_aim(const Group& group, const Waypoint& to, const Waypoint* from,
                      const AgentView& agent, Vec3& along, Vec3& origin) {
    const Vec3 offset = rotate(group.frame.orientation, agent.target.offset);
    origin = from != nullptr ? from->position : agent.point - offset;
    along = normalized(to.position - origin);
    if (along == Vec3{}) {
        along = normalized(to.position - agent.point);  // coincident waypoints
    }
    // Members fly the route side by side: the part of the slot offset across the run, kept
    // well inside the corridor.
    Vec3 across = along == Vec3{} ? Vec3{} : offset - along * dot(offset, along);
    if (is_finite(to.corridor_radius)) {
        const double limit = 0.8 * to.corridor_radius;
        const double size = length(across);
        if (size > limit) {
            across = across * (limit / size);
        }
    }
    RouteAim aim;
    aim.position = to.position + across;
    aim.final_leg = false;
    aim.speed_cap = to.speed_cap;
    aim.has_corridor = is_finite(to.corridor_radius);
    // The corridor axis of the first run is drawn from the agent itself: a line that moves
    // with the agent cannot hold it in, so the corridor does not bind before waypoint 0.
    aim.corridor_from = from != nullptr ? from->position : agent.point;
    aim.corridor_to = to.position;
    aim.corridor_radius = to.corridor_radius;
    return aim;
}

// Vector from the nearest point of the corridor axis (a segment) to `point`.
Vec3 from_axis(const RouteAim& aim, Vec3 point) {
    const Vec3 axis = aim.corridor_to - aim.corridor_from;
    const Vec3 rel = point - aim.corridor_from;
    const double axis2 = length_squared(axis);
    double t = axis2 > 0.0 ? dot(rel, axis) / axis2 : 0.0;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    return rel - axis * t;
}

}  // namespace

RouteAim route_aim(const Group& group, std::span<const Waypoint> waypoints,
                   const AgentView& agent, AgentMemory& memory) {
    const std::size_t first = group.first_waypoint;
    const std::size_t count =
            first <= waypoints.size() && group.waypoint_count <= waypoints.size() - first
                    ? group.waypoint_count
                    : 0;  // validated upstream; an impossible range is "no route"
    if (memory.waypoint_index >= count) {
        return target_aim(agent);
    }
    Vec3 along{};
    Vec3 origin{};
    const auto make = [&](std::size_t k) {
        return waypoint_aim(group, waypoints[first + k],
                            k > 0 ? &waypoints[first + k - 1] : nullptr, agent, along, origin);
    };
    std::size_t index = memory.waypoint_index;
    RouteAim aim = make(index);

    double reach = agent.spacing > 0.0 ? agent.spacing : group.style.spacing;
    if (aim.corridor_radius < reach) {
        reach = aim.corridor_radius;
    }
    const double reach2 = reach * reach;
    const Vec3 past = agent.point - aim.position;
    // Reached: through the plane across the run at the aim, or near the aim. On the first run
    // also when the member's own frame origin (see waypoint_aim) is that near the waypoint: a
    // member whose station trails the frame turns with it instead of flying on to the plane.
    const bool crossed = !(along == Vec3{}) && dot(past, along) >= 0.0;
    const bool frame_there =
            index == 0 && length_squared(waypoints[first].position - origin) <= reach2;
    if (crossed || frame_there || length_squared(past) <= reach2) {
        ++index;
        memory.waypoint_index = static_cast<std::uint32_t>(index);
        // Progress is measured against the aim of the run in progress (route_peek,
        // progress.h): a waypoint reached is progress, and the measure starts afresh against
        // the next aim.
        memory.best_remaining = infinity;
        if (index >= count) {
            return target_aim(agent);
        }
        aim = make(index);
    }
    return aim;
}

RouteAim route_peek(const World& world, const AgentView& agent, const AgentMemory& memory) {
    if (agent.group == npos || agent.group >= world.groups.size() || world.snapshot == nullptr) {
        return target_aim(agent);
    }
    const GroupView& view = world.groups[agent.group];
    if (view.in == nullptr || view.in->waypoint_count == 0) {
        return target_aim(agent);
    }
    const Group& group = *view.in;
    const std::span<const Waypoint> waypoints = world.snapshot->waypoints;
    const std::size_t first = group.first_waypoint;
    const std::size_t count =
            first <= waypoints.size() && group.waypoint_count <= waypoints.size() - first
                    ? group.waypoint_count
                    : 0;
    if (memory.waypoint_index >= count) {
        return target_aim(agent);
    }
    // The frame orientation in force is the anchor's for an anchored frame; only the view
    // has it.
    Group resolved = group;
    resolved.frame.orientation = view.orientation;
    Vec3 along{};
    Vec3 origin{};
    const std::size_t k = memory.waypoint_index;
    return waypoint_aim(resolved, waypoints[first + k],
                        k > 0 ? &waypoints[first + k - 1] : nullptr, agent, along, origin);
}

Vec3 corridor_limit(const RouteAim& aim, Vec3 point, Vec3 velocity, double response_time,
                    bool& limited) {
    limited = false;
    if (!aim.has_corridor || !is_finite(aim.corridor_radius)) {
        return velocity;
    }
    const Vec3 off = from_axis(aim, point);
    const double distance = length(off);
    const double soft = 0.9 * aim.corridor_radius;
    if (!(distance > soft) || !(distance > 0.0)) {
        return velocity;
    }
    limited = true;
    const Vec3 outward = off * (1.0 / distance);
    const double leaving = dot(velocity, outward);
    Vec3 result = leaving > 0.0 ? velocity - outward * leaving : velocity;
    // Come back in with the time constant of the style, never faster than the request itself.
    const double speed = length(velocity);
    double inward = response_time > 0.0 ? (distance - soft) / response_time : speed;
    if (inward > speed) {
        inward = speed;
    }
    return result - outward * inward;
}

bool outside_corridor(const RouteAim& aim, Vec3 point) {
    if (!aim.has_corridor || !is_finite(aim.corridor_radius)) {
        return false;
    }
    return length_squared(from_axis(aim, point)) > aim.corridor_radius * aim.corridor_radius;
}

}  // namespace flightweave::detail
