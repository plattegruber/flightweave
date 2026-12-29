// Module "route": the aim point along a host-supplied route and the corridor of its runs.
#include "route.h"

#include <cmath>

#include "arrival.h"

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

// How near its aim an agent must be for the waypoint to count as reached.
double reach_of(const Group& group, const AgentView& agent, const RouteAim& aim) {
    double reach = agent.spacing > 0.0 ? agent.spacing : group.style.spacing;
    if (aim.corridor_radius < reach) {
        reach = aim.corridor_radius;
    }
    return reach;
}

// Fills in the turn at the end of the run to waypoint `to`: `next` is the waypoint after it,
// or null when the final leg follows.
void add_turn(RouteAim& aim, const Group& group, const Waypoint& to, const Waypoint* next,
              const AgentView& agent, Vec3 run) {
    aim.reach = reach_of(group, agent, aim);
    if (next == nullptr || !is_finite(next->corridor_radius)) {
        return;
    }
    Vec3 along{};
    Vec3 origin{};
    const RouteAim after = waypoint_aim(group, *next, &to, agent, along, origin);
    if (along == Vec3{}) {
        return;
    }
    aim.has_turn = true;
    aim.turn_along = along;
    aim.turn_radius = next->corridor_radius;
    aim.turn_across = length(after.position - next->position);
    // A waypoint counts as reached `reach` short of it, and an agent that turns there is
    // reach * sin(turn) beside the axis of the next run, on top of its own lane's distance
    // from that axis. It turns no earlier than where the two together are still inside the
    // next corridor (0.9 of its radius, where corridor_limit begins).
    const double cosine = dot(run, along);
    const double sine2 = 1.0 - cosine * cosine;
    const double soft = 0.9 * aim.turn_radius;
    const double room2 = soft * soft - aim.turn_across * aim.turn_across;
    if (sine2 > 1e-12) {
        const double limit = room2 > 0.0 ? std::sqrt(room2 / sine2) : 0.0;
        if (limit < aim.reach) {
            aim.reach = limit;
        }
    }
}

// The speed cap of the run to waypoint `index - 1`, for an agent that already aims at
// waypoint `index` (at its target, with index == count) and has not passed that waypoint yet;
// infinity otherwise.
//
// The aim moves on up to `reach` short of a waypoint, and on the first run when the member's
// frame origin is that near, which for a member whose station trails the frame is a slot
// offset earlier still. Waypoint::speed_cap is a cap "on the run to this waypoint", and that
// run does not end where the member starts to turn: the cap went with the aim, and members
// on a run capped at 5 m/s came through its waypoint at 10 m/s.
//
// Where the run ends: at the plane through the waypoint that halves the turn there, whose
// normal is the sum of the unit directions of the run to the waypoint and of the run that
// follows it (to the next waypoint, or to the member's target after the last). On a straight
// route that is the plane across the run. At a turn it is where a lane beside the first run
// meets the same lane beside the second, so members on the inside of the turn are through
// it a little before the waypoint and those on the outside a little after, each where its
// own lane turns. Where the route doubles back exactly there is no such plane, and the cap
// ends with the aim as before.
//
// The run to the FIRST waypoint has no direction that could be used for this: it starts
// "where the frame origin would be were this agent on its station now" (waypoint_aim), and
// the direction from there to the waypoint swings round as that point comes up to the
// waypoint and reverses when it is through, which for a trailing member is before the
// member itself is. The plane across the run that FOLLOWS is used alone: exact on a
// straight route; at a turn at the first waypoint a member that is already beyond that
// plane when its aim moves on (one on the inside of the turn) loses the cap there.
double cap_carried(std::span<const Waypoint> waypoints, std::size_t first, std::size_t count,
                   std::size_t index, const AgentView& agent) {
    if (index == 0 || index > count) {
        return infinity;
    }
    const Waypoint& last = waypoints[first + index - 1];
    if (!is_finite(last.speed_cap)) {
        return infinity;
    }
    const Vec3 onward = normalized(
            (index < count ? waypoints[first + index].position : agent.target.position) -
            last.position);
    if (onward == Vec3{}) {
        return infinity;
    }
    Vec3 normal = onward;
    if (index > 1) {
        const Vec3 came = normalized(last.position - waypoints[first + index - 2].position);
        normal = came + onward;  // `came` zero (coincident waypoints): the next run alone
        if (!(length_squared(normal) > 1e-12)) {
            return infinity;
        }
    }
    return dot(agent.point - last.position, normal) < 0.0 ? last.speed_cap : infinity;
}

// `aim` for waypoint `index` (the target, with index == count), with the cap still in force
// from the waypoint before it.
RouteAim with_carried_cap(RouteAim aim, std::span<const Waypoint> waypoints, std::size_t first,
                          std::size_t count, std::size_t index, const AgentView& agent) {
    const double carried = cap_carried(waypoints, first, count, index, agent);
    if (carried < aim.speed_cap) {
        aim.speed_cap = carried;
    }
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
        return with_carried_cap(target_aim(agent), waypoints, first, count, count, agent);
    }
    Vec3 along{};
    Vec3 origin{};
    const auto make = [&](std::size_t k) {
        RouteAim made = waypoint_aim(group, waypoints[first + k],
                                     k > 0 ? &waypoints[first + k - 1] : nullptr, agent, along,
                                     origin);
        add_turn(made, group, waypoints[first + k],
                 k + 1 < count ? &waypoints[first + k + 1] : nullptr, agent, along);
        return made;
    };
    std::size_t index = memory.waypoint_index;
    RouteAim aim = make(index);

    const double reach = aim.reach;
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
        memory.last_remaining = AgentMemory{}.last_remaining;
        if (index >= count) {
            return with_carried_cap(target_aim(agent), waypoints, first, count, count, agent);
        }
        aim = make(index);
    }
    return with_carried_cap(aim, waypoints, first, count, index, agent);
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
    // The frame orientation in force is the anchor's for an anchored frame; only the view
    // has it.
    Group resolved = group;
    resolved.frame.orientation = view.orientation;
    if (memory.waypoint_index >= count) {
        return with_carried_cap(target_aim(agent), waypoints, first, count, count, agent);
    }
    Vec3 along{};
    Vec3 origin{};
    const std::size_t k = memory.waypoint_index;
    RouteAim aim = waypoint_aim(resolved, waypoints[first + k],
                                k > 0 ? &waypoints[first + k - 1] : nullptr, agent, along,
                                origin);
    add_turn(aim, resolved, waypoints[first + k],
             k + 1 < count ? &waypoints[first + k + 1] : nullptr, agent, along);
    return with_carried_cap(aim, waypoints, first, count, k, agent);
}

double turn_speed(const RouteAim& aim, Vec3 heading, double lane, double brake,
                  double response_time) {
    if (!aim.has_turn || !(brake > 0.0)) {
        return infinity;
    }
    double cosine = dot(heading, aim.turn_along);
    cosine = cosine > 1.0 ? 1.0 : (cosine < -1.0 ? -1.0 : cosine);
    const double half_sin2 = 0.5 * (1.0 - cosine);            // sin^2(t / 2)
    const double half_cos = std::sqrt(0.5 * (1.0 + cosine));  // cos(t / 2)
    double room = 0.9 * aim.turn_radius - aim.turn_across - (lane > 0.0 ? lane : 0.0);
    if (room < 0.1 * aim.turn_radius) {
        room = 0.1 * aim.turn_radius;
    }
    const double lag = response_time > 0.0 ? response_time : 0.0;
    if (cosine >= 0.0) {
        const double sine = std::sqrt(1.0 - cosine * cosine);
        if (!(sine > 1e-9)) {
            return infinity;  // straight on
        }
        return arrival_speed(room, brake * half_cos, lag) / sine;
    }
    const double across = 4.0 * half_sin2 * half_cos;
    const double behind = cosine * cosine / std::sqrt(half_sin2);
    return arrival_speed(room, brake / std::sqrt(across * across + behind * behind), lag);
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
