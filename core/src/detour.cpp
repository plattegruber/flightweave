// Module "detour": tangent-cone turn of the preferred velocity round obstacles, with the
// detour plane latched per pass.
#include "detour.h"

#include <cmath>

#include "hashing.h"

namespace flightweave::detail {

namespace {

// Unit vector along the part of `v` perpendicular to the unit vector `axis`; zero when that
// part is shorter than 1e-6 of |v| (parallel, or no direction at all).
Vec3 across_unit(Vec3 axis, Vec3 v) {
    const Vec3 part = v - axis * dot(axis, v);
    const double part2 = length_squared(part);
    if (!(part2 > 1e-12 * length_squared(v))) {
        return {};
    }
    return normalized(part);
}

// Some unit vector perpendicular to the unit vector `axis`, by arithmetic alone: the cross
// product with the coordinate axis `axis` is least aligned with. It is the last resort when
// every documented source of a side (geometry, group, lateral axis, hash) has no direction,
// which a working hashed_perpendicular never allows; it exists so that a detour normal is
// always a unit vector.
Vec3 last_resort_normal(Vec3 axis) {
    const double ax = axis.x < 0.0 ? -axis.x : axis.x;
    const double ay = axis.y < 0.0 ? -axis.y : axis.y;
    const double az = axis.z < 0.0 ? -axis.z : axis.z;
    Vec3 pick{1.0, 0.0, 0.0};
    if (ay < ax && ay <= az) {
        pick = {0.0, 1.0, 0.0};
    } else if (az < ax && az < ay) {
        pick = {0.0, 0.0, 1.0};
    }
    return normalized(cross(axis, pick));
}

double detour_radius(const World& world, const AgentView& agent, const ContactView& contact,
                     const Traits& traits) {
    const Config& config = *world.config;
    return contact.radius + agent.radius + config.safety.min_surface_gap + contact.margin +
           config.safety.tracking_tolerance + config.routing.detour_margin * traits.detour_factor;
}

// The side to pass on, a unit vector perpendicular to `toward` (unit, agent to obstacle
// centre): the first source that has a direction. `ahead` is where the agent is heading
// (aim - point); `reach` is |centre - point|.
Vec3 choose_side(const World& world, const AgentView& agent, const AgentMemory& memory,
                 const ContactView& contact, Vec3 toward, double reach, Vec3 ahead) {
    // 1. The side the agent's own line to the aim passes the centre on. In the plane of the
    //    two, the line passes the centre on the side of the part of `ahead` across `toward`.
    if (length_squared(ahead) > 1e-12 * reach * reach) {
        const Vec3 side = across_unit(toward, ahead);
        if (!(side == Vec3{})) {
            return side;
        }
    }
    // 2. Dead ahead: away from the group centroid, so that a school opens round the obstacle.
    if (agent.group != npos && world.groups[agent.group].members > 1) {
        const Vec3 out = agent.position - world.groups[agent.group].centroid;
        if (length_squared(out) > 1e-12 * reach * reach) {
            const Vec3 side = across_unit(toward, out);
            if (!(side == Vec3{})) {
                return side;
            }
        }
    }
    // 3. Its own persistent lateral axis.
    {
        const Vec3 side = across_unit(toward, memory.lateral_axis);
        if (!(side == Vec3{})) {
            return side;
        }
    }
    // 4. A direction hashed from (seed, agent, obstacle): the same on every tick.
    {
        const Id agent_id = agent.in != nullptr ? agent.in->id : no_id;
        const Id contact_id = contact.in != nullptr ? contact.in->id : no_id;
        const Vec3 side = across_unit(
                toward, hashed_perpendicular(toward, world.seed, agent_id, contact_id,
                                             channel::detour_side));
        if (!(side == Vec3{})) {
            return side;
        }
    }
    return last_resort_normal(toward);
}

// Whether `point`, or with `to` the segment from `point` to it, comes within `pad` of the
// surface of the contact: of its bounding sphere and, for a compound proxy (ContactView's
// sphere range; none for a body that spins), of at least one of its spheres. The spheres lie
// inside the bounding sphere, so the first test alone decides for every plain obstacle.
bool reaches_body(const World& world, const ContactView& contact, Vec3 point, const Vec3* to,
                  double pad) {
    const auto reaches = [&](Vec3 center, double radius) {
        if (to != nullptr) {
            return segment_blocked(point, *to, center, radius + pad);
        }
        const double reach = radius + pad;
        return length_squared(point - center) < reach * reach;
    };
    if (!reaches(contact.position, contact.radius)) {
        return false;
    }
    const std::size_t first = contact.first_sphere;
    const std::size_t count = contact.sphere_count;
    if (count == 0 || contact.in == nullptr || first > world.proxy_spheres.size() ||
        count > world.proxy_spheres.size() - first) {
        return true;
    }
    for (const ProxySphere& sphere : world.proxy_spheres.subspan(first, count)) {
        if (reaches(contact.position + rotate(contact.in->orientation, sphere.center),
                    sphere.radius)) {
            return true;
        }
    }
    return false;
}

struct Blocker {
    std::uint32_t index = npos;
    double distance2 = 0.0;
    double radius = 0.0;  // the radius it is routed round at (routed_radii)
};

// Whether the contact is tested sphere by sphere (reaches_body) and not as one sphere.
bool is_compound(const World& world, const ContactView& contact) {
    const std::size_t first = contact.first_sphere;
    const std::size_t count = contact.sphere_count;
    return count != 0 && contact.in != nullptr && first <= world.proxy_spheres.size() &&
           count <= world.proxy_spheres.size() - first;
}

// What an agent holding on the aim has to keep from the contact's surface: the required
// separation, without the detour margin, plus the allowance of a hold about its slot.
double parked_pad(const World& world, const AgentView& agent, const ContactView& contact,
                  double hold_allowance) {
    const Safety& safety = world.config->safety;
    return agent.radius + safety.min_surface_gap + contact.margin + safety.tracking_tolerance +
           hold_allowance;
}

// The radii of `contact` for an agent bound for `aim`.
//   route  the radius it is routed round at;
//   inner  the radius the straight line to where it is heading must stay outside, or the
//          obstacle is routed round;
//   outer  the same once the obstacle is latched (hysteresis).
// Ordinarily rho, rho and rho + detour_release. Not when the aim lies beside the obstacle:
// nearer than rho + detour_release, but where it can be held. Inside rho nothing could be
// routed to it; just outside, an agent that comes round at rho, a few centimetres wide of
// it as it always is, has the aim on its inside, is turned along the tangent again and
// flies past (a berth 0.05 m outside rho was never reached). So the agent is led round at
// rho or at the aim's own distance, whichever is less (a hair inside that distance, so that
// the aim is not in its own keep-out), until the straight line to the aim stays clear of
// the sphere detour_release inside the aim, or of what an agent parked on the aim keeps
// (parked_pad) if that is more; from there it flies straight in. Only for an obstacle that
// is one sphere; a compound one keeps rho.
struct Radii {
    double route = 0.0;
    double inner = 0.0;
    double outer = 0.0;
};
Radii routed_radii(const World& world, const AgentView& agent, const ContactView& contact,
                   const Traits& traits, Vec3 aim, double hold_allowance) {
    const double rho = detour_radius(world, agent, contact, traits);
    const double release = world.config->routing.detour_release;
    Radii radii{rho, rho, rho + release};
    if (is_compound(world, contact)) {
        return radii;
    }
    const double distance = length(aim - contact.position);
    const double parked = contact.radius + parked_pad(world, agent, contact, hold_allowance);
    if (!(distance < rho + release) || distance < parked) {
        return radii;
    }
    const double near = distance * (1.0 - 1e-9);
    radii.route = near < rho ? near : rho;
    radii.outer = distance - release;
    if (radii.outer < parked) {
        radii.outer = parked;
    }
    if (radii.outer > radii.route) {
        radii.outer = radii.route;
    }
    radii.inner = radii.outer - release;
    return radii;
}

// The nearest obstacle that blocks the segment from the guided point to `end`, among those
// that can be routed round. `skip` is left out. The latched obstacle blocks out to its
// release radius when `hysteresis` is set. Each obstacle blocks at its routed_radii for
// `aim`, the point the agent is bound for (`end` on the first pass). `goal` reports (first
// pass only, `end` == `aim`) an obstacle whose detour radius contains the aim, whether one
// is nearer to it than an agent parked there has to keep, and whether one contains it and
// cannot be routed round at a smaller radius.
struct GoalCheck {
    std::uint32_t inside = npos;    // the first obstacle whose detour radius contains `end`
    std::uint32_t too_close = npos; // the first that `end` cannot be held beside
    std::uint32_t unrouted = npos;  // the first that contains `end` at the radius it has
};
Blocker nearest_blocker(const World& world, const AgentView& agent, const Traits& traits,
                        Vec3 end, Vec3 aim, double hold_allowance, double range,
                        std::uint32_t skip, Id latched, bool hysteresis, GoalCheck* goal) {
    const Routing& routing = world.config->routing;
    const Vec3 rest = preference_rest_velocity(agent);
    const double tolerance2 = routing.static_speed_tolerance * routing.static_speed_tolerance;
    Blocker best;
    for (std::uint32_t k = 0; k < world.contacts.size(); ++k) {  // ascending id
        const ContactView& contact = world.contacts[k];
        if (!contact.obstacle || length_squared(contact.velocity - rest) > tolerance2) {
            continue;
        }
        const bool is_latched =
                latched != no_id && contact.in != nullptr && contact.in->id == latched;
        const double distance2 = length_squared(contact.position - agent.point);
        // An obstacle already being routed round stays in play whatever the look-ahead says.
        if (!is_latched && !(distance2 < range * range)) {
            continue;
        }
        if (goal != nullptr) {
            // Against rho: what the agent would keep from the obstacle's surface were the
            // aim somewhere else.
            const double rho_pad = detour_radius(world, agent, contact, traits) - contact.radius;
            if (reaches_body(world, contact, end, nullptr, rho_pad)) {
                if (goal->inside == npos) {
                    goal->inside = k;
                }
                if (goal->too_close == npos &&
                    reaches_body(world, contact, end, nullptr,
                                 parked_pad(world, agent, contact, hold_allowance))) {
                    goal->too_close = k;
                }
            }
        }
        // What the straight line keeps from the obstacle's surface on the way to this aim.
        const Radii radii = routed_radii(world, agent, contact, traits, aim, hold_allowance);
        if (goal != nullptr && goal->unrouted == npos &&
            reaches_body(world, contact, end, nullptr, radii.inner - contact.radius)) {
            goal->unrouted = k;
        }
        if (k == skip) {
            continue;
        }
        const double blocking = is_latched && hysteresis ? radii.outer : radii.inner;
        if (!reaches_body(world, contact, agent.point, &end, blocking - contact.radius)) {
            continue;
        }
        if (best.index == npos || distance2 < best.distance2) {  // ties: lower id stays
            best.index = k;
            best.distance2 = distance2;
            best.radius = radii.route;
        }
    }
    return best;
}

}  // namespace

bool segment_blocked(Vec3 from, Vec3 to, Vec3 center, double radius) {
    const Vec3 run = to - from;
    const Vec3 rel = center - from;
    const double run2 = length_squared(run);
    double t = run2 > 0.0 ? dot(rel, run) / run2 : 0.0;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    return length_squared(rel - run * t) < radius * radius;
}

Vec3 tangent_direction(Vec3 to_center, double radius, Vec3 plane_normal) {
    const double reach = length(to_center);
    if (!(reach > 0.0)) {
        // At the centre there is neither a cone nor an outward direction.
        return normalized(plane_normal);
    }
    const Vec3 toward = to_center * (1.0 / reach);
    // n = unit(m x c). With m = unit(c x s) for a side s across c, m x c = |c|^2 s / |c x s|:
    // n is the side itself, re-derived each tick from the fixed plane, so it follows the agent
    // round the obstacle instead of pointing one way in space.
    Vec3 side = normalized(cross(plane_normal, toward));
    if (side == Vec3{}) {
        side = last_resort_normal(toward);  // on the plane's own axis: no side is defined
    }
    if (!(reach > radius)) {
        return normalized(side - toward * 0.5);  // along the surface and outward
    }
    // The tangent line from an outside point makes the angle theta with the line to the
    // centre, sin(theta) = radius / |c|. No trigonometry is needed: only sin and cos appear.
    const double sine = radius / reach;
    const double cosine = std::sqrt(1.0 - sine * sine);
    return normalized(toward * cosine + side * sine);
}

DetourResult apply_detour(const World& world, std::uint32_t agent, Vec3 aim, Vec3 preferred,
                          double cruise, const Traits& traits, const RouteAim* corridor,
                          double hold_allowance, AgentMemory& memory) {
    DetourResult result;
    result.velocity = preferred;
    const AgentView& self = world.agents[agent];
    const Routing& routing = world.config->routing;
    const Vec3 rest = preference_rest_velocity(self);
    const double range = routing.lookahead_time * (cruise > 0.0 ? cruise : 0.0);

    // --- The obstacle in force: the nearest one across the straight line to the aim.
    const double allowance = hold_allowance > 0.0 ? hold_allowance : 0.0;
    GoalCheck goal;
    const Blocker first = nearest_blocker(world, self, traits, aim, aim, allowance, range, npos,
                                          memory.detour_obstacle, true, &goal);
    if (goal.inside != npos) {
        // An aim inside a detour radius. Whether it can be held is one question, whether
        // the agent can be led to it another.
        result.goal_inside = true;
        result.goal_too_close = goal.too_close != npos;
        result.goal_obstacle = result.goal_too_close ? goal.too_close : goal.inside;
    }
    if (goal.unrouted != npos) {
        // Nothing is routed round an obstacle whose keep-out contains the aim: one the aim
        // cannot be held beside, or a compound one (routed_radii). The preference and the
        // latch are left as they are; the selection keeps the agent clear of the obstacle.
        result.obstacle = result.goal_obstacle;
        return result;
    }
    if (first.index == npos) {
        memory.detour_obstacle = no_id;
        memory.detour_normal = {};
        return result;
    }
    result.active = true;
    result.obstacle = first.index;

    // Direction of travel in the frame the obstacles rest in. The detour only turns it.
    const Vec3 relative = preferred - rest;
    const double speed = length(relative);
    Vec3 heading = speed > 0.0 ? relative * (1.0 / speed) : Vec3{};
    bool turned = false;

    const std::uint32_t passes = routing.max_detour_passes;
    Blocker current = first;
    Vec3 end = aim;
    for (std::uint32_t pass = 0; pass < passes && current.index != npos; ++pass) {
        const ContactView& contact = world.contacts[current.index];
        const Id contact_id = contact.in != nullptr ? contact.in->id : no_id;
        const double rho = current.radius;
        const Vec3 to_center = contact.position - self.point;
        const double reach = std::sqrt(current.distance2);
        const Vec3 toward = reach > 0.0 ? to_center * (1.0 / reach) : Vec3{};

        // --- The plane of this pass. Only the obstacle in force is latched: its normal is
        // chosen once and kept until the line to the aim is clear again, so the side cannot
        // change half way round. An obstacle met along the turned direction takes its side
        // from that direction, which is as stable as the latch it derives from.
        Vec3 normal{};
        const bool latched = pass == 0 && contact_id != no_id &&
                             memory.detour_obstacle == contact_id;
        if (latched) {
            // Usable only while it still defines a side: unit length, and not along the line
            // to the centre (|m x c^| is the sine of the angle between them).
            const double size2 = length_squared(memory.detour_normal);
            if (size2 > 0.25 && size2 < 4.0 &&
                length_squared(cross(memory.detour_normal, toward)) > 1e-12 * size2) {
                normal = memory.detour_normal;
            }
        }
        if (normal == Vec3{} && reach > 0.0) {
            const Vec3 side =
                    choose_side(world, self, memory, contact, toward, reach, end - self.point);
            normal = normalized(cross(toward, side));
        }
        if (pass == 0) {
            memory.detour_obstacle = contact_id;
            memory.detour_normal = normal;
        }
        if (!(speed > 0.0)) {
            break;  // no direction to turn; the latch is kept up to date all the same
        }

        // --- Turn out of the cone. Outside the sphere the cone is {d : d . c^ > cos(theta)}.
        // At the surface it has opened to the half space d . c^ > 0 and the tangent is the
        // side vector n itself. An agent that coasts along a tangent arrives at the surface
        // to within its tracking and is as often a few centimetres inside as outside, so the
        // escape direction must start there too: n - k c^ with k growing from 0 at the surface
        // to the full 0.5 of tangent_direction once the whole detour margin has been used up
        // (the required separation is reached). No step in the preference at the surface.
        const bool outside = reach > rho;
        Vec3 tangent = tangent_direction(to_center, rho, normal);
        double edge = 0.0;
        if (outside) {
            const double sine = rho / reach;
            edge = std::sqrt(1.0 - sine * sine);
        } else {
            // The room between the radius routed at and the required separation: the
            // detour margin, or what is left of it round an obstacle the aim lies beside.
            const double margin = rho - (detour_radius(world, self, contact, traits) -
                                         routing.detour_margin * traits.detour_factor);
            const double depth = rho - reach;
            if (depth < margin) {
                const Vec3 side = normalized(cross(normal, toward));
                if (!(side == Vec3{})) {
                    tangent = normalized(side - toward * (0.5 * depth / margin));
                }
            }
            edge = dot(tangent, toward);
        }
        if (dot(heading, toward) > edge) {
            heading = tangent;
            turned = true;
            // The tangent point, where this pass ends. Outside the corridor means the route
            // itself is in the way of the detour.
            if (outside && corridor != nullptr &&
                outside_corridor(*corridor,
                                 self.point + tangent * std::sqrt(reach * reach - rho * rho))) {
                result.blocked = true;
            }
        }

        // --- What the direction now flown runs into next, out to where this pass ends. The
        // obstacle just handled touches that line by construction and is left out.
        const double run = outside ? std::sqrt(reach * reach - rho * rho) : rho;
        end = self.point + heading * run;
        const std::uint32_t handled = current.index;
        current = nearest_blocker(world, self, traits, end, aim, allowance, range, handled, no_id,
                                  false, nullptr);
    }
    if (speed > 0.0 && current.index != npos) {
        // Out of passes with something still across the way: a cluster this detour cannot
        // thread. The group needs a new route.
        result.blocked = true;
        result.obstacle = current.index;
    }
    if (turned) {
        result.velocity = rest + heading * speed;
    }
    return result;
}

}  // namespace flightweave::detail
