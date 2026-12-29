// Module "berth": the way to a berth round berths that are taken. Specified in berth.h.
#include "berth.h"

#include <array>
#include <cmath>

#include "arrival.h"
#include "detour.h"
#include "progress.h"
#include "select.h"

namespace flightweave::detail {

namespace {

// Taken berths that offer a direction: the nearest to the agent's own berth.
constexpr std::uint32_t berth_neighbours = 6;
// The way straight out to the first outside plane counts this many times over.
constexpr double berth_inside_weight = 5.0;
// The approach direction of the last tick is kept unless another is shorter than this share.
constexpr double berth_kept_share = 0.8;
// Six axes, away from each neighbour, away from them all, away from where the agent is.
constexpr std::uint32_t berth_directions = 6 + berth_neighbours + 2;

struct TakenBerth {
    Vec3 center{};     // m, the berth
    Vec3 lane{};       // m, where its owner is: it flies the lane from here to the berth
    double closing = 0;  // m, a line nearer than this to it is closed
    double ray = 0;      // m, likewise for the ray an approach direction is tested with
    double plane = 0;    // m, the outside plane lies this far beyond it
    double wide = 0;     // m, a short cut to a point further along the route keeps this far
    double body = 0;     // m, both radii: nearer than this to its owner's lane is in its way
    bool held = false;   // its owner holds it now
    // Its owner will be there before this agent is at its own. False: only the owner's
    // lane counts, as traffic; the berth is not in the way.
    bool taken = false;
    bool near = false;   // taken, and counts for the outside planes
    std::uint32_t owner = npos;
};

struct BerthSet {
    std::array<TakenBerth, max_agents> berths{};
    std::uint32_t count = 0;
};

double hold_allowance_at(const World& world, const AgentView& agent) {
    const ArrivalPolicy policy = agent.group != npos && world.groups[agent.group].in != nullptr
                                         ? world.groups[agent.group].in->arrival
                                         : ArrivalPolicy{};
    return hold_allowance(policy, *world.config);
}

// Whether the berth of agent `k` can be in the way of `self` at all (berth.h, TAKEN), and
// if so how far its owner still has to go to it: 0 for one that holds it.
bool berth_owner(const World& world, std::uint32_t self, std::uint32_t k, Vec3 rest,
                 double& to_go) {
    if (k == self) {
        return false;
    }
    const AgentView& other = world.agents[k];
    if (!other.guided || !has_goal(other) || other.give_way.active) {
        return false;
    }
    const double still = world.config->routing.static_speed_tolerance;
    if (length_squared(other.target.rest_velocity - rest) > still * still ||
        length_squared(other.target.velocity - rest) > still * still) {
        return false;
    }
    if (world.memory[k].holding) {
        to_go = 0.0;
        return true;
    }
    if (backing_out(world, world.memory[k])) {
        return false;  // it is making room: its berth is not about to be taken
    }
    if (other.group != npos && world.groups[other.group].in != nullptr &&
        world.groups[other.group].in->waypoint_count > 0) {
        return false;  // on a route: where it is says nothing about when it will be there
    }
    to_go = length(other.point - other.target.position);
    return true;
}

// True if the segment a..b comes within `radius` of `center`. With `leaving`, a centre that
// a is already that near to closes the segment only if it leads toward that centre.
bool berth_closes(Vec3 a, Vec3 b, Vec3 center, double radius, bool leaving) {
    if (leaving && length_squared(a - center) < radius * radius) {
        return dot(b - a, center - a) > 0.0;
    }
    return segment_blocked(a, b, center, radius);
}

// The point of the segment c..d nearest to `p`.
Vec3 berth_nearest_on(Vec3 c, Vec3 d, Vec3 p) {
    const Vec3 run = d - c;
    const double run2 = length_squared(run);
    double t = run2 > 0.0 ? dot(p - c, run) / run2 : 0.0;
    t = t < 0.0 ? 0.0 : (t > 1.0 ? 1.0 : t);
    return c + run * t;
}

// True if the segments a..b and c..d come within `radius` of one another.
bool berth_segments_near(Vec3 a, Vec3 b, Vec3 c, Vec3 d, double radius) {
    const Vec3 u = b - a;
    const Vec3 v = d - c;
    const Vec3 w = a - c;
    const double uu = length_squared(u);
    const double vv = length_squared(v);
    const double uv = dot(u, v);
    const double uw = dot(u, w);
    const double vw = dot(v, w);
    const double det = uu * vv - uv * uv;
    // The nearest points of the two lines, each brought back onto its segment, and then
    // each segment's nearest point to the other's: exact for segments that are not
    // parallel, and for parallel ones the ends decide.
    double s = det > 1e-12 * uu * vv ? (uv * vw - vv * uw) / det : 0.0;
    s = s < 0.0 ? 0.0 : (s > 1.0 ? 1.0 : s);
    const Vec3 on_cd = berth_nearest_on(c, d, a + u * s);
    const Vec3 on_ab = berth_nearest_on(a, b, on_cd);
    const double radius2 = radius * radius;
    if (length_squared(on_ab - berth_nearest_on(c, d, on_ab)) < radius2) {
        return true;
    }
    // The ends, for the parallel and nearly parallel cases.
    return length_squared(a - berth_nearest_on(c, d, a)) < radius2 ||
           length_squared(b - berth_nearest_on(c, d, b)) < radius2 ||
           length_squared(c - berth_nearest_on(a, b, c)) < radius2 ||
           length_squared(d - berth_nearest_on(a, b, d)) < radius2;
}

// True if the segment a..b keeps `radius` from the berth and from the lane its owner still
// has to fly to it. With `leaving`, a lane that a is already that near to closes the segment
// only if it leads toward the lane.
bool berth_clear_of(const TakenBerth& taken, Vec3 a, Vec3 b, double radius, bool leaving,
                    bool lanes) {
    if (taken.taken && berth_closes(a, b, taken.center, radius, leaving)) {
        return false;
    }
    if (!lanes || taken.held) {
        return true;
    }
    if (leaving) {
        const Vec3 nearest = berth_nearest_on(taken.lane, taken.center, a);
        if (length_squared(a - nearest) < taken.body * taken.body) {
            return !(dot(b - a, nearest - a) > 0.0);
        }
    }
    return !berth_segments_near(a, b, taken.lane, taken.center, taken.body);
}

bool berth_segment_clear(const BerthSet& set, Vec3 a, Vec3 b, bool leaving, bool lanes) {
    for (std::uint32_t m = 0; m < set.count; ++m) {
        if (!berth_clear_of(set.berths[m], a, b, set.berths[m].closing, leaving, lanes)) {
            return false;
        }
    }
    return true;
}

// The same against the berths that are held now, and nothing else.
bool berth_segment_free(const BerthSet& set, Vec3 a, Vec3 b) {
    for (std::uint32_t m = 0; m < set.count; ++m) {
        if (set.berths[m].held &&
            !berth_clear_of(set.berths[m], a, b, set.berths[m].closing, true, false)) {
            return false;
        }
    }
    return true;
}

// The same for a short cut: wider than a leg of the route has to be.
bool berth_short_cut_clear(const BerthSet& set, Vec3 a, Vec3 b, bool lanes) {
    for (std::uint32_t m = 0; m < set.count; ++m) {
        if (!berth_clear_of(set.berths[m], a, b, set.berths[m].wide, true, lanes)) {
            return false;
        }
    }
    return true;
}

// The route of `agent` to `berth` from the point `from` (berth.h, THE ROUTE and THE AIM), round
// the berths of `set`. Not active if there is none.
BerthRoute berth_lay_route(const World& world, std::uint32_t agent, const BerthSet& set,
                           Vec3 from, Vec3 berth, std::uint8_t kept) {
    BerthRoute route;
    const AgentView& self = world.agents[agent];
    const double release = world.config->routing.detour_release;

    // --- Directions on offer.
    std::array<Vec3, berth_directions> directions{};
    std::uint32_t direction_count = 0;
    {
        const Quat frame = self.group != npos ? world.groups[self.group].orientation : Quat{};
        for (const Vec3 axis : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 1, 0}, Vec3{0, -1, 0},
                                Vec3{0, 0, 1}, Vec3{0, 0, -1}}) {
            directions[direction_count] = rotate(frame, axis);
            ++direction_count;
        }
        // Away from the nearest taken berths, nearest first (ties: ascending id).
        std::array<std::uint32_t, berth_neighbours> nearest{};
        std::array<double, berth_neighbours> apart2{};
        std::uint32_t found = 0;
        for (std::uint32_t m = 0; m < set.count; ++m) {
            if (!set.berths[m].taken) {
                continue;
            }
            const double d2 = length_squared(set.berths[m].center - berth);
            std::uint32_t at = found;
            while (at > 0 && apart2[at - 1] > d2) {
                --at;
            }
            if (at >= berth_neighbours) {
                continue;
            }
            const std::uint32_t last = found < berth_neighbours ? found : berth_neighbours - 1;
            for (std::uint32_t s = last; s > at; --s) {
                nearest[s] = nearest[s - 1];
                apart2[s] = apart2[s - 1];
            }
            nearest[at] = m;
            apart2[at] = d2;
            if (found < berth_neighbours) {
                ++found;
            }
        }
        Vec3 sum{};
        for (std::uint32_t s = 0; s < found; ++s) {
            const Vec3 away = normalized(berth - set.berths[nearest[s]].center);
            directions[direction_count] = away;
            ++direction_count;
            if (apart2[s] <= 2.25 * apart2[0]) {
                sum = sum + away;
            }
        }
        if (length_squared(sum) > 1e-6) {
            directions[direction_count] = normalized(sum);
            ++direction_count;
        }
        // Away from the taken berths the agent is itself too close to.
        Vec3 out{};
        for (std::uint32_t m = 0; m < set.count; ++m) {
            const Vec3 away = from - set.berths[m].center;
            if (set.berths[m].taken &&
                length_squared(away) < set.berths[m].plane * set.berths[m].plane) {
                out = out + normalized(away);
            }
        }
        if (length_squared(out) > 1e-6) {
            directions[direction_count] = normalized(out);
            ++direction_count;
        }
    }

    // --- Per direction: the outside plane, whether the berth is open along it, and the way
    // straight out to the plane from where the agent is.
    std::array<double, berth_directions> level{};  // the plane is dot(x, d) = level
    std::array<bool, berth_directions> open{};
    std::array<bool, berth_directions> out_clear{};
    std::array<bool, berth_directions> out_open{};  // ... and clear of the owners' lanes too
    std::array<Vec3, berth_directions> out_point{};
    for (std::uint32_t d = 0; d < direction_count; ++d) {
        const Vec3 n = directions[d];
        if (n == Vec3{}) {
            continue;
        }
        double top = -infinity;
        for (std::uint32_t m = 0; m < set.count; ++m) {
            const TakenBerth& taken = set.berths[m];
            if (!taken.near) {
                continue;
            }
            const double height = dot(taken.center, n) + taken.plane;
            if (height > top) {
                top = height;
            }
        }
        if (!(top > -infinity)) {
            continue;  // nothing near: cannot be, the line is closed by something near
        }
        level[d] = top;
        open[d] = top > dot(berth, n);
        if (open[d]) {
            const Vec3 gate = berth + n * (top - dot(berth, n));
            for (std::uint32_t m = 0; m < set.count && open[d]; ++m) {
                open[d] = berth_clear_of(set.berths[m], berth, gate, set.berths[m].ray, false,
                                         false);
            }
        }
        const double lift = top - dot(from, n);
        out_point[d] = lift > 0.0 ? from + n * lift : from;
        // The way out must be clear of the berths that are held. Through berths that are
        // only about to be taken, and among their owners, it is a way out still, and counted
        // as what it is below.
        out_clear[d] = !(lift > 0.0) || berth_segment_free(set, from, out_point[d]);
        out_open[d] =
                !(lift > 0.0) || berth_segment_clear(set, from, out_point[d], true, true);
    }

    // --- The best route: the shortest, with the way out to the first plane counted
    // berth_inside_weight times over. Out there the agent is in the open; on the way out it
    // is among berths that are being taken, and among their owners. Ties go to the lower
    // direction indices; the approach direction of the last tick is kept unless another
    // route is shorter by more than a fifth.
    double best = infinity;
    double best_cost = infinity;
    Vec3 best_out{};
    Vec3 best_edge{};
    Vec3 best_gate{};
    double best_descent = 0.0;
    bool best_among = false;
    for (std::uint32_t d = 0; d < direction_count; ++d) {
        if (!open[d]) {
            continue;
        }
        const Vec3 n = directions[d];
        const double descent = level[d] - dot(berth, n);
        const Vec3 gate = berth + n * descent;
        for (std::uint32_t e = 0; e < direction_count; ++e) {
            if (!out_clear[e] || directions[e] == Vec3{} || dot(directions[e], n) < -1e-9) {
                continue;
            }
            const Vec3 out = out_point[e];
            const double rise = level[d] - dot(out, n);
            const Vec3 edge = rise > 0.0 ? out + n * rise : out;
            const double outward = length(out - from);
            const double way = outward + length(edge - out) + length(gate - edge) + descent;
            // Cheapest bound first: most pairs are dropped before a leg is tested.
            const double share = d + 1 == kept ? berth_kept_share : 1.0;
            const double extra = berth_inside_weight - 1.0;
            if (!((way + extra * outward) * share < best_cost)) {
                continue;
            }
            if (!berth_segment_clear(set, out, edge, false, false) ||
                !berth_segment_clear(set, edge, gate, false, false)) {
                continue;
            }
            // A leg among the owners that are still flying to their berths counts like the
            // way out: it leads through their traffic.
            const bool among = !out_open[e] ||
                               (rise > 0.0 && !berth_segment_clear(set, out, edge, false, true));
            const double cost =
                    (way + extra * outward + (among ? extra * length(edge - out) : 0.0)) * share;
            if (!(cost < best_cost)) {
                continue;
            }
            best_among = among;
            best = way;
            best_cost = cost;
            best_out = out;
            best_edge = edge;
            best_gate = gate;
            best_descent = descent;
            route.direction = d < 6 ? static_cast<std::uint8_t>(d + 1) : std::uint8_t{0};
        }
    }
    if (!(best < infinity)) {
        return route;  // closed, and no way round
    }

    // --- The aim: the furthest point of the route that can be seen from here with room to
    // spare; failing that, the next corner of the route itself, whose legs are clear.
    route.active = true;
    if (length_squared(best_out - from) > release * release) {
        route.aim = best_out;
        route.remaining = best;
    } else if (length_squared(best_edge - from) > release * release) {
        route.aim = best_edge;
        route.remaining = length(best_edge - from) + length(best_gate - best_edge) + best_descent;
    } else {
        route.aim = best_gate;
        route.remaining = length(best_gate - from) + best_descent;
    }
    const double across = length(best_gate - best_edge);
    const double up = length(best_edge - best_out);
    struct Sample {
        Vec3 point{};
        double after = 0;  // m, from the sample to the gate along the route
    };
    const std::array<Sample, 6> samples{{
            {best_gate, 0.0},
            {best_edge + (best_gate - best_edge) * 0.75, 0.25 * across},
            {best_edge + (best_gate - best_edge) * 0.5, 0.5 * across},
            {best_edge + (best_gate - best_edge) * 0.25, 0.75 * across},
            {best_edge, across},
            {best_out + (best_edge - best_out) * 0.5, across + 0.5 * up},
    }};
    for (const Sample& sample : samples) {
        if (length_squared(sample.point - from) > release * release &&
            berth_short_cut_clear(set, from, sample.point, !best_among)) {
            route.aim = sample.point;
            route.remaining = length(sample.point - from) + sample.after + best_descent;
            break;
        }
    }
    return route;
}

// No straight way out from where the agent is: through a berth whose owner has backed out to
// let it by (progress.h, STAND-OFF), nearest first (ties: ascending id), and on from there.
BerthRoute berth_route_through_gap(const World& world, std::uint32_t agent, const BerthSet& set,
                                   Vec3 from, Vec3 berth, std::uint8_t kept) {
    BerthRoute best;
    double best_apart = infinity;
    const AgentView& self = world.agents[agent];
    const double release = world.config->routing.detour_release;
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const AgentView& other = world.agents[k];
        if (k == agent || !other.guided || !has_goal(other) ||
            !backing_out(world, world.memory[k]) || world.memory[k].stand_off_id != self.in->id ||
            !(other.rest_velocity == self.rest_velocity)) {
            continue;
        }
        const Vec3 gap = other.target.position;
        const double apart = length(gap - from);
        if (!(apart > release) || !(apart < best_apart) ||
            !berth_segment_free(set, from, gap)) {
            continue;
        }
        BerthRoute onward = berth_lay_route(world, agent, set, gap, berth, kept);
        if (!onward.active) {
            continue;
        }
        onward.aim = gap;
        onward.through_gap = true;
        onward.remaining += apart;
        best = onward;
        best_apart = apart;
    }
    return best;
}

}  // namespace

BerthRoute berth_route(const World& world, std::uint32_t agent, Vec3 berth, bool latched,
                       std::uint8_t kept) {
    BerthRoute route;
    const AgentView& self = world.agents[agent];
    const Config& config = *world.config;
    if (!self.guided || !has_goal(self)) {
        return route;
    }
    const Vec3 rest = self.target.rest_velocity;
    const double still = config.routing.static_speed_tolerance;
    if (length_squared(self.target.velocity - rest) > still * still) {
        return route;  // a berth that moves in its own rest frame (a turning formation)
    }
    const Vec3 from = self.point;
    const double reach = length(berth - from);
    if (!(reach > 0.0)) {
        return route;
    }
    const double release = config.routing.detour_release;
    const double margin = config.routing.detour_margin;

    // --- Is the straight line closed? One pass, nothing stored: most agents stop here.
    // Each berth is tested against the part of the line that is still to be flown when its
    // owner gets there: all of it for a holder, none of it for an owner with further to go.
    const double slack = latched ? 2.0 * release : 0.0;
    double first = infinity;
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const AgentView& other = world.agents[k];
        const Vec3 center = other.target.position;
        const double base = self.radius + other.radius + hold_allowance_at(world, other) +
                            required_gap(world, agent, {Entity::Agent, k});
        // Out of reach of the segment whatever its radius turns out to be: skip the rest.
        const double widest = reach + base + 2.0 * release;
        double to_go = 0.0;
        if (length_squared(center - from) > widest * widest ||
            !berth_owner(world, agent, k, rest, to_go)) {
            continue;
        }
        const double lead = reach - to_go + slack;
        if (!(lead > 0.0)) {
            continue;
        }
        const double apart = length(center - berth);
        if (apart < base) {
            continue;
        }
        const double closing = latched ? (base + 2.0 * release < apart - release
                                                  ? base + 2.0 * release
                                                  : apart - release)
                                       : (base + release < apart - 2.0 * release
                                                  ? base + release
                                                  : apart - 2.0 * release);
        const Vec3 start = lead < reach ? berth + (from - berth) * (lead / reach) : from;
        if (!berth_closes(start, berth, center, closing, true)) {
            continue;
        }
        route.blocked = true;
        const double along = dot(center - from, berth - from);
        if (along < first) {
            first = along;
            route.blocker = k;
        }
    }
    if (!route.blocked) {
        return route;
    }

    // --- The taken berths, all of them: a route is tested against every one.
    BerthSet set;
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        double to_go = 0.0;
        if (!berth_owner(world, agent, k, rest, to_go)) {
            continue;
        }
        const AgentView& other = world.agents[k];
        TakenBerth taken;
        taken.center = other.target.position;
        const double base = self.radius + other.radius + hold_allowance_at(world, other) +
                            required_gap(world, agent, {Entity::Agent, k});
        const double apart = length(taken.center - berth);
        if (apart < base) {
            continue;
        }
        taken.closing = base + release < apart - 2.0 * release ? base + release
                                                                : apart - 2.0 * release;
        taken.ray = base + 2.0 * release < apart - release ? base + 2.0 * release
                                                            : apart - release;
        taken.plane = base + margin;
        taken.wide = 0.5 * (taken.closing + taken.plane);
        taken.body = self.radius + other.radius;
        taken.held = world.memory[k].holding;
        taken.lane = world.memory[k].holding ? taken.center : other.point;
        taken.taken = to_go < reach;
        taken.near = taken.taken && apart <= reach + 2.0 * taken.plane;
        taken.owner = k;
        set.berths[set.count] = taken;
        ++set.count;
    }

    BerthRoute way = berth_lay_route(world, agent, set, from, berth, kept);
    if (!way.active) {
        way = berth_route_through_gap(world, agent, set, from, berth, kept);
    }
    way.blocked = true;
    way.blocker = route.blocker;
    return way;
}

}  // namespace flightweave::detail
