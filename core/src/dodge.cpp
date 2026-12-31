// Module "dodge". Specified in dodge.h.
#include "dodge.h"

#include <array>
#include <cmath>

#include "dock.h"
#include "select.h"
#include "socket.h"
#include "sweep.h"

namespace flightweave::detail {
namespace {

constexpr double dodge_delay = 0.5;    // s, on top of latency and response
constexpr double dodge_step = 0.5;     // s, between two looks while it accelerates
constexpr double nearer_by = 0.1;      // m, by which a body that stands there may come nearer
constexpr std::array<double, 4> dodge_lengths{4.0, 8.0, 16.0, 32.0};  // m
constexpr std::array<double, 2> dodge_speeds{0.9, 0.45};              // of the speed cap
constexpr double half_root = 0.70710678118654752;

// One manoeuvre beside the owner: relative to it, from the start on.
struct Leg {
    double delay = 0;   // s at `first`
    Vec3 first{};       // m/s
    double ramp = 0;    // s from `first` to `top`
    Vec3 top{};         // m/s
    double hold = 0;    // s
    double brake = 0;   // s from `top` to rest

    double lasts() const { return delay + ramp + hold + brake; }

    Vec3 at(double t) const {
        const double a = t < delay ? t : delay;
        Vec3 gone = first * a;
        t -= a;
        const double b = t < ramp ? t : ramp;
        if (ramp > 0) {
            gone = gone + first * b + (top - first) * (0.5 * b * b / ramp);
        }
        t -= b;
        const double c = t < hold ? t : hold;
        gone = gone + top * c;
        t -= c;
        const double d = t < brake ? t : brake;
        if (brake > 0) {
            gone = gone + top * (d - 0.5 * d * d / brake);
        }
        return gone;
    }
};

double radius_of(const ContactView& contact, double t) {
    return contact.radius + contact.age_growth + contact.growth * t +
           0.5 * contact.growth2 * t * t;
}

// Runs `with` (body, position, velocity, radius(t)) for every body nobody guides but the owner.
template <typename With>
void for_loose_bodies(const World& world, std::uint32_t agent, std::uint32_t owner, With with) {
    for (std::uint32_t k = 0; k < world.contacts.size(); ++k) {
        const ContactView& contact = world.contacts[k];
        if (k != owner) {
            with(BodyRef{Entity::Contact, k}, contact.position, contact.velocity,
                 [&](double t) { return radius_of(contact, t); });
        }
    }
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const AgentView& other = world.agents[k];
        if (k != agent && other.body && !other.guided) {
            with(BodyRef{Entity::Agent, k}, other.position, other.velocity, [&](double t) {
                return other.radius + world.config->safety.uncontrolled_uncertainty * t;
            });
        }
    }
}

}  // namespace

Dodge best_dodge(const World& world, const DodgeStart& start, double enough) {
    const AgentView& me = world.agents[start.agent];
    const double a = me.planning.acceleration;
    const Vec3 rest = start.owner_now.velocity;
    const Vec3 centre = start.owner_now.position + rest * start.since;
    const Vec3 from = start.position - centre;
    const double grown = world.config->safety.max_horizon;  // s, as far as uncertainty grows here

    const auto fly = [&](const Leg& leg, double least_wanted) {
        Dodge result;
        result.room = infinity;
        const double lasts = leg.lasts();
        const auto worse = [&](double room, BodyRef body) {
            if (room < result.room) {
                result.room = room;
                result.body = body;
            }
        };
        const int steps = static_cast<int>(lasts / dodge_step) + 1;
        const double step = lasts / steps;
        // The owner first: most manoeuvres that are no good end there.
        const double near = length(from);
        const double kept = (near < start.keep_out ? near : start.keep_out) - nearer_by;
        Vec3 before = from;
        for (int k = 1; k <= steps; ++k) {
            const Vec3 then = from + leg.at(step * k);
            const double spare = chord_closest(before, then).distance - kept;
            if (spare < 0) {  // S is a bound, not somebody to stay well clear of
                worse(spare, {Entity::Contact, start.owner});
            }
            before = then;
        }
        for_loose_bodies(world, start.agent, start.owner,
                         [&](BodyRef body, Vec3 position, Vec3 velocity, const auto& radius) {
            if (!(result.room > least_wanted)) {
                return;
            }
            const double now = length(me.position - position) - me.radius - radius(0.0) - nearer_by;
            double asked = required_gap(world, start.agent, body);
            asked = (now < asked ? now : asked) + me.radius;
            const Vec3 moves = rest - velocity;
            const Vec3 apart = start.position - position - velocity * start.since;
            Vec3 last = apart;
            for (int k = 1; k <= steps; ++k) {
                const double t = step * k;
                const Vec3 then = apart + moves * t + leg.at(t);
                const double when = start.since + t;
                worse(chord_closest(last, then).distance - asked -
                              radius(when < grown ? when : grown),
                      body);
                last = then;
            }
            const LinearApproach after = linear_approach(last, moves, 0, dodge_horizon);
            const double when = start.since + lasts + after.time;
            worse(after.distance - asked - radius(when < grown ? when : grown), body);
        });
        result.place = from + leg.at(lasts);
        return result;
    };

    Leg leg;
    leg.first = start.velocity - rest;
    leg.delay = dodge_delay + me.planning.response_delay +
                static_cast<double>(me.planning.latency_ticks) * world.dt;
    if (!(a > 0)) {
        leg.hold = 0;
        return fly(leg, -infinity);
    }
    leg.ramp = length(leg.first) / a;
    Dodge best = fly(leg, -infinity);

    const Vec3 out = length(from) > 0 ? normalized(from)
                                      : rotate(start.owner_now.orientation, Vec3{1, 0, 0});
    // Any two directions across, always the same for the same line.
    const Vec3 other = std::fabs(out.x) < 0.6 ? Vec3{1, 0, 0} : Vec3{0, 1, 0};
    const Vec3 one = normalized(cross(out, other));
    const Vec3 two = cross(out, one);
    const std::array<Vec3, 13> directions{
            out,
            one,
            -one,
            two,
            -two,
            (one + two) * half_root,
            (one - two) * half_root,
            (two - one) * half_root,
            (one + two) * -half_root,
            (out + one) * half_root,
            (out - one) * half_root,
            (out + two) * half_root,
            (out - two) * half_root};
    for (const double far : dodge_lengths) {
        double tried = 0;
        for (const double share : dodge_speeds) {
            const double half_way = std::sqrt(a * far);
            const double speed = share * me.planning.speed_cap < half_way
                                         ? share * me.planning.speed_cap
                                         : half_way;
            if (!(speed > 0) || speed == tried) {
                continue;
            }
            tried = speed;
            for (const Vec3& direction : directions) {
                if (best.room >= enough) {
                    return best;
                }
                leg.top = direction * speed;
                leg.ramp = length(leg.top - leg.first) / a;
                leg.brake = speed / a;
                leg.hold = far / speed - speed / a;
                leg.hold = leg.hold > 0 ? leg.hold : 0.0;
                const Dodge seen = fly(leg, best.room);
                if (seen.room > best.room) {
                    best = seen;
                }
            }
        }
    }
    return best;
}

double room_to_stay(const World& world, const DodgeStart& start, double seconds, BodyRef& body) {
    const AgentView& me = world.agents[start.agent];
    const Vec3 rest = start.owner_now.velocity;
    const Vec3 extra = start.velocity - rest;
    const double fast = length(extra);
    const double a = me.planning.acceleration;
    const Vec3 stops = start.position + (a > 0 ? extra * (0.5 * fast / a) : Vec3{});
    const double grown = world.config->safety.max_horizon;
    double least = infinity;
    body = {};
    for_loose_bodies(world, start.agent, start.owner,
                     [&](BodyRef who, Vec3 position, Vec3 velocity, const auto& radius) {
        const double now = length(me.position - position) - me.radius - radius(0.0) - nearer_by;
        double asked = required_gap(world, start.agent, who);
        asked = now < asked ? now : asked;
        const LinearApproach near = linear_approach(stops - position, rest - velocity, 0, seconds);
        const double room = near.distance - me.radius - asked -
                            radius(near.time < grown ? near.time : grown);
        if (room < least) {
            least = room;
            body = who;
        }
    });
    return least;
}

GiveWay refuge(const World& world, std::uint32_t agent) {
    const AgentView& me = world.agents[agent];
    GiveWay given = me.give_way;
    const bool bound = me.dock != npos;
    const std::uint32_t owner = bound ? world.docks[me.dock].contact : me.beside;
    if (!me.guided || !has_goal(me) || owner == npos) {
        return given;
    }
    DodgeStart start;
    start.agent = agent;
    start.owner = owner;
    start.owner_now = owner_state(world.contacts[owner]);
    start.keep_out = bound ? world.docks[me.dock].keep_out
                           : size_of_others(world, owner, agent) + me.radius +
                                     required_gap(world, agent, {Entity::Contact, owner});
    start.position = me.position;
    start.velocity = me.velocity;
    const double around = bound ? world.docks[me.dock].waiting_radius
                                : length(me.target.position - start.owner_now.position) + 1.0;
    if (!(length(me.position - start.owner_now.position) < around)) {
        return given;
    }
    const bool leaves = given.active && !given.room &&
                        (given.body.kind == Entity::Contact ||
                         !world.agents[given.body.index].guided);
    BodyRef body = given.body;
    // s, in which it has got well out of the way, and some more.
    const double a = me.planning.acceleration;
    const double soon = world.config->safety.traffic_dwell +
                        (a > 0 ? 2.0 * std::sqrt(dodge_lengths[2] / a) : 0.0);
    if (!leaves && !(room_to_stay(world, start, soon, body) < 0)) {
        return given;
    }
    const Dodge best = best_dodge(world, start, world.config->selection.comfort_margin);
    given.active = true;
    given.room = false;
    given.refuge = true;
    given.body = body;
    given.station = me.target.position;
    given.offset = start.owner_now.position + best.place - me.target.position;
    given.velocity = start.owner_now.velocity - me.target.velocity;
    given.acceleration = -me.target.acceleration;
    return given;
}

}  // namespace flightweave::detail
