// Module "retreat", release B: the certified way out of a corridor. Contracts are in retreat.h.
//
// Everything is seen from the owner's centre, which is taken to keep its velocity: with
// d = b - o - V t the second derivative of d is the acceleration of the path, constant within an
// interval. Seen from the turning socket the shoe is y = R(t)^-1 d + (R(0)^-1 arm - p): the arm
// turns with the owner, so its part does not change.
#include "retreat.h"

#include <cmath>

#include "flightweave/pilot.h"
#include "path.h"
#include "socket.h"
#include "sweep.h"

namespace flightweave::detail {
namespace {

constexpr double fine_step = 0.05;    // s, of an interval that begins before fine_until
constexpr double coarse_step = 0.1;   // s, of the others
constexpr double fine_until = 0.5;    // s
constexpr double step_slack = 1e-9;   // s: an interval this short is joined to the one before it
constexpr int max_intervals = 400;    // of one path
constexpr double longer_by = 0.25;    // s, by which a retreat that is too short is lengthened
constexpr int max_longer = 24;
constexpr int max_slower = 3;
constexpr double aim_below = 0.98;  // of the speed cap, so that the second try is not just above it
constexpr double least_push = 1e-3;   // m/s^2, a retreat weaker than this is none
// m. More than rounding can add between two ways of reaching the same instant of one path.
constexpr double rounding_room = 1e-9;

// An instant of a path, seen from the owner's centre: d and its rate.
struct Seen {
    Vec3 d{};         // m
    Vec3 velocity{};  // m/s
};

Seen moved_on(const Seen& from, Vec3 acceleration, double t) {
    return {from.d + from.velocity * t + acceleration * (0.5 * t * t),
            from.velocity + acceleration * t};
}

double interval_length(double t, double left) {
    const double step = t < fine_until - step_slack ? fine_step : coarse_step;
    return step < left - step_slack ? step : left;
}

// `braked` is when the brake begins.
double growth_at(const RetreatQuery& query, double t, double braked) {
    const double since = t > braked ? t - braked : 0.0;
    return query.slip + query.drift * t + 0.5 * query.uncertainty * t * t +
           0.5 * query.brake_uncertainty * since * since;
}

// m, by how much the whole interval of length `h` that ends at `t_end` is outside S + growth;
// negative: it is not shown to be.
double outside_by(const RetreatQuery& query, Vec3 d0, Vec3 d1, double acceleration, double h,
                  double t_end, double braked) {
    return chord_closest(d0, d1).distance - acceleration * h * h / 8.0 - query.keep_out -
           growth_at(query, t_end, braked);
}

// The shoe in the socket's axes.
struct Shoe {
    double depth = 0;
    double side = 0;
};

// What of the geometry stays the same along a path.
struct ShoeFrame {
    const RetreatQuery& query;
    Vec3 offset{};        // m, owner axes: R(0)^-1 arm - p
    double spin = 0;      // rad/s, |w|
    double swing = 0;     // m, how far the attitude error moves the shoe at most

    explicit ShoeFrame(const RetreatQuery& q)
        : query(q),
          offset(rotate(conjugate(q.owner.orientation), q.arm) - q.shape.position),
          spin(length(q.owner.angular_velocity)),
          swing(q.tilt * length(q.arm)) {}

    Shoe shoe(Vec3 d, double t) const {
        const Quat turn = turned(query.owner.orientation, query.owner.angular_velocity, t);
        const Vec3 y = rotate(conjugate(turn), d) + offset;
        const double depth = dot(y, query.shape.axis);
        return {depth, length(y - query.shape.axis * depth)};
    }

    // funnel_room less what the shoe may be wrong by; `depth` as it counts for the width.
    double room(const Shoe& at, double depth, double lost) const {
        const double behind = at.depth + query.shape.funnel_depth - lost;
        const double beside = query.shape.funnel_radius + query.shape.funnel_slope * depth -
                              at.side - lost * (1.0 + query.shape.funnel_slope);
        return behind < beside ? behind : beside;
    }
};

struct Walk {
    double margin = infinity;  // m, Retreat::margin
    bool out = false;          // outside from some interval on, and through the dwell
};

// The certificate of one path, interval by interval (check_retreat in retreat.h). Gives up as
// soon as the margin is no more than `floor`: the caller has something as good.
Walk walk(const ShoeFrame& frame, const Path& path, double braked, double floor) {
    const RetreatQuery& query = frame.query;
    Walk result;
    Seen now{path.position - query.owner.position, path.velocity - query.owner.velocity};
    Shoe shoe{};
    bool shoe_known = false;  // `shoe` is that of `now`
    double short_by = 0;      // m, of the last interval, < 0 unless it was outside
    double begun = 0;
    int intervals = 0;
    if (path.count == 0) {
        const Shoe at = frame.shoe(now.d, 0);
        short_by = length(now.d) - query.keep_out;
        if (short_by < 0) {
            result.margin = frame.room(at, at.depth > 0 ? at.depth : 0.0, 0);
        }
    }
    for (std::uint32_t k = 0; k < path.count; ++k) {
        const Segment& piece = path.segments[k];
        const double size = length(piece.acceleration);
        const Seen start = now;
        double done = 0;
        while (done < piece.duration) {
            if (++intervals > max_intervals) {
                return {-infinity, false};
            }
            const double t = begun + done;
            const double h = interval_length(t, piece.duration - done);
            done = h < piece.duration - done ? done + h : piece.duration;
            const Seen next = moved_on(start, piece.acceleration, done);
            const double t_end = begun + done;
            short_by = outside_by(query, now.d, next.d, size, h, t_end, braked);
            if (short_by >= 0) {
                shoe_known = false;
            } else {
                if (!shoe_known) {
                    shoe = frame.shoe(now.d, t);
                }
                const Shoe then = frame.shoe(next.d, t_end);
                const double v0 = length(now.velocity);
                const double v1 = length(next.velocity);
                const double d0 = length(now.d);
                const double d1 = length(next.d);
                const double bow = h * h / 8.0;
                const double fastest = v0 > v1 ? v0 : v1;
                const double farthest = (d0 > d1 ? d0 : d1) + size * bow;
                const double curve = (size + 2.0 * frame.spin * (fastest + frame.spin * farthest) +
                                      frame.spin * frame.spin * farthest) *
                                     bow;
                // The funnel is convex on either side of depth 0 only: an interval that comes
                // from behind the socket has the width it has there throughout.
                const bool behind = shoe.depth < 0 || then.depth < 0;
                const double lost = growth_at(query, t_end, braked) + curve;
                const double here = frame.room(shoe, behind ? 0.0 : shoe.depth,
                                               lost + (t > 0 ? frame.swing : 0.0));
                const double there =
                        frame.room(then, behind ? 0.0 : then.depth, lost + frame.swing);
                const double least = here < there ? here : there;
                if (least < result.margin) {
                    result.margin = least;
                }
                if (!(result.margin > floor)) {
                    return result;
                }
                shoe = then;
                shoe_known = true;
            }
            now = next;
        }
        begun += piece.duration;
    }
    // At rest relative to the owner, or nearly: a plan made for an older velocity of it drifts.
    const double end = path.rest_time + query.dwell;
    const double rests =
            outside_by(query, now.d, now.d + now.velocity * query.dwell, 0, 0, end, braked);
    if (rests < short_by || path.count == 0) {
        short_by = rests;
    }
    result.out = short_by >= 0;
    if (!result.out && short_by < result.margin) {
        result.margin = short_by;
    }
    if (!is_finite(now.d)) {
        return {-infinity, false};
    }
    return result;
}

// The path of a plan whose retreat begins `late` seconds after the order says. `braked`, if asked
// for, is when its brake begins.
Path lay_out(const RetreatQuery& query, double late, Vec3 coast, Vec3 retreat,
             double retreat_time, Vec3 rest, double brake, double* braked = nullptr) {
    Path path;
    path.position = query.position;
    path.velocity = query.velocity;
    path.radius = query.radius;
    for (const Vec3& earlier : query.in_flight) {
        append(path, query.dt, earlier);
    }
    append(path, query.commit_time, query.commit);
    append(path, query.coast_time + late, coast);
    append(path, retreat_time, retreat);
    if (braked != nullptr) {
        *braked = path.rest_time;
    }
    const Vec3 excess = state_at(path, path.rest_time).velocity - rest;
    const double speed = length(excess);
    if (speed > 0 && brake > 0) {
        append(path, speed / brake, excess * (-brake / speed));
    }
    return path;
}

// The two paths of a plan end in two places, and one that begins its retreat some time in between
// ends near the chord between them, which passes nearer to the owner than either end. m, how much
// is missing there, < 0; 0 if nothing is. `a` and `b` are the ends from the centre at `t`, when the
// later of the two brakes has begun at `braked`.
//
// How near: with x the delay and c the coast, the retreat begins at a place with the second
// derivative c in x and at a velocity with the derivative c; the brake then takes
// v |v| / (2 brake), whose second derivative along c is no more than 2 |c|^2 / brake. A curve is
// off its chord over `response` by no more than its second derivative times response^2 / 8.
double missing_between(const RetreatQuery& query, Vec3 a, Vec3 b, Vec3 coast, double brake,
                       double t, double braked) {
    const double pull = length(coast);
    const double bow = brake > 0 ? (pull + 2.0 * pull * pull / brake) * query.response *
                                           query.response / 8.0
                                 : 0.0;
    const double spare = chord_closest(a, b).distance - bow - query.keep_out -
                         growth_at(query, t, braked);
    return spare < 0 ? spare : 0.0;
}

Vec3 end_of(const RetreatQuery& query, const Path& path, double t) {
    return state_at(path, t).position - query.owner.position - query.owner.velocity * t;
}

// check_retreat() that gives up on a margin of `floor` or less.
Retreat check_above(const RetreatQuery& query, const ShoeFrame& frame, Vec3 coast, Vec3 retreat,
                    double retreat_time, Vec3 rest, double brake, double floor) {
    Retreat plan;
    plan.coast = coast;
    plan.retreat = retreat;
    plan.retreat_time = retreat_time;
    double braked = 0;
    plan.path = lay_out(query, 0, coast, retreat, retreat_time, rest, brake, &braked);
    plan.astray = query.slip + query.drift * plan.path.rest_time;
    const Walk prompt = walk(frame, plan.path, braked, floor);
    plan.margin = prompt.margin;
    plan.certified = prompt.out && prompt.margin >= 0;
    if (query.response > 0 && plan.margin > floor) {
        const Path delayed = lay_out(query, query.response, coast, retreat, retreat_time, rest,
                                     brake, &braked);
        const Walk late = walk(frame, delayed, braked, floor);
        if (late.margin < plan.margin) {
            plan.margin = late.margin;
        }
        plan.certified = plan.certified && late.out && late.margin >= 0;
        // A plain plan as well: it has no retreat to begin late, but a brake.
        if (plan.certified) {
            const double end = delayed.rest_time + query.dwell;
            const double missing =
                    missing_between(query, end_of(query, plan.path, end),
                                    end_of(query, delayed, end), coast, brake, end, braked);
            if (missing < 0) {
                plan.margin = missing;
                plan.certified = false;
            }
        }
    }
    return plan;
}

// The end of the coast, where a retreat begins.
struct Start {
    double t = 0;  // s
    Seen seen{};
};

Start retreat_start(const RetreatQuery& query, double late, Vec3 coast) {
    // Without a retreat and without a brake the path ends with the coast.
    const Path lead = lay_out(query, late, coast, {}, 0, {}, 0);
    const PathState state = state_at(lead, lead.rest_time);
    return {lead.rest_time,
            {state.position - query.owner.position - query.owner.velocity * lead.rest_time,
             state.velocity - query.owner.velocity}};
}

// s after `start`, the beginning of the first interval that is outside with the body flying
// outward; `longest` if there is none by then.
double time_to_leave(const RetreatQuery& query, const Start& start, Vec3 retreat,
                     double longest) {
    const double size = length(retreat);
    Seen now = start.seen;
    double done = 0;
    for (int k = 0; k < max_intervals && done < longest; ++k) {
        const double h = interval_length(start.t + done, longest - done);
        const Seen next = moved_on(start.seen, retreat, done + h);
        if (dot(now.d, now.velocity) >= 0 &&
            outside_by(query, now.d, next.d, size, h, start.t + done + h, infinity) >= 0) {
            return done;
        }
        done += h;
        now = next;
    }
    return longest;
}

// Does the brake that follows `retreat_time` of retreat stay outside, and the rest after it?
bool brakes_outside(const RetreatQuery& query, const Start& start, Vec3 retreat,
                    double retreat_time) {
    const Seen from = moved_on(start.seen, retreat, retreat_time);
    const double begun = start.t + retreat_time;
    const double speed = length(from.velocity);
    const double duration = query.brake > 0 ? speed / query.brake : 0;
    const Vec3 brake = duration > 0 ? from.velocity * (-1.0 / duration) : Vec3{};
    Seen now = from;
    double done = 0;
    for (int k = 0; done < duration; ++k) {
        if (k >= max_intervals) {
            return false;
        }
        const double h = interval_length(begun + done, duration - done);
        done = h < duration - done ? done + h : duration;
        const Seen next = moved_on(from, brake, done);
        if (!(outside_by(query, now.d, next.d, query.brake, h, begun + done, begun) >=
              rounding_room)) {
            return false;
        }
        now = next;
    }
    const double grown = growth_at(query, begun + duration + query.dwell, begun);
    return length(now.d) - query.keep_out - grown >= rounding_room;
}

// Do both beginnings of the retreat, and every one in between, stay outside with the brake?
bool leaves_for_good(const RetreatQuery& query, const Start& prompt, const Start& late,
                     Vec3 coast, Vec3 retreat, double retreat_time) {
    if (!brakes_outside(query, prompt, retreat, retreat_time)) {
        return false;
    }
    if (!(query.response > 0)) {
        return true;
    }
    if (!brakes_outside(query, late, retreat, retreat_time) || !(query.brake > 0)) {
        return false;
    }
    const auto end = [&](const Start& start) {
        const Seen from = moved_on(start.seen, retreat, retreat_time);
        return from.d + from.velocity * (0.5 * length(from.velocity) / query.brake);
    };
    const double braked = late.t + retreat_time;
    const double t = braked + length(late.seen.velocity + retreat * retreat_time) / query.brake +
                     query.dwell;
    return missing_between(query, end(prompt), end(late), coast, query.brake, t, braked) >= 0;
}

}  // namespace

Retreat check_retreat(const RetreatQuery& query, Vec3 coast, Vec3 retreat, double retreat_time,
                      Vec3 rest, double brake) {
    return check_above(query, ShoeFrame(query), coast, retreat, retreat_time, rest, brake,
                       -infinity);
}

Retreat plan_retreat(const RetreatQuery& query) {
    const ShoeFrame frame(query);
    const Vec3 rest = query.owner.velocity;
    const Vec3 w = query.owner.angular_velocity;

    // 1. Release A's contingency, if it never comes in.
    Retreat best = check_above(query, frame, {}, {}, 0, rest, query.brake, -infinity);
    if (best.certified && best.margin == infinity) {
        return best;
    }
    // Any other plan with a coast or a retreat has a retreat_time > 0, so that retreat_time 0
    // means the plain plan to whoever reads it (dock.h, keep_docks).

    // 2. Coast along with the body, then leave along the axis.
    // (Beginning the retreat coast_time early leaves the path up to the end of the commit.)
    const Path commit = lay_out(query, -query.coast_time, {}, {}, 0, {}, 0);
    const Vec3 r1 = state_at(commit, commit.rest_time).position - query.owner.position -
                    rest * commit.rest_time;
    Vec3 coast = cross(w, cross(w, r1));
    const double turning = length(coast);
    if (turning > query.push) {
        coast = coast * (query.push / turning);
    }
    const Start prompt = retreat_start(query, 0, coast);
    const Start late = query.response > 0 ? retreat_start(query, query.response, coast) : prompt;

    const Vec3 r2 = prompt.seen.d;
    const Vec3 v2 = prompt.seen.velocity - cross(w, r2);
    const Vec3 axis = rotate(turned(query.owner.orientation, w, prompt.t), query.shape.axis);
    const Vec3 ff = cross(w, cross(w, r2)) + 2.0 * cross(w, v2);
    const double along = dot(r2, axis);
    const double inside = query.keep_out * query.keep_out - length_squared(r2);
    const double room = inside > 0 ? std::sqrt(along * along + inside) - along : 0.0;
    double strength = query.push;
    if (2.0 * strength * room > query.speed_cap * query.speed_cap) {
        strength = query.speed_cap * query.speed_cap / (2.0 * room);
    }
    const double inward = dot(v2, axis) < 0 ? -dot(v2, axis) : 0.0;

    constexpr double leads[] = {0.5, 0.25, 0.75, 0.0, 1.0};
    bool found = false;
    bool best_too_fast = false;
    for (const double lead : leads) {
        // What the turning gives, and what the way takes longer to be outside for good, come on
        // top of the speed `strength` was chosen for: too fast, and it is looked for again with
        // less. The last one is judged as it is: too fast is better than no way out.
        double most = strength;
        for (int slower = 0; slower <= max_slower; ++slower) {
            double push = most;
            double time = 0;
            Vec3 direction = axis;
            for (int round = 0; round < 3 && push > least_push; ++round) {
                time = (inward + std::sqrt(inward * inward + 2.0 * push * room)) / push;
                direction = axis + cross(w, axis) * (2.0 / 3.0 * lead * time);
                // |ff + push * direction| = most.
                const double a = length_squared(direction);
                const double b = dot(direction, ff);
                const double c = length_squared(ff) - most * most;
                const double radicand = b * b - a * c;
                push = radicand > 0 ? (std::sqrt(radicand) - b) / a : 0.0;
            }
            if (!(push > least_push)) {
                break;
            }
            const Vec3 retreat = ff + direction * push;

            const double longest = 3.0 * time + 1.0 + 3.0 * length(v2) / most;
            double retreat_time = time_to_leave(query, prompt, retreat, longest);
            if (!(retreat_time > fine_step)) {
                retreat_time = fine_step;
            }
            for (int k = 0; k < max_longer; ++k) {
                if (leaves_for_good(query, prompt, late, coast, retreat, retreat_time)) {
                    break;
                }
                retreat_time += longer_by;
            }
            const double fastest = length(prompt.seen.velocity + retreat * retreat_time);
            const bool too_fast = fastest > query.speed_cap;
            // A plan that does no better than the one there is need not be measured to its end.
            const Retreat plan = check_above(query, frame, coast, retreat, retreat_time, rest,
                                             query.brake,
                                             found && !best_too_fast ? best.margin : -infinity);
            const bool better = !found || (plan.certified && !best.certified) ||
                                (plan.certified == best.certified &&
                                 (best_too_fast != too_fast && plan.certified
                                          ? best_too_fast
                                          : plan.margin > best.margin));
            if (better) {
                best = plan;
                best_too_fast = too_fast;
                found = true;
            }
            if (!too_fast) {
                break;
            }
            const double share = aim_below * query.speed_cap / fastest;
            most = most * share * share;
        }
    }
    if (!found) {
        // The turning alone takes all the push there is. Whatever this is worth, it is not the
        // plain plan and must not be taken for it.
        best = check_retreat(query, coast, {}, fine_step, rest, query.brake);
    }
    return best;
}

}  // namespace flightweave::detail
