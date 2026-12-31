// The certificate of a way out (core/src/retreat.h) against the motion it speaks about.
//
// The motion here is worked out without the core's help: own rotations (sine and cosine), own
// stages of the plan, positions in closed form, looked at every 5 ms. The certificate says that at
// every instant the body is outside S or has its shoe in the funnel, whatever the owner and the
// pilot do within what was declared; so the worst that may be done is done here, and the instants
// at which neither holds are counted.
//
// Shared by test_retreat.cpp (a few hundred cases) and retreat_property.cpp (as many as asked for).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "path.h"
#include "retreat.h"
#include "socket.h"

namespace retreat_truth {

using namespace flightweave;
using namespace flightweave::detail;

struct Random {
    std::uint64_t state = 1;
    explicit Random(std::uint64_t seed) : state(seed * 0x9E3779B97F4A7C15ULL + 0x1234567ULL) {}
    double unit() {
        state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return static_cast<double>((z ^ (z >> 31)) >> 11) * 0x1p-53;
    }
    double in(double low, double high) { return low + (high - low) * unit(); }
    bool chance(double p) { return unit() < p; }
    Vec3 direction() {
        while (true) {
            const Vec3 v{in(-1, 1), in(-1, 1), in(-1, 1)};
            const double n = length(v);
            if (n > 0.05 && n < 1) {
                return v * (1 / n);
            }
        }
    }
    // Any direction, and of a length between the two. The length is drawn first: in one expression
    // every compiler would choose the order for itself, and fly other cases with the same seed.
    Vec3 vector(double low, double high) {
        const double size = in(low, high);
        return direction() * size;
    }
};

inline Quat rotation(Vec3 turn) {
    const double angle = length(turn);
    if (!(angle > 0)) {
        return {};
    }
    const Vec3 v = turn * (std::sin(angle / 2) / angle);
    return {std::cos(angle / 2), v.x, v.y, v.z};
}

inline Quat unit(Quat q) {
    const double n = std::sqrt(norm_squared(q));
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

// What the certificate allows for, done by somebody who means it.
struct Mischief {
    Vec3 owner_push{};     // m/s^2
    Vec3 owner_twist{};    // rad/s^2
    Vec3 pilot_push{};     // m/s^2
    Vec3 brake_push{};     // m/s^2, on top of it from the beginning of the brake on
    Vec3 slip{};           // m, and drift, m/s: it is not where the orders in flight should take it
    Vec3 drift{};
    double delay = 0;      // s, by which the retreat begins late
    Vec3 tilt{};           // rad, attitude error, owner axes, turning with the owner
    double tilt_decay = 0;  // 1/s
    double tilt_spin = 0;   // rad/s, the error's direction goes round this fast
};

struct Seen {
    double worst = infinity;   // m, least over time of the better of the two regions
    double when = 0;           // s
    bool started_inside = true;  // in one of the regions at t = 0
    bool ended_outside = false;
    // Where the least room is left once the declared allowance is taken off, and the ways to push
    // the body there that hurt most: out of the funnel, and back at the owner.
    double tightest = infinity;  // m
    double tight_time = 0;       // s
    Vec3 out_of_funnel{};
    Vec3 at_owner{};
    Vec3 arm{};
};

struct Stage {
    double duration = 0;
    Vec3 acceleration{};
};

inline Seen fly(const RetreatQuery& q, const Retreat& plan, Vec3 rest, double brake,
                const Mischief& how, double look = 0.005) {
    std::vector<Stage> stages;
    for (const Vec3& a : q.in_flight) {
        stages.push_back({q.dt, a});
    }
    stages.push_back({q.commit_time, q.commit});
    // The body gives what it has, whatever it was told.
    const auto given = [&](Vec3 asked) {
        const double size = length(asked);
        return size > q.push ? asked * (q.push / size) : asked;
    };
    stages.push_back({q.coast_time + how.delay, given(plan.coast)});
    stages.push_back({plan.retreat_time, given(plan.retreat)});
    Vec3 v = q.velocity;
    double braked = 0;
    for (const Stage& s : stages) {
        v = v + s.acceleration * s.duration;
        braked += s.duration;
    }
    const double speed = length(v - rest);
    if (speed > 0) {
        stages.push_back({speed / brake, (rest - v) * (brake / speed)});
    }

    const Vec3 body_arm = rotate(conjugate(q.owner.orientation), q.arm);  // owner axes, as docked
    Seen seen;
    Quat owner_turn = q.owner.orientation;
    double end = q.dwell;
    for (const Stage& s : stages) {
        end += s.duration;
    }
    std::size_t k = 0;
    double begun = 0;
    Vec3 p0 = q.position;
    Vec3 v0 = q.velocity;
    double t = 0;
    while (true) {
        while (k < stages.size() && t >= begun + stages[k].duration) {
            const double d = stages[k].duration;
            p0 = p0 + v0 * d + stages[k].acceleration * (0.5 * d * d);
            v0 = v0 + stages[k].acceleration * d;
            begun += d;
            ++k;
        }
        const Vec3 a = k < stages.size() ? stages[k].acceleration : Vec3{};
        const double s = t - begun;
        const Vec3 body = p0 + v0 * s + a * (0.5 * s * s) + how.slip + how.drift * t +
                          how.pilot_push * (0.5 * t * t) +
                          how.brake_push * (0.5 * std::max(t - braked, 0.0) *
                                            std::max(t - braked, 0.0));
        const Vec3 owner = q.owner.position + q.owner.velocity * t + how.owner_push * (0.5 * t * t);

        // The pilot turns at the rate it was told; its error stays, dies away, or goes round.
        const double size = std::exp(-how.tilt_decay * t);
        const Quat ordered = rotation(q.owner.angular_velocity * t) * q.owner.orientation;
        const Vec3 error = rotate(rotation(rotate(conjugate(q.owner.orientation),
                                                  q.owner.angular_velocity.x == 0
                                                          ? Vec3{0, 0, 1}
                                                          : Vec3{1, 0, 0}) *
                                           (how.tilt_spin * t)),
                                  how.tilt) *
                           size;
        const Vec3 arm = rotate(ordered, rotate(rotation(error), body_arm));

        const Vec3 y = rotate(conjugate(owner_turn), body + arm - owner) - q.shape.position;
        const double depth = dot(y, q.shape.axis);
        const double side = length(y - q.shape.axis * depth);
        const double outside = length(body - owner) - q.keep_out;
        const double width = q.shape.funnel_radius + q.shape.funnel_slope * std::max(depth, 0.0);
        const double room = std::min(depth + q.shape.funnel_depth, width - side);
        const double best = std::max(outside, room);
        if (t == 0) {
            seen.started_inside = best >= 0;
        }
        if (best < seen.worst) {
            seen.worst = best;
            seen.when = t;
        }
        const double since = std::max(t - braked, 0.0);
        const double spare = best - q.slip - q.drift * t - 0.5 * q.uncertainty * t * t -
                             0.5 * q.brake_uncertainty * since * since -
                             q.tilt * length(arm);
        if (t > 0 && spare < seen.tightest) {
            seen.tightest = spare;
            seen.tight_time = t;
            const bool below = depth + q.shape.funnel_depth <= room;
            const Vec3 off = y - q.shape.axis * depth;
            // Square to the wall, which leans outward in front of the socket.
            const double lean = depth > 0 ? q.shape.funnel_slope : 0.0;
            const Vec3 wall = off * (1 / std::max(side, 1e-9)) - q.shape.axis * lean;
            seen.out_of_funnel = rotate(owner_turn, below || !(side > 0)
                                                            ? -q.shape.axis
                                                            : wall * (1 / length(wall)));
            seen.at_owner = (owner - body) * (1 / std::max(length(owner - body), 1e-9));
            seen.arm = arm;
        }
        if (t >= end) {
            seen.ended_outside = outside >= -1e-9;
            return seen;
        }
        const double h = std::min(look, end - t);
        const Vec3 rate = q.owner.angular_velocity + how.owner_twist * (t + 0.5 * h);
        owner_turn = unit(rotation(rate * h) * owner_turn);
        t = h < look ? end : t + h;
    }
}

// A situation in a corridor, with what a query needs to stay valid while it is copied.
struct Case {
    RetreatQuery query{};
    std::array<Vec3, max_latency_ticks> flying{};
    std::uint32_t latency = 0;

    RetreatQuery ask() const {
        RetreatQuery q = query;
        q.in_flight = {flying.data(), latency};
        return q;
    }
};

inline Case draw(Random& random) {
    Case c;
    RetreatQuery& q = c.query;
    const double owner_radius = random.in(4, 20);
    q.radius = random.in(0.8, 4);
    q.keep_out = owner_radius + q.radius + random.in(0.5, 1.5);
    q.dt = random.chance(0.6) ? 0.05 : random.in(0.02, 0.1);
    q.owner.position = random.vector(0, 1000);
    q.owner.velocity = random.vector(0, 20);
    q.owner.orientation = rotation(random.vector(0, 3));
    q.owner.angular_velocity =
            random.chance(0.15) ? Vec3{} : random.vector(0, 0.28);

    SocketShape& shape = q.shape;
    shape.axis = random.direction();
    Vec3 out = shape.axis + random.vector(0, 0.7);
    shape.position = out * (owner_radius * random.in(0.35, 1.0) / length(out));
    shape.orientation = rotation(random.vector(0, 3));
    shape.funnel_radius = random.in(0.05, 0.4);
    shape.funnel_slope = random.in(0, 0.5);
    shape.funnel_depth = random.in(0.3, 1.0) * shape.funnel_radius;

    const Vec3 shoe = random.vector(0.3, 3);
    q.arm = rotate(q.owner.orientation * shape.orientation, shoe);
    q.tilt = random.chance(0.2) ? 0 : random.in(0, 0.4) * shape.funnel_depth / length(shoe);
    q.brake = random.in(0.6, 4);
    q.speed_cap = random.in(3, 15);
    q.uncertainty = random.in(0.01, 0.12);
    if (random.chance(0.25)) {
        q.slip = random.in(0, 0.01);
        q.drift = random.in(0, 0.05);
    }
    q.dwell = random.in(0, 4);
    q.coast_time = q.dt * std::floor(random.in(0, 3.99));
    q.commit_time = random.chance(0.8) ? q.dt : 0;
    q.response = random.chance(0.5) ? 0 : random.in(0, 0.5);
    c.latency = random.chance(0.5) ? 0 : static_cast<std::uint32_t>(random.in(1, 4.99));

    // Somewhere on the way in, near the socket more often than not, off the axis and off its speed.
    const Vec3 w = q.owner.angular_velocity;
    const Vec3 seat = seat_origin(shape, shoe);
    const double far = depth_at_distance(shape, seat, q.keep_out);
    const bool seated = random.chance(0.4);
    const double share = seated ? random.in(-0.3, 1) : random.in(0, 1.1);
    const double depth = seated ? share * shape.funnel_depth : share * far * random.unit();
    const double width = shape.funnel_radius + shape.funnel_slope * std::max(depth, 0.0);
    Vec3 across = cross(shape.axis, random.direction());
    across = across * (random.in(0, 0.5) * width / std::max(length(across), 1e-3));
    const Vec3 r = rotate(q.owner.orientation, seat + shape.axis * depth + across);
    const Vec3 axis = rotate(q.owner.orientation, shape.axis);
    const double closing = random.in(-0.5, 1) * std::min(0.8, 0.8 * std::max(depth, 0.0));
    q.position = q.owner.position + r;
    q.velocity = q.owner.velocity + cross(w, r) - axis * closing +
                 random.vector(0, 0.05);
    const auto order = [&] {
        const double push = random.in(-0.2, 0.5) * closing;
        const Vec3 stray = random.vector(0, 0.3);
        return cross(w, cross(w, r)) + stray + axis * push;
    };
    q.commit = order();
    for (std::uint32_t k = 0; k < c.latency; ++k) {
        c.flying[k] = order();
    }
    // Most bodies brake harder than they accelerate, up to six times, a few the other way round
    // (they push with their brake then: Planning::retreat_push).
    const double ratio = random.chance(0.2) ? 1.0 : random.in(1, 6);
    q.push = q.brake / ratio;
    if (random.chance(0.5)) {
        q.brake_uncertainty = random.in(0, 0.1);
    }
    return c;
}

// The ways to misbehave in one case, all of them as large as was declared.
inline std::vector<Mischief> draw_mischief(const RetreatQuery& q, Random& random, int count) {
    std::vector<Mischief> all;
    const Vec3 axis = rotate(q.owner.orientation, q.shape.axis);
    const Vec3 ahead = cross(q.owner.angular_velocity, axis);
    for (int k = 0; k < count; ++k) {
        Mischief m;
        Vec3 way = random.direction();
        if (k % 4 == 0) {
            way = -axis;  // back at the owner
        } else if (k % 4 == 1 && length(ahead) > 0) {
            way = ahead * ((k % 8 < 4 ? 1.0 : -1.0) / length(ahead));  // off the turning axis
        } else if (k % 4 == 2) {
            way = cross(axis, way);  // off it to any side
            way = way * (1 / std::max(length(way), 1e-9));
        }
        // How the declared acceleration is split between the three who may use it.
        const double pilot = random.unit();
        const double owner = random.unit() * (1 - pilot);
        const double twist = 1 - pilot - owner;
        m.pilot_push = way * (pilot * q.uncertainty);
        m.brake_push = way * q.brake_uncertainty;
        m.slip = way * q.slip;
        m.drift = way * q.drift;
        m.owner_push = way * (-owner * q.uncertainty);
        m.owner_twist = random.direction() *
                        (twist * q.uncertainty / (q.keep_out + length(q.arm)));
        m.delay = k % 3 == 0 ? 0 : k % 3 == 1 ? q.response : random.unit() * q.response;
        m.tilt = random.direction() * q.tilt;
        m.tilt_decay = k % 2 == 0 ? 0 : random.in(0, 3);
        m.tilt_spin = k % 5 == 0 ? random.in(0, 1) : 0;
        all.push_back(m);
    }
    return all;
}

// And those made for this very plan: a flight without mischief says where it is tightest, and
// everything declared then pushes the shoe out of there. `delay` is that of the retreat.
inline void aim_mischief(const RetreatQuery& q, const Retreat& plan, Vec3 rest, double brake,
                         double delay, std::vector<Mischief>& all) {
    Mischief m;
    m.delay = delay;
    const Seen calm = fly(q, plan, rest, brake, m);
    const Vec3 both = calm.out_of_funnel + calm.at_owner;
    for (const Vec3& way : {calm.out_of_funnel, calm.at_owner,
                            both * (1 / std::max(length(both), 1e-9))}) {
        m.pilot_push = way * q.uncertainty;
        m.brake_push = way * q.brake_uncertainty;
        m.slip = way * q.slip;
        m.drift = way * q.drift;
        // An error about `axis` moves the shoe along `way`, as far as the arm lets it.
        const Vec3 axis = cross(calm.arm, way);
        const Quat then = rotation(q.owner.angular_velocity * calm.tight_time) *
                          q.owner.orientation;
        m.tilt = rotate(conjugate(then), axis * (q.tilt / std::max(length(axis), 1e-9)));
        all.push_back(m);
    }
}

// How the certificate is made to believe something better than the truth; to show that a wrong
// one would be found.
enum class Belief {
    Honest,
    LessUncertainty,   // three quarters of what the owner and the pilot may do
    NoTilt,            // the shoe is where it was ordered to be
    PromptPilot,       // the retreat never begins late
    NoSpin,            // the owner does not turn
    WiderFunnel,       // by a fifth, and as much deeper
    StrongerBrake,     // by a tenth
    BrakeAsPush,       // the body accelerates as hard as it brakes
    SteadyBrake,       // a pilot that brakes errs no more than one that pushes
};

inline RetreatQuery believing(RetreatQuery q, Belief belief) {
    switch (belief) {
        case Belief::Honest: break;
        case Belief::LessUncertainty: q.uncertainty *= 0.75; break;
        case Belief::NoTilt: q.tilt = 0; break;
        case Belief::PromptPilot: q.response = 0; break;
        case Belief::NoSpin: q.owner.angular_velocity = {}; break;
        case Belief::WiderFunnel:
            q.shape.funnel_radius *= 1.2;
            q.shape.funnel_depth *= 1.2;
            break;
        case Belief::StrongerBrake: q.brake *= 1.1; break;
        case Belief::BrakeAsPush: q.push = q.brake; break;
        case Belief::SteadyBrake: q.brake_uncertainty = 0; break;
    }
    return q;
}

struct Tally {
    int cases = 0;
    int certified = 0;
    int flights = 0;       // that began in one of the regions
    int left = 0;          // flights that were in neither region at some instant
    int not_outside = 0;   // flights that did not end outside
    int between = 0;       // of `left`: with a delay that is neither 0 nor the declared response
    int in_first = 0;      // of `left`: only within the first 50 ms
    double worst = infinity;  // m
    double nearest = infinity;  // m, least |worst| of the flights: how close the cases come
};

// One case: a plan under `belief`, then the largest uncertainty (up to five times the drawn one)
// under which the certificate still passes it, and the truth with all of that used up.
inline void judge_case(std::uint64_t seed, Belief belief, int mischief, Tally& tally) {
    Random random(seed);
    Case c = draw(random);
    ++tally.cases;
    const Vec3 rest = c.query.owner.velocity;
    const Retreat plan = plan_retreat(believing(c.ask(), belief));
    if (!plan.certified) {
        return;
    }
    ++tally.certified;
    const double brake = believing(c.ask(), belief).brake;
    const auto passes = [&](double uncertainty) {
        Case tried = c;
        tried.query.uncertainty = uncertainty;
        return check_retreat(believing(tried.ask(), belief), plan.coast, plan.retreat,
                             plan.retreat_time, rest, brake)
                .certified;
    };
    double low = c.query.uncertainty;
    double high = 5 * low;
    if (passes(high)) {
        low = high;
    } else {
        for (int k = 0; k < 14; ++k) {
            const double middle = 0.5 * (low + high);
            (passes(middle) ? low : high) = middle;
        }
    }
    c.query.uncertainty = low;
    const RetreatQuery truth = c.ask();
    std::vector<Mischief> all = draw_mischief(truth, random, mischief);
    aim_mischief(truth, plan, rest, c.query.brake, 0, all);
    if (truth.response > 0) {
        aim_mischief(truth, plan, rest, c.query.brake, truth.response, all);
        aim_mischief(truth, plan, rest, c.query.brake, random.unit() * truth.response, all);
    }
    for (const Mischief& how : all) {
        const Seen seen = fly(truth, plan, rest, c.query.brake, how);
        if (!seen.started_inside) {
            continue;  // nothing is claimed for a shoe that is out already: OffApproach
        }
        ++tally.flights;
        tally.worst = std::min(tally.worst, seen.worst);
        tally.nearest = std::min(tally.nearest, std::fabs(seen.worst));
        if (seen.worst < -1e-9) {
            ++tally.left;
            tally.between += how.delay > 0 && how.delay < truth.response;
            tally.in_first += seen.when < 0.05;
        }
        tally.not_outside += !seen.ended_outside;
    }
}

// The other limit: nobody does anything wrong, and the funnel is made narrower (by a factor for
// all of it) until the certificate only just passes. What is left between the certificate and the
// truth is then what it adds for the time between the instants it looks at.
inline void judge_calm_case(std::uint64_t seed, Tally& tally) {
    Random random(seed);
    Case c = draw(random);
    ++tally.cases;
    const Vec3 rest = c.query.owner.velocity;
    const Retreat plan = plan_retreat(c.ask());
    if (!plan.certified || plan.margin == infinity) {
        return;
    }
    c.query.uncertainty = 0;
    c.query.brake_uncertainty = 0;
    c.query.slip = 0;
    c.query.drift = 0;
    c.query.tilt = 0;
    c.query.response = 0;
    const auto narrowed = [&](double factor) {
        Case tried = c;
        tried.query.shape.funnel_radius *= factor;
        tried.query.shape.funnel_depth *= factor;
        tried.query.shape.funnel_slope *= factor;
        return tried;
    };
    const auto passes = [&](double factor) {
        return check_retreat(narrowed(factor).ask(), plan.coast, plan.retreat, plan.retreat_time,
                             rest, c.query.brake)
                .certified;
    };
    double low = 1;  // passes
    double high = 0;
    if (!passes(low)) {
        return;
    }
    ++tally.certified;
    for (int k = 0; k < 30; ++k) {
        const double middle = 0.5 * (low + high);
        (passes(middle) ? low : high) = middle;
    }
    const Case tight = narrowed(low);
    const Seen seen = fly(tight.ask(), plan, rest, c.query.brake, Mischief{}, 0.0005);
    ++tally.flights;
    tally.worst = std::min(tally.worst, seen.worst);
    tally.nearest = std::min(tally.nearest, std::fabs(seen.worst));
    // 1e-7 m: the truth turns the owner in steps of its own, which round.
    tally.left += seen.worst < -1e-7;
    tally.in_first += seen.worst < -1e-7 && seen.when < 0.05;
    tally.not_outside += !seen.ended_outside;
}

}  // namespace retreat_truth
