// Module "travel", release B: the arrival estimate of assign(). Contracts are in travel.h.
#include "travel.h"

#include <cmath>

#include "arrival.h"
#include "flightweave/pilot.h"
#include "flightweave/style.h"
#include "planning_limits.h"
#include "socket.h"

namespace flightweave::detail {

namespace {

double least_of(double a, double b) { return b < a ? b : a; }
double most_of(double a, double b) { return b > a ? b : a; }

// The angle in [0, pi / 2] with this sine and cosine. sin(x / 2) = sin x / sqrt(2 (1 + cos x)),
// four times: then x / 16 < 0.1, and the arcsine's series is short by less than 1e-12.
double quarter_turn_angle(double sine, double cosine) {
    double s = sine;
    double c = cosine;
    for (int k = 0; k < 4; ++k) {
        const double root = std::sqrt(2.0 * (1.0 + c));
        s = s / root;
        c = 0.5 * root;  // cos(x / 2) = sqrt((1 + cos x) / 2)
    }
    const double q = s * s;
    const double series =
            1.0 + q * (1.0 / 6.0 + q * (3.0 / 40.0 + q * (15.0 / 336.0 + q * 105.0 / 3456.0)));
    return 16.0 * s * series;
}

struct Way {
    double length = 0;  // m
    Vec3 heading{};     // unit, the way it sets out; zero if it has no length
};

Way find_way(Vec3 from, Vec3 to, Vec3 center, double radius) {
    const Vec3 a = from - center;
    const Vec3 b = to - center;
    const Vec3 leg = to - from;
    const double straight = length(leg);
    Way way{straight, normalized(leg)};
    const double da = length(a);
    const double db = length(b);
    const double r = least_of(radius, least_of(da, db));
    if (!(r > 0.0) || !(straight > 0.0)) return way;
    // The nearest point of the leg: an end, and then no end is inside, or in between.
    const double back = -dot(a, way.heading);
    if (!(back > 0.0) || !(back < straight)) return way;
    const double miss2 = length_squared(a) - back * back;
    if (miss2 >= r * r) return way;
    const Vec3 ua = a * (1.0 / da);
    const Vec3 ub = b * (1.0 / db);
    const double half = least_of(0.5 * length(ua - ub), 1.0);
    const double between =
            2.0 * quarter_turn_angle(half, std::sqrt((1.0 - half) * (1.0 + half)));
    const double ta = std::sqrt((da - r) * (da + r));
    const double tb = std::sqrt((db - r) * (db + r));
    const double arc = between - quarter_turn_angle(ta / da, r / da) -
                       quarter_turn_angle(tb / db, r / db);
    const double round = ta + tb + r * most_of(arc, 0.0);
    way.length = most_of(round, straight);
    // Out along the tangent, in the plane of both ends. Dead opposite there is no such plane; any
    // one will do for an estimate, and the speed towards the centre then counts for nothing.
    const Vec3 side = normalized(leg - ua * dot(leg, ua));
    way.heading = side * (r / da) - ua * (ta / da);
    return way;
}

// Along a curve s(d) = sqrt(2 b d + (b T)^2) - b T, at `speed` at most, to where it falls to
// `end_speed`.
double time_on_curve(double distance, double speed, double brake, double settle_time,
                     double end_speed) {
    const double top = least_of(speed, arrival_speed(distance, brake, settle_time));
    if (!(top > 0.0)) return 0.0;
    const double curve = top * top / (2.0 * brake) + settle_time * top;
    double seconds = most_of(distance - curve, 0.0) / top;
    if (top > end_speed) {
        seconds += (top - end_speed) / brake + settle_time * natural_log(top / end_speed);
    }
    return seconds;
}

// transit_time() for along >= 0 and nothing across.
double time_ahead(double distance, double along, const TransitLimits& limits) {
    const double a = limits.acceleration;
    const double b = limits.brake;
    // The largest speed from which the distance suffices: ramp and curve share it.
    const double most = arrival_speed(distance + along * along / (2.0 * a), a * b / (a + b),
                                      limits.response_time);
    const double top = most_of(least_of(limits.cruise, most), along);
    const double ramp = limits.ramp_time * least_of(1.0, (top - along) / (a * limits.ramp_time));
    const double covered = (top * top - along * along) / (2.0 * a);
    return (top - along) / a + 0.5 * ramp +
           time_on_curve(most_of(distance - covered, 0.0), top, b, limits.response_time,
                         limits.end_speed);
}

}  // namespace

double way_round(Vec3 from, Vec3 to, Vec3 center, double radius) {
    return find_way(from, to, center, radius).length;
}

double transit_time(double distance, double along, double across, const TransitLimits& limits) {
    const double a = limits.acceleration;
    const double b = limits.brake;
    if (!(a > 0.0) || !(b > 0.0) || !(limits.cruise > 0.0)) return infinity;
    double seconds = across / (2.0 * a);
    if (along < 0.0) {
        seconds += -along / a;
        distance += along * along / (2.0 * a);
        along = 0.0;
    }
    // Braking from here on, it would meet the arrival curve d = s^2 / (2 b) + T s at this speed.
    const double meeting = (distance - along * along / (2.0 * b)) / most_of(limits.response_time,
                                                                            1e-9);
    if (meeting < along && meeting < limits.cruise) {
        // Too fast for the curve. Not above 0: it stops beyond the place and comes back.
        const double onto = most_of(meeting, 0.0);
        seconds += (along - onto) / b;
        if (meeting < 0.0) {
            return seconds + time_ahead(along * along / (2.0 * b) - distance, 0.0, limits);
        }
        return seconds + time_on_curve(distance - (along * along - onto * onto) / (2.0 * b), onto,
                                       b, limits.response_time, limits.end_speed);
    }
    if (along > limits.cruise) {
        // Faster than it would choose to fly: it slows down first, and has room for that.
        seconds += (along - limits.cruise) / b;
        distance -= (along * along - limits.cruise * limits.cruise) / (2.0 * b);
        along = limits.cruise;
    }
    return seconds + time_ahead(distance, along, limits);
}

double natural_log(double x) {
    if (!(x > 1e-6)) x = 1e-6;
    double halvings = 0.0;
    while (x >= 2.0) {
        x *= 0.5;
        halvings += 1.0;
    }
    while (x < 1.0) {
        x *= 2.0;
        halvings -= 1.0;
    }
    const double z = (x - 1.0) / (x + 1.0);  // [0, 1/3)
    const double q = z * z;
    double series = 1.0 / 21.0;
    for (int k = 19; k > 0; k -= 2) series = series * q + 1.0 / static_cast<double>(k);
    constexpr double ln2 = 0.693147180559945309417;
    return halvings * ln2 + 2.0 * z * series;
}

double arrival_alone(const Agent& agent, const Socket& socket, const Contact& owner,
                     double full_radius, const DockMemory* memory, const Config& config,
                     double cruise_speed, double dt) {
    const Ability& ability = agent.ability;
    if (!(ability.turn_rate > 0.0) || !(ability.turn_acceleration > 0.0)) return infinity;
    const DockingPolicy& policy = config.docking;
    const SocketShape shape = shape_of_socket(socket);
    const Vec3 seat = seat_origin(shape, agent.control_point);
    const RigidState body = advance_rigid(
            {owner.position, owner.velocity, owner.orientation, owner.angular_velocity},
            owner.age);
    const double spin = length(body.angular_velocity);

    Planning planning;
    {
        // What the ability promises. A pilot's stopping distance is a measurement, and at low
        // speed mostly noise: planned with, not estimated with.
        const AgentMemory blank;
        if (agent.feedback.has_stopping_distance) {
            Agent plain = agent;
            plain.feedback = Feedback{};
            planning = planning_limits(plain, blank, config, dt, 0.0, Vec3{});
        } else {
            planning = planning_limits(agent, blank, config, dt, 0.0, Vec3{});
        }
    }
    if (!(planning.speed_cap > 0.0) || !(planning.acceleration > 0.0) ||
        !(planning.arrival_brake > 0.0)) {
        return infinity;
    }

    // The way in: the braking curve of approach_law, whose settle time is 1 / k.
    const bool same = memory != nullptr && memory->socket == socket.id;
    const bool inside = same && (memory->stage == DockStage::Inside ||
                                 memory->stage == DockStage::Leaving);
    const double speed_gain = least_of(policy.speed_gain, 0.5 / dt);
    const double settle = 1.0 / least_of(policy.position_gain, 0.5 * speed_gain);
    // The lower speed entry_test() found counts only for one that is in: known for the one socket
    // it is sent to and for no other, it made every other look better, for ever.
    const double closing = inside && memory->approach_speed > 0.0
                                   ? least_of(memory->approach_speed, socket.approach_speed)
                                   : socket.approach_speed;
    const double closing_brake = policy.approach_brake_fraction * planning.acceleration;
    const auto way_in = [&](double depth) {
        return time_on_curve(most_of(depth, 0.0), closing, closing_brake, settle,
                             socket.capture.speed);
    };
    if (inside) {
        const Vec3 shoe = agent.position + rotate(agent.orientation, agent.control_point);
        const Vec3 local = rotate(conjugate(body.orientation), shoe - body.position);
        const double depth = dot(local - shape.position, shape.axis);
        return way_in(depth) + (memory->ready ? 0.0 : socket.capture.hold_time);
    }

    // What step() would refuse, in the words of resolve_docks (dock.h).
    if (dot(seat, shape.axis) < 0.0) return infinity;
    if (spin > policy.turn_share * ability.turn_rate) return infinity;
    const double spheres = full_radius + agent.proxy.radius;
    const double keep_out = spheres + config.safety.min_surface_gap +
                            config.safety.tracking_tolerance + owner.margin;
    const double depth = socket.staging > 0.0
                                 ? socket.staging
                                 : depth_at_distance(shape, seat, spheres + policy.staging_gap);
    const Vec3 staging = seat + shape.axis * depth;
    const double reach = length(staging);
    if (spin * spin * reach > policy.station_share * planning.acceleration ||
        spin * reach > policy.station_share * planning.speed_cap) {
        return infinity;
    }
    if (socket.staging > 0.0 &&
        reach < keep_out + config.selection.comfort_margin + 0.1 * spin * keep_out) {
        return infinity;
    }

    TransitLimits limits;
    limits.acceleration = planning.acceleration;
    limits.brake = planning.arrival_brake;
    limits.response_time = 1.0 / Style{}.stiffness;  // a docking has no group's style
    limits.end_speed = policy.entry_speed;
    const double fastest = least_of(cruise_speed, planning.speed_cap);
    const Vec3 relative = agent.velocity - body.velocity;
    const double speed = length(relative);
    // In axes that move with the owner, and to where the station is now.
    const Way way = find_way(agent.position - body.position, rotate(body.orientation, staging),
                             Vec3{}, keep_out);
    const double along = dot(relative, way.heading);
    const double across2 = speed * speed - along * along;
    // The leg cap, as step() has it, on top of the speed of the station itself. Never below what
    // it flies already, or the estimate would jump whenever the way gets shorter.
    const double leg = leg_speed_cap(way.length, limits.brake, config.routing.brake_leg_fraction) +
                       spin * reach;
    limits.cruise = least_of(fastest, most_of(most_of(leg, along), limits.end_speed));
    const double transit =
            transit_time(way.length, along, across2 > 0.0 ? std::sqrt(across2) : 0.0, limits);

    const Quat docked = body.orientation * shape.orientation;
    const Quat off = agent.orientation * conjugate(docked);
    const double sine = std::sqrt(off.x * off.x + off.y * off.y + off.z * off.z);
    const double turn = 2.0 * quarter_turn_angle(least_of(sine, 1.0), off.w < 0.0 ? -off.w : off.w);
    const double align = most_of(turn / ability.turn_rate - transit, 0.0);
    return transit + align + 1.0 / speed_gain + way_in(depth) + socket.capture.hold_time;
}

}  // namespace flightweave::detail
