// Module "candidates": the fixed set of attainable manoeuvres. See candidates.h.
#include "candidates.h"

#include <cmath>

#include "detour.h"
#include "hashing.h"
#include "planning_limits.h"
#include "path.h"

namespace flightweave::detail {

namespace {

// Speeds (m/s) and unit-vector parts below this carry no usable direction.
constexpr double no_direction = 1e-6;

// m/s. Smallest speed the velocity terms of the cost are normalised by.
constexpr double cost_speed_floor = 0.5;

// 1 / sqrt(2) and 1 / sqrt(3) as literals: no run-time dependence on how a constant is folded.
constexpr double inv_sqrt2 = 0.70710678118654752440;
constexpr double inv_sqrt3 = 0.57735026918962576451;

// What all candidates of one agent toward one rest velocity have in common.
struct Common {
    const AgentView* me = nullptr;
    const AgentMemory* memory = nullptr;
    const Config* config = nullptr;
    Vec3 start_velocity{};  // m/s, where the commit begins (after the orders in flight)
    Vec3 heading{};         // unit(start velocity - rest velocity), or zero
    Vec3 rest{};            // m/s
    double dt = 0;
    double cruise = 0;      // m/s, cap on intent velocities relative to rest
    double cost_speed = 1;  // m/s, normalises the velocity terms of the cost
    double hold_time = 0;   // s, ordinary candidates
    Tick brake_tick = 0;    // ordinary candidates
    Vec3 wanted{};          // m/s^2, the attainable preferred acceleration (see base_cost)
};

Common make_common(const World& world, std::uint32_t agent, const Preference& preference,
                   Vec3 rest_velocity) {
    Common c;
    c.me = &world.agents[agent];
    c.memory = &world.memory[agent];
    c.config = world.config;
    c.rest = rest_velocity;
    c.dt = world.dt;

    std::array<Vec3, max_latency_ticks> in_flight{};
    const std::uint32_t latency = in_flight_orders(world, agent, in_flight);
    if (latency == 0) {
        c.start_velocity = c.me->velocity;
    } else {
        PlanStart start;
        start.position = c.me->position;
        start.velocity = c.me->velocity;
        start.in_flight = std::span<const Vec3>(in_flight.data(), latency);
        start.dt = world.dt;
        start.radius = c.me->radius;
        c.start_velocity = commit_start(start).velocity;
    }
    c.heading = normalized(c.start_velocity - rest_velocity);
    c.cruise = preference.cruise;
    // Velocity terms are judged against the speed the agent is asked to fly now, not against
    // its cruise speed: 1 m/s off the preference is a detail at 13 m/s and the whole of the
    // manoeuvre 3 m from a berth. Judged against cruise, every velocity near a berth costs
    // nothing next to a comfort term, and an agent overruns its berth at twice the arrival
    // speed for a few centimetres of comfort.
    const double wanted_speed = length(preference.velocity - rest_velocity);
    c.cost_speed = wanted_speed > cost_speed_floor ? wanted_speed : cost_speed_floor;
    const double grace = static_cast<double>(world.config->safety.order_grace_ticks);
    c.hold_time = grace * world.dt + c.me->planning.response_delay;
    c.brake_tick = world.tick + 1 + world.config->safety.order_grace_ticks;
    return c;
}

Vec3 attainable(const Common& c, Vec3 requested);

// `velocity` with its part relative to the rest velocity shortened to the cruise speed.
Vec3 cap_intent(const Common& c, Vec3 velocity) {
    const Vec3 relative = velocity - c.rest;
    const double speed = length(relative);
    if (speed > c.cruise && speed > 0) {
        return c.rest + relative * (c.cruise / speed);
    }
    return velocity;
}

// What is attainable of a requested acceleration: taken back to the speed cap, then
// shortened (never turned) to the planning share of the agent's ability along it. In that
// order: the speed limit can tilt an acceleration against the motion, where a body may
// have less, and shortening afterwards cannot bring the end speed back over the cap.
Vec3 attainable(const Common& c, Vec3 requested) {
    const Vec3 limited =
        limit_speed(requested, c.start_velocity, c.rest, c.me->planning.speed_cap, c.dt);
    return sustained_acceleration(*c.me->in, c.me->planning, *c.config, limited,
                                  c.start_velocity - c.rest, c.dt);
}

// Cost of a manoeuvre before any neighbour is looked at:
//   deviation of the intent from the preferred velocity
//   + effort: how far the acceleration is from the one the preference asks for
//   + change of intent since the last tick.
// Effort is measured from the (attainable) preferred acceleration, not from zero. Measured
// from zero it would charge the preferred manoeuvre for doing its job: with the default
// weights coasting would then be cheaper than accelerating whenever the velocity error is
// under sqrt(weight_effort / weight_deviation) of cruise (22 %), so nothing would reach
// cruise speed and arrivals would brake late. This way the preferred manoeuvre has the
// lowest base cost whenever the preference is steady, which is also what lets select() stop
// after one candidate in open space.
double base_cost(const Common& c, const Preference& preference, Vec3 acceleration,
                 Vec3 intent) {
    const Selection& s = c.config->selection;
    const double speed_squared = c.cost_speed * c.cost_speed;
    double cost = s.weight_deviation * length_squared(intent - preference.velocity) /
                  speed_squared;
    const double a = c.me->planning.acceleration;
    if (a > 0) {
        cost = cost + s.weight_effort * length_squared(acceleration - c.wanted) / (a * a);
    }
    if (c.memory->has_plan) {
        cost = cost + s.weight_change * length_squared(intent - c.memory->intent_velocity) /
                              speed_squared;
    }
    return cost;
}

// An ordinary candidate: clamped, with the usual hold and expiry.
void set_ordinary(const Common& c, const Preference& preference, Candidate& out,
                  Vec3 acceleration, Vec3 intent) {
    out.valid = true;
    out.acceleration = acceleration;
    out.intent_velocity = cap_intent(c, intent);
    out.rest_velocity = c.rest;
    out.brake_tick = c.brake_tick;
    out.hold_time = c.hold_time;
    out.base_cost = base_cost(c, preference, out.acceleration, out.intent_velocity);
}

std::uint32_t fill_tangents(const Common& c, const Preference& preference,
                            std::span<const TangentLimiter> limiters,
                            std::array<Candidate, max_candidates>& out) {
    std::uint32_t written = 0;
    for (std::uint32_t k = 0; k < 2; ++k) {
        Candidate& slot = out[candidate::tangent + k];
        slot = Candidate{};
        slot.index = static_cast<std::uint8_t>(candidate::tangent + k);
        if (k >= limiters.size()) {
            continue;
        }
        const TangentLimiter& limiter = limiters[k];
        Vec3 velocity = tangent_velocity(c.me->position, preference.velocity, limiter.position,
                                         limiter.velocity, limiter.distance, limiter.side);
        // The intent does not start on the tangent: it ramps there at the planning
        // acceleration. Against flying the tangent from the start, a linear ramp over
        // t = |dv| / a leaves the path displaced by -dv t / 2, and the part of that across
        // the direction of passing comes off the miss distance. Aim that much wider, so that
        // the path that is checked passes at the distance asked for. Two rounds settle it.
        const double ramp = c.me->planning.acceleration;
        if (ramp > 0) {
            for (int round = 0; round < 2; ++round) {
                const Vec3 change = velocity - c.start_velocity;
                const Vec3 along = normalized(velocity - limiter.velocity);
                const Vec3 across = change - along * dot(change, along);
                double lag = length(across) * length(change) / (2.0 * ramp);
                if (lag > limiter.distance) {
                    lag = limiter.distance;  // a turn this hard is not a tangent pass any more
                }
                velocity = tangent_velocity(c.me->position, preference.velocity, limiter.position,
                                            limiter.velocity, limiter.distance + lag,
                                            limiter.side);
            }
        }
        const double response = preference.response_time > 0 ? preference.response_time : 1.0;
        const Vec3 requested = (velocity - c.start_velocity) * (1.0 / response);
        set_ordinary(c, preference, slot, attainable(c, requested), velocity);
        ++written;
    }
    return written;
}

}  // namespace

Basis candidate_basis(Vec3 preferred_velocity, Vec3 velocity, Vec3 rest_velocity,
                      Vec3 lateral_axis, std::uint64_t seed, Id id) {
    Basis basis;
    const Vec3 wanted = preferred_velocity - rest_velocity;
    const Vec3 present = velocity - rest_velocity;
    if (length(wanted) > no_direction) {
        basis.e1 = normalized(wanted);
    } else if (length(present) > no_direction) {
        basis.e1 = normalized(present);
    } else {
        basis.e1 = normalized(lateral_axis);
        if (length_squared(basis.e1) == 0) {
            basis.e1 = hashed_unit_vector(seed, id, no_id, channel::lateral_axis);
        }
    }
    // e2: the lateral axis with its part along e1 removed (e1 is a unit vector).
    const Vec3 across = lateral_axis - basis.e1 * dot(lateral_axis, basis.e1);
    if (length(across) > no_direction) {
        basis.e2 = normalized(across);
    } else {
        basis.e2 = hashed_perpendicular(basis.e1, seed, id, no_id, channel::lateral_axis);
    }
    basis.e3 = cross(basis.e1, basis.e2);
    return basis;
}

Vec3 preferred_acceleration(const Preference& preference, Vec3 velocity, bool coasting) {
    // Coasting is decided (with its hysteresis) where the preference is built; a feedforward
    // still has to be followed, so it ends the coast here.
    if (coasting && preference.feedforward == Vec3{}) {
        return {};
    }
    const double response = preference.response_time > 0 ? preference.response_time : 1.0;
    return preference.feedforward + (preference.velocity - velocity) * (1.0 / response);
}

Vec3 tangent_velocity(Vec3 position, Vec3 preferred_velocity, Vec3 other_position,
                      Vec3 other_velocity, double distance, Vec3 side) {
    // Work in the frame of the other body: it stands still there and the keep-out is a sphere
    // of radius `distance` about it.
    const Vec3 relative = preferred_velocity - other_velocity;
    const double speed = length(relative);
    if (!(speed > 0)) {
        return preferred_velocity;
    }
    const Vec3 to_other = other_position - position;
    const double range = length(to_other);
    if (!(range > distance)) {
        // Already inside: straight out along the side.
        return other_velocity + side * speed;
    }
    const Vec3 normal = normalized(cross(to_other, side));
    if (length_squared(normal) == 0) {
        // The side points along the line of sight; there is no plane to turn in.
        return other_velocity + side * speed;
    }
    // n = unit(normal x to_other) is the part of `side` across the line of sight. The tangent
    // of the cone toward the side is c cos(theta) + n sin(theta), sin(theta) = distance/range.
    const Vec3 toward = to_other * (1.0 / range);
    const Vec3 across = normalized(cross(normal, to_other));
    const double sine = distance / range;
    const double cosine = std::sqrt(1.0 - sine * sine);
    const Vec3 direction = relative * (1.0 / speed);
    if (dot(direction, toward) <= cosine && dot(direction, across) >= 0) {
        // Outside the cone on the wanted side already: nothing to turn.
        return preferred_velocity;
    }
    return other_velocity + tangent_direction(to_other, distance, normal) * speed;
}

std::uint32_t in_flight_orders(const World& world, std::uint32_t agent,
                               std::array<Vec3, max_latency_ticks>& out) {
    return in_flight_schedule(world.memory[agent], world.tick,
                              world.agents[agent].planning.latency_ticks, out);
}

std::uint32_t add_tangent_candidates(const World& world, std::uint32_t agent,
                                     const Preference& preference, Vec3 rest_velocity,
                                     std::span<const TangentLimiter> limiters,
                                     std::array<Candidate, max_candidates>& out) {
    Common c = make_common(world, agent, preference, rest_velocity);
    c.wanted = attainable(
            c, preferred_acceleration(preference, c.start_velocity, c.memory->coasting));
    return fill_tangents(c, preference, limiters, out);
}

std::uint32_t generate_candidates(const World& world, std::uint32_t agent,
                                  const Preference& preference, Vec3 rest_velocity,
                                  std::span<const TangentLimiter> limiters,
                                  std::array<Candidate, max_candidates>& out) {
    for (std::size_t k = 0; k < out.size(); ++k) {
        out[k] = Candidate{};
        out[k].index = static_cast<std::uint8_t>(k);
    }

    Common c = make_common(world, agent, preference, rest_velocity);
    c.wanted = attainable(
            c, preferred_acceleration(preference, c.start_velocity, c.memory->coasting));
    const AgentView& me = *c.me;
    const AgentMemory& memory = *c.memory;
    const Selection& selection = world.config->selection;
    const double a = me.planning.acceleration;

    // hold: no acceleration of its own. It is certified as a ball riding the slot (hold_path)
    // and costs nothing, so it is taken whenever it is offered and clear.
    if (preference.wants_hold) {
        Candidate& hold = out[candidate::hold];
        hold.valid = true;
        hold.intent_velocity = me.target.velocity;
        hold.rest_velocity = rest_velocity;
        hold.brake_tick = c.brake_tick;
        hold.hold_time = c.hold_time;
        hold.base_cost = 0;
    }

    // preferred: close the velocity error.
    const Vec3 preferred = c.wanted;
    set_ordinary(c, preference, out[candidate::preferred], preferred, preference.velocity);

    // repeat: last tick's intent again, flown toward at the response rate. The acceleration is
    // derived from the intent and not copied from the last order: a copied acceleration of
    // zero (a coast inside the deadband) with an intent that the velocity has since drifted
    // away from is an announcement that is never flown, and it passes check N tick after tick
    // on the strength of it. Not after `keep`, whose own intent is a coast or a brake.
    if (memory.has_plan && memory.schedule_count > 0 &&
        memory.candidate_index != candidate::keep) {
        const double response = preference.response_time > 0 ? preference.response_time : 1.0;
        const Vec3 toward = (memory.intent_velocity - c.start_velocity) * (1.0 / response);
        set_ordinary(c, preference, out[candidate::repeat], attainable(c, toward),
                     memory.intent_velocity);
    }

    // coast.
    set_ordinary(c, preference, out[candidate::coast], Vec3{}, c.start_velocity);

    // brake: straight to the rest velocity, now. A Stop order: no hold, expires at once.
    // Its commit is the expiry branch itself, at the contingency brake, and like `keep` it
    // is not shortened to the planning share of the acceleration: the Stop order tells the
    // pilot to brake at fallback_brake from second 0, and with acceleration_fraction below
    // contingency_brake_fraction a shortened commit was a slower brake than the order's
    // (8.75e-4 m apart after one tick at 0.5 and 0.85). The contingency brake is a share of
    // the braking the body has against its motion in any attitude (planning_limits.h), and
    // braking towards the rest velocity cannot take the speed over its cap.
    {
        Candidate& brake = out[candidate::brake];
        const Vec3 requested = approach_acceleration(c.start_velocity, rest_velocity,
                                                     me.planning.contingency_brake, world.dt);
        set_ordinary(c, preference, brake, requested, rest_velocity);
        brake.hold_time = 0;
        brake.brake_tick = world.tick;
    }

    // keep: the remainder of the last certified plan, to ITS rest velocity. Nothing is
    // clamped here: the path that was certified is the path that is flown, with the brake
    // the body still has (memory.fallback_brake, limited by step() before this).
    if (memory.has_plan) {
        Candidate& keep = out[candidate::keep];
        keep.valid = true;
        keep.rest_velocity = memory.rest_velocity;
        keep.brake_tick = memory.brake_tick;
        // In ticks of issue: an order issued at or after brake_tick arrives when the old one
        // has run out, so it is the brake itself.
        const bool braking = memory.order == OrderKind::Stop || world.tick >= memory.brake_tick;
        if (braking) {
            keep.acceleration = approach_acceleration(c.start_velocity, memory.rest_velocity,
                                                      memory.fallback_brake, world.dt);
            keep.hold_time = 0;
        } else {
            // Coast until the old order would have expired. Time from the end of this commit
            // to that brake (the body brakes at plan_brake_tick, which counts the ticks the
            // old order took to arrive, as commit_end counts those this one takes):
            const Tick brake_tick = plan_brake_tick(memory);
            const double until_brake =
                    static_cast<double>(brake_tick > world.tick ? brake_tick - world.tick : 0) *
                            world.dt +
                    memory.response_delay;
            const double commit_end =
                    static_cast<double>(me.planning.latency_ticks + 1) * world.dt;
            keep.acceleration = Vec3{};
            keep.hold_time = until_brake > commit_end ? until_brake - commit_end : 0.0;
        }
        // Its intent is what it really flies, a coast or a brake, and so is its cost. Carrying
        // last tick's intent instead would let an agent "intend" a way out tick after tick,
        // pass check N on the strength of it, and never fly it: the cheapest candidate of
        // all, until the way out no longer exists.
        keep.intent_velocity = braking ? memory.rest_velocity : c.start_velocity;
        keep.base_cost = base_cost(c, preference, keep.acceleration, keep.intent_velocity);
    }

    // tangent: analytic ways round whatever limits the preferred manoeuvre.
    fill_tangents(c, preference, limiters, out);

    const Basis basis = candidate_basis(preference.velocity, c.start_velocity, rest_velocity,
                                        memory.lateral_axis, world.seed, me.in->id);

    // nudge: the (attainable) preferred acceleration pushed sideways. Order: +e2, +e3, -e2,
    // -e3, then the diagonals (+e2+e3), (+e2-e3), (-e2+e3), (-e2-e3).
    {
        const Vec3 e2 = basis.e2;
        const Vec3 e3 = basis.e3;
        const std::array<Vec3, 8> directions{
                e2,
                e3,
                -e2,
                -e3,
                (e2 + e3) * inv_sqrt2,
                (e2 - e3) * inv_sqrt2,
                (e3 - e2) * inv_sqrt2,
                (-e2 - e3) * inv_sqrt2,
        };
        const double size = selection.nudge_fraction * a;
        for (std::size_t k = 0; k < directions.size(); ++k) {
            const Vec3 nudge = directions[k] * size;
            set_ordinary(c, preference, out[candidate::nudge + k], attainable(c, preferred + nudge),
                         preference.velocity + nudge * selection.intent_time);
        }
    }

    // axis: full planning acceleration along +e1, -e1, +e2, -e2, +e3, -e3.
    {
        const std::array<Vec3, 6> directions{basis.e1, -basis.e1, basis.e2,
                                             -basis.e2, basis.e3, -basis.e3};
        for (std::size_t k = 0; k < directions.size(); ++k) {
            const Vec3 acceleration = attainable(c, directions[k] * a);
            set_ordinary(c, preference, out[candidate::axis + k], acceleration,
                         c.start_velocity + acceleration * selection.intent_time);
        }
    }

    // corner: (+-e1 +-e2 +-e3) / sqrt(3); bit 2 of k negates e1, bit 1 e2, bit 0 e3.
    for (std::size_t k = 0; k < 8; ++k) {
        const Vec3 direction = ((k & 4u) != 0 ? -basis.e1 : basis.e1) +
                               ((k & 2u) != 0 ? -basis.e2 : basis.e2) +
                               ((k & 1u) != 0 ? -basis.e3 : basis.e3);
        const Vec3 acceleration = attainable(c, direction * (inv_sqrt3 * a));
        set_ordinary(c, preference, out[candidate::corner + k], acceleration,
                     c.start_velocity + acceleration * selection.intent_time);
    }

    std::uint32_t count = 0;
    for (std::size_t k = 0; k < candidate::count; ++k) {
        if (out[k].valid) {
            ++count;
        }
    }
    return count;
}

}  // namespace flightweave::detail
