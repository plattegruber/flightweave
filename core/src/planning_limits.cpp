// Module "limits": what an agent can really do. See limits.h.
//
// Every value returned here is at most what Ability promises, times the scale in force.
#include "planning_limits.h"

#include <cmath>

namespace flightweave::detail {

namespace {

double clamp(double value, double low, double high) {
    return value < low ? low : (value > high ? high : value);
}

// base^exponent by squaring: multiplications only, and exactly `base` for exponent 1, so a
// run that never skips a tick recovers by one plain multiplication per tick.
double power(double base, std::uint64_t exponent) {
    double result = 1.0;
    double square = base;
    while (exponent != 0) {
        if ((exponent & 1U) != 0) {
            result *= square;
        }
        exponent >>= 1U;
        if (exponent != 0) {
            square *= square;
        }
    }
    return result;
}

// How many of the last `elapsed` ticks, ending with `tick`, lie at least `delay` seconds
// after `since`: ticks t in (tick - elapsed, tick] with (t - since) * dt >= delay.
std::uint64_t ticks_past_delay(Tick tick, Tick since, std::uint32_t elapsed, double delay,
                               double dt) {
    if (tick < since || !(dt > 0)) {
        return 0;
    }
    const std::uint64_t age = tick - since;
    if (!(static_cast<double>(age) * dt >= delay)) {
        return 0;
    }
    // The smallest age that qualifies. delay / dt <= age here, so the cast is in range; the
    // two loops only correct the rounding of the quotient and run a step or two.
    const double quotient = delay / dt;
    std::uint64_t first = quotient > 0 ? static_cast<std::uint64_t>(quotient) : 0;
    if (first > age) {
        first = age;
    }
    while (first > 0 && static_cast<double>(first - 1) * dt >= delay) {
        --first;
    }
    while (first < age && static_cast<double>(first) * dt < delay) {
        ++first;
    }
    const std::uint64_t qualifying = age - first + 1;
    return qualifying < elapsed ? qualifying : elapsed;
}

// A Hold plan has no scheduled acceleration: the pilot closes its own position loop there. Nor
// does what a body achieves under an Approach order say anything about its authority: the pilot
// follows the socket, and what pushes the body is learnt as the bias of the docking.
bool closes_its_own_loop(OrderKind order) {
    return order == OrderKind::Hold || order == OrderKind::Approach;
}

// The acceleration the committed plan asked for over the period that has just ended, if it
// was a scheduled one.
bool last_ordered(const AgentMemory& memory, Tick tick, Vec3& ordered) {
    if (!memory.has_plan || closes_its_own_loop(memory.order) || tick <= memory.plan_tick) {
        return false;
    }
    const std::uint64_t period = tick - 1 - memory.plan_tick;
    const std::size_t count = memory.schedule_count < memory.schedule.size()
                                      ? memory.schedule_count
                                      : memory.schedule.size();
    if (period >= count) {
        return false;  // past the schedule: holding a velocity or braking out
    }
    ordered = memory.schedule[static_cast<std::size_t>(period)];
    return true;
}

}  // namespace

bool update_authority(const AgentView& agent, AgentMemory& memory, const Config& config,
                      Tick tick, std::uint32_t elapsed_ticks, double dt) {
    const Agent& in = *agent.in;
    const Authority& policy = config.authority;
    const double floor = clamp(policy.floor, 0.0, 1.0);
    // Config may change between ticks: keep the remembered scale inside today's range.
    double scale = clamp(memory.authority_scale, floor, 1.0);

    // Realised against planned position. Only a plan issued exactly one tick ago predicts
    // this instant. A Hold plan is excluded: its planned position is the slot itself, and
    // the pilot is allowed the hold allowance around it, which is larger than this test. So is an
    // Approach plan.
    double tracking_error = 0;
    if (memory.has_plan && !closes_its_own_loop(memory.order) && memory.plan_tick + 1 == tick) {
        tracking_error = length(agent.position - memory.planned_position);
    }
    memory.tracking_error = tracking_error;

    bool derate = in.feedback.status == PilotStatus::Saturated;
    Vec3 ordered{};
    if (last_ordered(memory, tick, ordered)) {
        const double planning = config.safety.acceleration_fraction *
                                in.ability.max_acceleration * in.ability.authority * scale;
        // The run of orders this one belongs to (planning_limits.h). The period that just
        // ended began at tick - 1.
        const double band = 0.1 * (1.0 - clamp(policy.achieved_fraction, 0.0, 1.0)) * planning;
        if (!memory.settling || memory.settled_tick >= tick ||
            !(length(ordered - memory.settled_order) <= band)) {
            memory.settling = true;
            memory.settled_order = ordered;
            memory.settled_tick = tick - 1;
        }
        const double steady_for = static_cast<double>(tick - 1 - memory.settled_tick) * dt;
        const bool settled = steady_for >= in.ability.response_time - 1e-9;
        if (!derate && settled && in.feedback.has_achieved_acceleration) {
            // Small orders are not judged: the ratio is noise there.
            const double asked = length(ordered);
            const double achieved = length(in.feedback.achieved_acceleration);
            derate = asked > 0.2 * planning && achieved < policy.achieved_fraction * asked;
        }
    } else {
        memory.settling = false;  // a Hold, or nothing ordered: the next order starts a run
    }
    if (!derate) {
        // Never on less than tracking_floor: a tolerance of zero is in range, and the
        // rounding of a pilot that tracks exactly is not an error of the pilot.
        const double allowed = config.safety.tracking_tolerance / 2.0;
        derate = tracking_error > (allowed > tracking_floor ? allowed : tracking_floor);
    }

    if (derate) {
        scale = scale * policy.derate;
        if (scale < floor) {
            scale = floor;
        }
        memory.authority_scale = scale;
        memory.derated = true;
        memory.derated_tick = tick;
        return true;
    }

    if (scale < 1.0 && policy.recovery_rate > 1.0) {
        const std::uint64_t ticks = ticks_past_delay(tick, memory.derated_tick, elapsed_ticks,
                                                     policy.recovery_delay, dt);
        if (ticks > 0) {
            scale = scale * power(policy.recovery_rate, ticks);
            if (!(scale < 1.0)) {
                scale = 1.0;
            }
        }
    }
    memory.authority_scale = scale;
    return false;
}

Planning planning_limits(const Agent& agent, const AgentMemory& memory, const Config& config,
                         double dt, double snapshot_age, Vec3 velocity_relative_to_rest) {
    const Ability& ability = agent.ability;
    const Safety& safety = config.safety;
    const double floor = clamp(config.authority.floor, 0.0, 1.0);
    const double remembered = clamp(memory.authority_scale, floor, 1.0);
    const double scale = clamp(ability.authority, 0.0, 1.0) * remembered;

    Planning planning{};
    planning.scale = scale;
    planning.speed_cap = safety.speed_fraction * ability.max_speed * scale;
    planning.acceleration = safety.acceleration_fraction * ability.max_acceleration * scale;
    // The expiry brake has one magnitude and acts against whatever the velocity is when the
    // order runs out. With a body-axis box that is only attainable in every direction if it
    // fits inside the box: the smallest face bounds it.
    double braking = ability.max_braking;
    if (ability.has_axis_limits) {
        const double faces[6] = {ability.axis_positive.x, ability.axis_positive.y,
                                 ability.axis_positive.z, ability.axis_negative.x,
                                 ability.axis_negative.y, ability.axis_negative.z};
        for (const double face : faces) {
            if (face < braking) {
                braking = face;
            }
        }
    }
    planning.contingency_brake = safety.contingency_brake_fraction * braking * scale;

    if (agent.feedback.has_stopping_distance && agent.feedback.stopping_distance > 0) {
        // A stop from speed v over distance d is a mean deceleration of v^2 / (2 d). If the
        // pilot shows less than is planned, plan with what it shows: the contingency then
        // needs at least the distance the pilot says it needs.
        // Near rest both v^2 and d vanish and the ratio is noise, so the result is never
        // taken below what the authority floor would leave. That also keeps the brake
        // positive, which every brake-out time (speed / brake) relies on.
        const double shown = length_squared(velocity_relative_to_rest) /
                             (2.0 * agent.feedback.stopping_distance);
        const double least = safety.contingency_brake_fraction * braking *
                             clamp(ability.authority, 0.0, 1.0) * floor;
        double limited = planning.contingency_brake;
        if (shown < limited) {
            limited = shown;
        }
        if (limited < least) {
            limited = least;
        }
        if (limited < planning.contingency_brake) {
            planning.contingency_brake = limited;
        }
    }

    // (The box is in it already: contingency_brake fits inside its smallest face.)
    planning.retreat_push = safety.contingency_brake_fraction * ability.max_acceleration * scale;
    if (planning.contingency_brake < planning.retreat_push) {
        planning.retreat_push = planning.contingency_brake;
    }

    // The arrival curve uses the same (possibly reduced) braking, at its own fraction.
    planning.arrival_brake =
            safety.contingency_brake_fraction > 0
                    ? safety.arrival_brake_fraction *
                              (planning.contingency_brake / safety.contingency_brake_fraction)
                    : 0.0;

    // Whole ticks of delay, rounded up. The tolerance keeps a latency that is a whole number
    // of periods (0.15 s at 0.05 s) from gaining a tick through the rounding of the quotient.
    std::uint32_t latency = 0;
    if (dt > 0) {
        const double periods = (ability.command_latency + snapshot_age) / dt - 1e-9;
        if (periods > 0) {
            const double limit = static_cast<double>(max_latency_ticks);
            if (periods >= limit) {
                latency = static_cast<std::uint32_t>(max_latency_ticks);  // validated; a guard
            } else {
                latency = static_cast<std::uint32_t>(periods);
                if (static_cast<double>(latency) < periods) {
                    ++latency;
                }
            }
        }
    }
    planning.latency_ticks = latency;
    planning.response_delay = ability.response_time;
    return planning;
}

double attainable_acceleration(const Agent& agent, double scale, Vec3 direction, Vec3 heading) {
    const Ability& ability = agent.ability;
    const Vec3 d = normalized(direction);
    if (d == Vec3{} || !(scale > 0)) {
        return 0.0;
    }
    const double forward = ability.max_acceleration * scale;
    const double braking = ability.max_braking * scale;
    if (!(forward > 0) || !(braking > 0)) {
        return 0.0;
    }

    // Half an ellipsoid of revolution about the heading: `forward` in every direction that
    // does not oppose the motion, `braking` straight against it, and for a direction with
    // cosine c < 0 to the heading the radius r of the ellipse
    //   (r c / braking)^2 + (r^2 (1 - c^2)) / forward^2 = 1.
    double limit = forward;
    const Vec3 h = normalized(heading);
    const double c = clamp(dot(d, h), -1.0, 1.0);
    if (c < 0) {
        const double along = c / braking;
        limit = 1.0 / std::sqrt(along * along + (1.0 - c * c) / (forward * forward));
    }

    if (ability.has_axis_limits) {
        // The request in body axes must stay inside the box: along each axis the component
        // t * b_i may not pass the face on its side, so t <= face_i / |b_i|.
        const Vec3 b = rotate(conjugate(agent.orientation), d);
        const double components[3] = {b.x, b.y, b.z};
        const double positive[3] = {ability.axis_positive.x, ability.axis_positive.y,
                                    ability.axis_positive.z};
        const double negative[3] = {ability.axis_negative.x, ability.axis_negative.y,
                                    ability.axis_negative.z};
        for (int i = 0; i < 3; ++i) {
            double reach = infinity;
            if (components[i] > 0) {
                reach = positive[i] * scale / components[i];
            } else if (components[i] < 0) {
                reach = negative[i] * scale / -components[i];
            }
            if (reach < limit) {
                limit = reach;
            }
        }
    }
    return limit > 0 ? limit : 0.0;
}

Vec3 clamp_acceleration(const Agent& agent, const Planning& planning, const Config& config,
                        Vec3 acceleration, Vec3 heading) {
    const double size = length(acceleration);
    if (!(size > 0) || !is_finite(size)) {
        return {};
    }
    const double limit = config.safety.acceleration_fraction *
                         attainable_acceleration(agent, planning.scale, acceleration, heading);
    if (size <= limit) {
        return acceleration;
    }
    // Shortened along its own direction, never turned.
    return acceleration * (limit / size);
}

Vec3 sustained_acceleration(const Agent& agent, const Planning& planning, const Config& config,
                            Vec3 acceleration, Vec3 relative_velocity, double dt) {
    const Vec3 clamped = clamp_acceleration(agent, planning, config, acceleration,
                                            normalized(relative_velocity));
    const double fraction = config.safety.acceleration_fraction;
    const double size = length(clamped);
    // Not above what the body has in a direction that does not oppose its motion: nothing
    // a change of heading could take away. This is every request of a body that does not
    // brake harder than it accelerates.
    const double forward = fraction * agent.ability.max_acceleration * planning.scale;
    if (!(size > forward) || !(dt > 0)) {
        return clamped;
    }
    const Vec3 direction = clamped * (1.0 / size);
    const double speed = length(relative_velocity);
    // Can `rate` along `direction` be kept up to the end of the period?
    const auto lasting = [&](double rate) {
        const Vec3 end = relative_velocity + direction * (rate * dt);
        if (length(end) <= 1e-9 * speed) {
            return true;  // at rest exactly at the end: it braked all the way
        }
        return rate <= fraction * attainable_acceleration(agent, planning.scale, direction, end);
    };
    if (lasting(size)) {
        return clamped;
    }
    // `forward` lasts whatever the heading does unless the box forbids it, and the box was
    // applied by the clamp already; `size` does not last.
    double low = forward;
    double high = size;
    for (int k = 0; k < 20; ++k) {
        const double middle = 0.5 * (low + high);
        if (lasting(middle)) {
            low = middle;
        } else {
            high = middle;
        }
    }
    return direction * low;
}

Vec3 limit_speed(Vec3 acceleration, Vec3 velocity, Vec3 rest_velocity, double speed_cap,
                 double dt) {
    if (!(dt > 0)) {
        return acceleration;
    }
    // Relative to the rest velocity: u now, u1 after one period of `acceleration`.
    const Vec3 u = velocity - rest_velocity;
    const Vec3 u1 = u + acceleration * dt;
    const double speed = length(u);
    const double next = length(u1);
    // Already above the cap, the present speed is the bound: keep or lower, never raise.
    const double bound = speed > speed_cap ? speed : speed_cap;
    if (next <= bound) {
        return acceleration;
    }
    // u1 lies outside the ball |u| <= bound and u inside it. Take the end velocity back to
    // the surface along its own radius: exactly the excess speed is removed and the part of
    // the change that turns the velocity is kept, so an agent at the cap can still steer.
    // Projection onto a ball is a contraction that leaves u where it is, so the returned
    // acceleration is never larger than the one given. For a request across the velocity it
    // comes out tilted against the motion by about |a| dt / (2 bound), a fraction of a
    // degree; a caller with direction-dependent limits should clamp after this, not before
    // (shortening afterwards cannot bring the speed back over the bound).
    const Vec3 capped = u1 * (bound / next);
    return (capped - u) * (1.0 / dt);
}

bool limit_plan_brake(const Planning& planning, AgentMemory& memory) {
    if (!memory.has_plan || !(memory.fallback_brake > planning.contingency_brake)) {
        return false;
    }
    memory.fallback_brake = planning.contingency_brake;
    return true;
}

bool limit_plan_retreat(const Planning& planning, DockMemory& memory) {
    bool shortened = false;
    for (Vec3* acceleration : {&memory.coast_acceleration, &memory.retreat_acceleration}) {
        const double size = length(*acceleration);
        // A plan is as strong as this to rounding.
        if (size > planning.retreat_push * (1.0 + 1e-9)) {
            *acceleration = *acceleration * (planning.retreat_push / size);
            shortened = true;
        }
    }
    return shortened;
}

}  // namespace flightweave::detail
