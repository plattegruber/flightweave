// Module "path": predicted motions as piecewise constant acceleration. See path.h.
//
// Everything here is closed-form kinematics of a point mass:
//
//     p(t) = p0 + v0 t + a t^2 / 2,      v(t) = v0 + a t
//
// per segment, with + - * / and sqrt only. A path never stores a state it could recompute;
// state_at() walks the segments from t = 0 every time, so two evaluations at the same time
// give the same bits wherever they are made (sweep.cpp relies on that for exact symmetry).
#include "path.h"

namespace flightweave::detail {
namespace {

// State after `t` seconds of constant acceleration.
PathState advance(const PathState& from, Vec3 acceleration, double t) {
    return {from.position + from.velocity * t + acceleration * (0.5 * t * t),
            from.velocity + acceleration * t};
}

// Appends the straight run from `velocity` to `target` at `rate` and returns the velocity
// the path then has. The segment lasts |difference| / rate and its acceleration is the
// difference divided by that duration, so that v + a T lands on the target to rounding
// (a unit vector times the rate would be one rounding further away). Nothing is appended
// when there is no difference or no rate.
Vec3 append_run(Path& path, Vec3 velocity, Vec3 target, double rate) {
    const Vec3 difference = target - velocity;
    const double size = length(difference);
    if (!(size > 0.0) || !(rate > 0.0)) {
        return velocity;
    }
    const double duration = size / rate;
    if (!(duration > 0.0) || !is_finite(duration)) {
        return velocity;
    }
    const Vec3 acceleration = difference * (1.0 / duration);
    if (!append(path, duration, acceleration)) {
        return velocity;
    }
    return velocity + acceleration * duration;
}

// The common start of contingency and intent: the orders in flight, then the commit.
// Returns the velocity at the end of the commit.
Vec3 begin_plan(Path& path, const PlanStart& start, Vec3 acceleration) {
    path.position = start.position;
    path.velocity = start.velocity;
    path.radius = start.radius;
    Vec3 velocity = start.velocity;
    if (start.dt > 0.0) {
        for (const Vec3& earlier : start.in_flight) {
            if (append(path, start.dt, earlier)) {
                velocity = velocity + earlier * start.dt;
            }
        }
        if (append(path, start.dt, acceleration)) {
            velocity = velocity + acceleration * start.dt;
        }
    }
    return velocity;
}

// The end of an intent (IntentStop in path.h): hold `velocity`, the velocity the path has at
// its present end, for as long as leaves room to brake to the target's velocity inside the
// distance that remains, then brake.
void append_stop(Path& path, Vec3 velocity, const IntentStop& stop, double* brake_begin) {
    if (!stop.active || !(stop.brake > 0.0)) {
        return;
    }
    const Vec3 relative = velocity - stop.velocity;
    const double speed = length(relative);
    if (!(speed > 0.0)) {
        return;
    }
    const double now = path.rest_time;
    const PathState end = state_at(path, now);
    const double left = length(stop.position + stop.velocity * now - end.position);
    const double room = left - speed * speed / (2.0 * stop.brake);
    const double hold = room > 0.0 ? room / speed : 0.0;
    if (!is_finite(hold)) {
        return;
    }
    append(path, hold, Vec3{});
    if (brake_begin != nullptr) {
        *brake_begin = path.rest_time;
    }
    append_run(path, velocity, stop.velocity, stop.brake);
}

// Ticks between the issue of the plan's order and its receipt: the orders that were still in
// flight when it was made, which the schedule lists ahead of its own.
Tick plan_latency_ticks(const AgentMemory& memory) {
    return memory.schedule_count > 0 ? static_cast<Tick>(memory.schedule_count - 1) : 0;
}

}  // namespace

// The tick at which the plan's braking begins. brake_tick is Guidance::valid_until_tick, and
// a pilot counts an order's validity from the moment it RECEIVES it (pilot.h): an order that
// was issued with L orders still in flight ahead of it is received L ticks after plan_tick
// and brakes L ticks after brake_tick. (Taking brake_tick itself made the remainder of every
// plan of a lagged agent brake L ticks before the body does.)
Tick plan_brake_tick(const AgentMemory& memory) {
    const Tick latency = plan_latency_ticks(memory);
    return memory.brake_tick <= ~Tick{0} - latency ? memory.brake_tick + latency : ~Tick{0};
}

namespace {

// Seconds from tick `tick` until the plan's braking begins: (plan_brake_tick - tick) * dt
// plus the response delay, not below zero. Ticks are unsigned, so the difference is taken on
// the side that is not negative.
double time_to_brake(const AgentMemory& memory, Tick tick, double dt) {
    const Tick brake_tick = plan_brake_tick(memory);
    const double ticks = brake_tick >= tick ? static_cast<double>(brake_tick - tick)
                                            : -static_cast<double>(tick - brake_tick);
    const double seconds = ticks * dt + memory.response_delay;
    return seconds > 0.0 ? seconds : 0.0;
}

// "Brake now": straight from the realised velocity to the agent's rest velocity.
Path brake_now_path(const AgentView& agent) {
    Path path;
    path.position = agent.position;
    path.velocity = agent.velocity;
    path.radius = agent.radius;
    append_run(path, agent.velocity, agent.rest_velocity, agent.planning.contingency_brake);
    return path;
}

Path uncontrolled_path(const AgentView& agent, const Config& config) {
    return constant_velocity_path(agent.position, agent.velocity, agent.radius,
                                  config.safety.uncontrolled_uncertainty, 0.0);
}

}  // namespace

PathState state_at(const Path& path, double t) {
    PathState state{path.position, path.velocity};
    if (!(t > 0.0)) {
        return state;  // also for NaN: the start is the only state that is always defined
    }
    double remaining = t;
    for (std::uint32_t k = 0; k < path.count && k < path.segments.size(); ++k) {
        const Segment& segment = path.segments[k];
        if (remaining <= segment.duration) {
            return advance(state, segment.acceleration, remaining);
        }
        state = advance(state, segment.acceleration, segment.duration);
        remaining -= segment.duration;
    }
    // Past the last segment: constant velocity for ever.
    state.position = state.position + state.velocity * remaining;
    return state;
}

double radius_at(const Path& path, double t) {
    const double s = t > 0.0 ? t : 0.0;
    return path.radius + path.growth * s + path.growth2 * (0.5 * s * s);
}

Path constant_velocity_path(Vec3 position, Vec3 velocity, double radius, double growth,
                            double growth2) {
    Path path;
    path.position = position;
    path.velocity = velocity;
    path.radius = radius;
    path.growth = growth;
    path.growth2 = growth2;
    return path;
}

bool append(Path& path, double duration, Vec3 acceleration) {
    if (!(duration > 0.0)) {
        return true;  // zero-length (or meaningless) segments are skipped, not stored
    }
    if (!is_finite(duration) || path.count >= path.segments.size()) {
        return false;
    }
    path.segments[path.count] = Segment{duration, acceleration};
    ++path.count;
    // Summed in segment order; sweep.cpp forms its cut times by the same sum.
    path.rest_time += duration;
    return true;
}

Vec3 approach_acceleration(Vec3 velocity, Vec3 target, double rate, double dt) {
    const Vec3 difference = target - velocity;
    const double size = length(difference);
    if (!(size > 0.0) || !(rate > 0.0)) {
        return {};
    }
    // Reaching the target within the period: exactly the acceleration that lands on it.
    if (dt > 0.0 && rate * dt >= size) {
        return difference * (1.0 / dt);
    }
    return difference * (rate / size);
}

PathState commit_start(const PlanStart& start) {
    PathState state{start.position, start.velocity};
    if (start.dt > 0.0) {
        for (const Vec3& earlier : start.in_flight) {
            state = advance(state, earlier, start.dt);
        }
    }
    return state;
}

Path contingency_path(const PlanStart& start, Vec3 acceleration, double hold_time,
                      Vec3 rest_velocity, double brake) {
    Path path;
    const Vec3 reached = begin_plan(path, start, acceleration);
    append(path, hold_time, Vec3{});
    append_run(path, reached, rest_velocity, brake);
    return path;
}

IntentStop intent_stop(const AgentView& agent) {
    IntentStop stop;
    if (agent.guided && agent.target.status == Status::Valid && agent.target.has_goal &&
        agent.planning.arrival_brake > 0.0) {
        stop.active = true;
        stop.position = agent.target.position - agent.arm;
        stop.velocity = agent.target.velocity;
        stop.brake = agent.planning.arrival_brake;
    }
    return stop;
}

Path intent_path(const PlanStart& start, Vec3 acceleration, Vec3 intent_velocity,
                 double ramp_acceleration, const IntentStop& stop, double* brake_begin) {
    Path path;
    const Vec3 reached = begin_plan(path, start, acceleration);
    const Vec3 velocity = append_run(path, reached, intent_velocity, ramp_acceleration);
    if (brake_begin != nullptr) {
        *brake_begin = infinity;
    }
    append_stop(path, velocity, stop, brake_begin);
    return path;
}

std::uint32_t in_flight_schedule(const AgentMemory& memory, Tick tick,
                                 std::uint32_t latency_ticks, std::span<Vec3> out) {
    std::size_t count = latency_ticks < max_latency_ticks ? latency_ticks : max_latency_ticks;
    if (out.size() < count) {
        count = out.size();
    }
    const bool usable = memory.has_plan && tick >= memory.plan_tick;
    const Tick elapsed = usable ? tick - memory.plan_tick : 0;
    const Tick planned = memory.schedule_count < memory.schedule.size()
                                 ? memory.schedule_count
                                 : static_cast<Tick>(memory.schedule.size());
    for (std::size_t k = 0; k < count; ++k) {
        // elapsed < planned first, so the sum cannot wrap.
        const bool ahead = usable && elapsed < planned && elapsed + k < planned;
        out[k] = ahead ? memory.schedule[static_cast<std::size_t>(elapsed + k)] : Vec3{};
    }
    return static_cast<std::uint32_t>(count);
}

Path hold_path(const AgentView& agent, double allowance, double hold_time, Vec3 rest_velocity,
               double brake) {
    Path path;
    // The body origin when the guided point sits on the target.
    path.position = agent.target.position - agent.arm;
    path.velocity = agent.target.velocity;
    path.radius = agent.radius + (allowance > 0.0 ? allowance : 0.0);
    append(path, hold_time, Vec3{});
    append_run(path, agent.target.velocity, rest_velocity, brake);
    return path;
}

namespace {

// A Hold plan is a ball riding its slot only while that slot is still the one it was certified
// on: the agent is still holding (begin_leg clears the latch when the group is retargeted or
// the agent changes group) and the target still resolves to a point.
bool rides_slot(const AgentView& agent, const AgentMemory& memory) {
    return memory.order == OrderKind::Hold && memory.holding &&
           agent.target.status == Status::Valid && agent.target.has_goal;
}

}  // namespace

Path remainder_path(const AgentView& agent, const AgentMemory& memory, Tick tick, double dt,
                    const Config& config) {
    if (!agent.guided) {
        return uncontrolled_path(agent, config);
    }
    if (!memory.has_plan) {
        return brake_now_path(agent);
    }
    const bool stop = memory.order == OrderKind::Stop;
    if (rides_slot(agent, memory)) {
        return hold_path(agent, memory.hold_allowance, time_to_brake(memory, tick, dt),
                         memory.rest_velocity, memory.fallback_brake);
    }

    Path path;
    path.position = agent.position;
    path.velocity = agent.velocity;
    // A Hold plan whose slot is gone (new leg, target lost) is flown out from where the body
    // is, still as the larger ball it was certified as.
    path.radius = agent.radius + (memory.order == OrderKind::Hold && memory.hold_allowance > 0.0
                                          ? memory.hold_allowance
                                          : 0.0);

    // A Stop plan brakes as soon as its schedule is through; any other plan holds the
    // velocity reached until the brake time.
    const double brake_time = stop ? infinity : time_to_brake(memory, tick, dt);

    // Schedule entry k covers [plan_tick + k, plan_tick + k + 1). Ticks are whole, so an entry
    // is either finished or still entirely ahead. The last entry ends at plan_tick +
    // schedule_count, which is never after plan_brake_tick for a plan that commit_plan wrote;
    // an entry is still cut short at the brake time, so that an inconsistent Memory cannot
    // make an order outlive its own expiry.
    const Tick elapsed = tick >= memory.plan_tick ? tick - memory.plan_tick : 0;
    const std::size_t count =
        memory.schedule_count < memory.schedule.size() ? memory.schedule_count
                                                       : memory.schedule.size();
    Vec3 velocity = agent.velocity;
    double used = 0.0;
    if (dt > 0.0) {
        for (std::size_t k = 0; k < count; ++k) {
            if (static_cast<Tick>(k) < elapsed) {
                continue;
            }
            const double room = brake_time - used;
            const double duration = dt < room ? dt : room;
            if (!(duration > 0.0)) {
                break;
            }
            if (append(path, duration, memory.schedule[k])) {
                velocity = velocity + memory.schedule[k] * duration;
                used += duration;
            }
        }
    }
    if (!stop) {
        append(path, brake_time - used, Vec3{});
    }
    append_run(path, velocity, memory.rest_velocity, memory.fallback_brake);
    return path;
}

Path remainder_intent(const AgentView& agent, const AgentMemory& memory, Tick tick, double dt,
                      const Config& config) {
    if (!agent.guided || !memory.has_plan) {
        return remainder_path(agent, memory, tick, dt, config);
    }
    if (rides_slot(agent, memory)) {
        // A holding agent means to stay: the ball riding its slot (design 4.7, table of
        // what is assumed about another body).
        return constant_velocity_path(agent.target.position - agent.arm, agent.target.velocity,
                                      agent.radius +
                                          (memory.hold_allowance > 0.0 ? memory.hold_allowance
                                                                       : 0.0),
                                      0.0, 0.0);
    }
    Path path;
    path.position = agent.position;
    path.velocity = agent.velocity;
    path.radius = agent.radius;
    const Vec3 velocity =
        append_run(path, agent.velocity, memory.intent_velocity, agent.planning.acceleration);
    append_stop(path, velocity, intent_stop(agent), nullptr);
    return path;
}

Path first_intent(const AgentView& agent, Vec3 preferred_velocity, double dt) {
    Path path;
    path.position = agent.position;
    path.velocity = agent.velocity;
    path.radius = agent.radius;
    if (dt > 0.0) {
        append(path, static_cast<double>(agent.planning.latency_ticks) * dt, Vec3{});
    }
    const Vec3 velocity =
        append_run(path, agent.velocity, preferred_velocity, agent.planning.acceleration);
    append_stop(path, velocity, intent_stop(agent), nullptr);
    return path;
}

}  // namespace flightweave::detail
