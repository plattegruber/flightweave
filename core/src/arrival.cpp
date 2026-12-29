// Module "arrival": the arrival curve, the leg cap, the berth fade and the hold conditions.
#include "arrival.h"

#include <cmath>

namespace flightweave::detail {

namespace {

bool has_goal(const AgentView& agent) {
    return agent.target.status == Status::Valid && agent.target.has_goal;
}

}  // namespace

double arrival_speed(double distance, double brake, double settle_time) {
    if (!(distance > 0.0) || !(brake > 0.0)) {
        return 0.0;
    }
    // s = sqrt(2 b d + (b T)^2) - b T, written as 2 b d / (sqrt(...) + b T). The two are the
    // same number, but the difference form cancels catastrophically near the slot, where
    // 2 b d is tiny against (b T)^2; the quotient keeps full precision and is exactly d / T
    // in the limit. Along the curve ds/dd = b / (s + b T), so the deceleration of a body that
    // follows it is s ds/dd = s b / (s + b T) < b: see arrival_deceleration.
    const double lag = brake * (settle_time > 0.0 ? settle_time : 0.0);
    const double twice = 2.0 * brake * distance;
    return twice / (std::sqrt(twice + lag * lag) + lag);
}

double arrival_deceleration(double speed, double brake, double settle_time) {
    if (!(speed > 0.0) || !(brake > 0.0)) {
        return 0.0;
    }
    const double lag = brake * (settle_time > 0.0 ? settle_time : 0.0);
    return speed * brake / (speed + lag);
}

double leg_speed_cap(double leg_length, double brake, double fraction) {
    if (!(leg_length > 0.0) || !(brake > 0.0) || !(fraction > 0.0)) {
        return 0.0;
    }
    // Braking from v at `brake` covers v^2 / (2 brake); that may be `fraction` of the leg.
    return std::sqrt(2.0 * brake * fraction * leg_length);
}

double berth_fade(double distance, double inner, double outer) {
    if (!(distance > inner)) {
        return 0.0;
    }
    if (!(distance < outer)) {
        return 1.0;
    }
    const double x = (distance - inner) / (outer - inner);
    return x * x * (3.0 - 2.0 * x);
}

bool inside_arrival(const AgentView& agent, const ArrivalPolicy& policy) {
    if (!has_goal(agent)) {
        return false;
    }
    const double tolerance = policy.position_tolerance;
    const double speed = policy.speed_tolerance;
    return length_squared(agent.target.position - agent.point) <= tolerance * tolerance &&
           length_squared(agent.target.velocity - agent.point_velocity) < speed * speed;
}

bool hold_lost(const AgentView& agent, const ArrivalPolicy& policy, const Config& config) {
    if (!has_goal(agent)) {
        return true;  // nothing to keep station on
    }
    const double allowance = hold_allowance(policy, config);
    return length_squared(agent.target.position - agent.point) > allowance * allowance;
}

double hold_allowance(const ArrivalPolicy& policy, const Config& config) {
    return config.safety.hold_allowance_factor * policy.position_tolerance;
}

}  // namespace flightweave::detail
