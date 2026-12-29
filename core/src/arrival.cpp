// STUB. Module "arrival". The signatures are final and documented in arrival.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "arrival.h"

namespace flightweave::detail {

double arrival_speed(double distance, double brake, double settle_time) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(distance);
    static_cast<void>(brake);
    static_cast<void>(settle_time);
    return 0.0;
}

double arrival_deceleration(double speed, double brake, double settle_time) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(speed);
    static_cast<void>(brake);
    static_cast<void>(settle_time);
    return 0.0;
}

double leg_speed_cap(double leg_length, double brake, double fraction) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(leg_length);
    static_cast<void>(brake);
    static_cast<void>(fraction);
    return 0.0;
}

double berth_fade(double distance, double inner, double outer) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(distance);
    static_cast<void>(inner);
    static_cast<void>(outer);
    return 0.0;
}

bool inside_arrival(const AgentView& agent, const ArrivalPolicy& policy) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(policy);
    return false;
}

bool hold_lost(const AgentView& agent, const ArrivalPolicy& policy, const Config& config) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(policy);
    static_cast<void>(config);
    return false;
}

double hold_allowance(const ArrivalPolicy& policy, const Config& config) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(policy);
    static_cast<void>(config);
    return 0.0;
}

}  // namespace flightweave::detail
