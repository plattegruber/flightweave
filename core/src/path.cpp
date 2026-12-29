// STUB. Module "path". The signatures are final and documented in path.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "path.h"

namespace flightweave::detail {

PathState state_at(const Path& path, double t) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(path);
    static_cast<void>(t);
    return {};
}

double radius_at(const Path& path, double t) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(path);
    static_cast<void>(t);
    return 0.0;
}

Path constant_velocity_path(Vec3 position,
        Vec3 velocity,
        double radius,
        double growth,
        double growth2) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(position);
    static_cast<void>(velocity);
    static_cast<void>(radius);
    static_cast<void>(growth);
    static_cast<void>(growth2);
    return {};
}

bool append(Path& path, double duration, Vec3 acceleration) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(path);
    static_cast<void>(duration);
    static_cast<void>(acceleration);
    return false;
}

Vec3 approach_acceleration(Vec3 velocity, Vec3 target, double rate, double dt) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(velocity);
    static_cast<void>(target);
    static_cast<void>(rate);
    static_cast<void>(dt);
    return {};
}

PathState commit_start(const PlanStart& start) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(start);
    return {};
}

Path contingency_path(const PlanStart& start,
        Vec3 acceleration,
        double hold_time,
        Vec3 rest_velocity,
        double brake) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(start);
    static_cast<void>(acceleration);
    static_cast<void>(hold_time);
    static_cast<void>(rest_velocity);
    static_cast<void>(brake);
    return {};
}

Path intent_path(const PlanStart& start,
        Vec3 acceleration,
        Vec3 intent_velocity,
        double ramp_acceleration) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(start);
    static_cast<void>(acceleration);
    static_cast<void>(intent_velocity);
    static_cast<void>(ramp_acceleration);
    return {};
}

Path hold_path(const AgentView& agent,
        double allowance,
        double hold_time,
        Vec3 rest_velocity,
        double brake) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(allowance);
    static_cast<void>(hold_time);
    static_cast<void>(rest_velocity);
    static_cast<void>(brake);
    return {};
}

Path remainder_path(const AgentView& agent,
        const AgentMemory& memory,
        Tick tick,
        double dt,
        const Config& config) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(memory);
    static_cast<void>(tick);
    static_cast<void>(dt);
    static_cast<void>(config);
    return {};
}

Path remainder_intent(const AgentView& agent,
        const AgentMemory& memory,
        Tick tick,
        double dt,
        const Config& config) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(memory);
    static_cast<void>(tick);
    static_cast<void>(dt);
    static_cast<void>(config);
    return {};
}

}  // namespace flightweave::detail
