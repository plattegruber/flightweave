// STUB. Module "limits". The signatures are final and documented in limits.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "limits.h"

namespace flightweave::detail {

bool update_authority(const AgentView& agent,
        AgentMemory& memory,
        const Config& config,
        Tick tick,
        std::uint32_t elapsed_ticks,
        double dt) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(memory);
    static_cast<void>(config);
    static_cast<void>(tick);
    static_cast<void>(elapsed_ticks);
    static_cast<void>(dt);
    return false;
}

Planning planning_limits(const Agent& agent,
        const AgentMemory& memory,
        const Config& config,
        double dt,
        double snapshot_age,
        Vec3 velocity_relative_to_rest) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(memory);
    static_cast<void>(config);
    static_cast<void>(dt);
    static_cast<void>(snapshot_age);
    static_cast<void>(velocity_relative_to_rest);
    return {};
}

double attainable_acceleration(const Agent& agent, double scale, Vec3 direction, Vec3 heading) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(scale);
    static_cast<void>(direction);
    static_cast<void>(heading);
    return 0.0;
}

Vec3 clamp_acceleration(const Agent& agent,
        const Planning& planning,
        const Config& config,
        Vec3 acceleration,
        Vec3 heading) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(agent);
    static_cast<void>(planning);
    static_cast<void>(config);
    static_cast<void>(acceleration);
    static_cast<void>(heading);
    return {};
}

Vec3 limit_speed(Vec3 acceleration,
        Vec3 velocity,
        Vec3 rest_velocity,
        double speed_cap,
        double dt) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(acceleration);
    static_cast<void>(velocity);
    static_cast<void>(rest_velocity);
    static_cast<void>(speed_cap);
    static_cast<void>(dt);
    return {};
}

}  // namespace flightweave::detail
