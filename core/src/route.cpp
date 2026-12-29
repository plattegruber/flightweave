// STUB. Module "route". The signatures are final and documented in route.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "route.h"

namespace flightweave::detail {

RouteAim route_aim(const Group& group,
        std::span<const Waypoint> waypoints,
        const AgentView& agent,
        AgentMemory& memory) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(group);
    static_cast<void>(waypoints);
    static_cast<void>(agent);
    static_cast<void>(memory);
    return {};
}

Vec3 corridor_limit(const RouteAim& aim,
        Vec3 point,
        Vec3 velocity,
        double response_time,
        bool& limited) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(aim);
    static_cast<void>(point);
    static_cast<void>(velocity);
    static_cast<void>(response_time);
    static_cast<void>(limited);
    return {};
}

bool outside_corridor(const RouteAim& aim, Vec3 point) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(aim);
    static_cast<void>(point);
    return false;
}

}  // namespace flightweave::detail
