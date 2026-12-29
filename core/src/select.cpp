// STUB. Module "select". The signatures are final and documented in select.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "select.h"

namespace flightweave::detail {

double required_gap(const World& world, std::uint32_t agent, BodyRef other) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(other);
    return 0.0;
}

double responsibility(const World& world, std::uint32_t agent, BodyRef other) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(other);
    return 0.0;
}

double anticipation_time(const World& world,
        std::uint32_t agent,
        BodyRef other,
        double closing_speed) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(other);
    static_cast<void>(closing_speed);
    return 0.0;
}

std::uint32_t collect_bodies(const World& world,
        std::uint32_t agent,
        const Preference& preference,
        AgentMemory& memory,
        std::span<ActiveBody> out,
        std::uint32_t& evictions,
        bool cull) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(preference);
    static_cast<void>(memory);
    static_cast<void>(out);
    static_cast<void>(evictions);
    static_cast<void>(cull);
    return 0;
}

Evaluation evaluate(const World& world,
        std::uint32_t agent,
        const Candidate& candidate,
        const Path& contingency,
        const Path& intent,
        std::span<const ActiveBody> bodies,
        std::uint32_t& pair_checks) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(candidate);
    static_cast<void>(contingency);
    static_cast<void>(intent);
    static_cast<void>(bodies);
    static_cast<void>(pair_checks);
    return {};
}

bool better(const Evaluation& a, std::uint8_t ia, const Evaluation& b, std::uint8_t ib) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(a);
    static_cast<void>(ia);
    static_cast<void>(b);
    static_cast<void>(ib);
    return false;
}

Decision select(const World& world,
        std::uint32_t agent,
        const Preference& preference,
        AgentMemory& memory,
        std::span<ActiveBody> scratch,
        bool cull) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(preference);
    static_cast<void>(memory);
    static_cast<void>(scratch);
    static_cast<void>(cull);
    return {};
}

}  // namespace flightweave::detail
