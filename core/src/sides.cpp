// STUB. Module "sides". The signatures are final and documented in sides.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "sides.h"

namespace flightweave::detail {

Vec3 pair_side(const SideParty& lo, const SideParty& hi, std::uint64_t seed, double min_miss) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(lo);
    static_cast<void>(hi);
    static_cast<void>(seed);
    static_cast<void>(min_miss);
    return {};
}

const PassingSide* find_side(const AgentMemory& memory, Entity kind, Id other) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
    static_cast<void>(kind);
    static_cast<void>(other);
    return nullptr;
}

Vec3 latch_side(AgentMemory& memory,
        Entity kind,
        Id other,
        Vec3 fresh_side,
        Tick tick,
        bool& evicted) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
    static_cast<void>(kind);
    static_cast<void>(other);
    static_cast<void>(fresh_side);
    static_cast<void>(tick);
    static_cast<void>(evicted);
    return {};
}

void release_sides(AgentMemory& memory, Tick tick, std::uint64_t release_ticks) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
    static_cast<void>(tick);
    static_cast<void>(release_ticks);
}

bool flip_side(AgentMemory& memory, Entity kind, Id other) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
    static_cast<void>(kind);
    static_cast<void>(other);
    return false;
}

}  // namespace flightweave::detail
