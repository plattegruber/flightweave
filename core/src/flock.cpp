// STUB. Module "flock". The signatures are final and documented in flock.h; every body below
// marked FLIGHTWEAVE_STUB is a placeholder that returns a neutral value so the library links.
#include "flock.h"

namespace flightweave::detail {

FlockTerms flock_terms(const World& world,
        std::uint32_t agent,
        const Style& style,
        const Traits& traits,
        double cruise,
        double fade) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(world);
    static_cast<void>(agent);
    static_cast<void>(style);
    static_cast<void>(traits);
    static_cast<void>(cruise);
    static_cast<void>(fade);
    return {};
}

}  // namespace flightweave::detail
