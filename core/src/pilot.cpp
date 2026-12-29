// STUB. Module "pilot": the functions of flightweave/pilot.h. The signatures are final; every
// body below marked FLIGHTWEAVE_STUB is a placeholder so the library links.
#include "flightweave/pilot.h"

#include "hashing.h"

namespace flightweave {

// The reference motion documented in pilot.h and guidance.h. It must agree exactly with
// detail::contingency_path / hold_path for the same order: the tests compare them.
Reference reference(const Guidance& order, double coordination_dt, double seconds) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(order);
    static_cast<void>(coordination_dt);
    static_cast<void>(seconds);
    return {};
}

// Sum (modulo 2^64) of one detail::Hasher digest per order over all of its fields in
// declaration order, each digest passed through detail::mix once more, so the result does
// not depend on the order of the span.
std::uint64_t hash(std::span<const Guidance> orders) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(orders);
    return 0;
}

}  // namespace flightweave
