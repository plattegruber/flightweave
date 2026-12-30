// Module "retreat", release B. Contracts are in retreat.h.
//
// FLIGHTWEAVE_STUB. Nothing in this file works yet. Every function gives the answer that lets
// nobody near a socket, and nothing calls it: step() refuses a snapshot that uses sockets
// (validate.cpp, refuse_docking) and assign() says NotImplemented.
#include "retreat.h"

namespace flightweave::detail {

// FLIGHTWEAVE_STUB
Retreat check_retreat(const RetreatQuery&, Vec3, Vec3, double, Vec3, double) { return {}; }

// FLIGHTWEAVE_STUB
Retreat plan_retreat(const RetreatQuery&) { return {}; }

}  // namespace flightweave::detail
