// Module "travel", release B. Contracts are in travel.h.
//
// FLIGHTWEAVE_STUB. Nothing in this file works yet. Every function gives the answer that lets
// nobody near a socket, and nothing calls it: step() refuses a snapshot that uses sockets
// (validate.cpp, refuse_docking) and assign() says NotImplemented.
#include "travel.h"

namespace flightweave::detail {

// FLIGHTWEAVE_STUB
double way_round(Vec3, Vec3, Vec3, double) { return infinity; }

// FLIGHTWEAVE_STUB
double transit_time(double, double, double, const TransitLimits&) { return infinity; }

// FLIGHTWEAVE_STUB
double natural_log(double) { return 0; }

// FLIGHTWEAVE_STUB
double arrival_alone(const Agent&, const Socket&, const Contact&, const DockMemory*, const Config&,
                     double, double) {
    return infinity;
}

}  // namespace flightweave::detail
