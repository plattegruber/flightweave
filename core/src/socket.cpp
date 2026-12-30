// Module "socket", release B. Contracts are in socket.h.
//
// FLIGHTWEAVE_STUB. Nothing in this file works yet. Every function gives the answer that lets
// nobody near a socket, and nothing calls it: step() refuses a snapshot that uses sockets
// (validate.cpp, refuse_docking) and assign() says NotImplemented.
#include "socket.h"

namespace flightweave::detail {

// FLIGHTWEAVE_STUB
RigidState advance_rigid(const RigidState& state, double) { return state; }

// FLIGHTWEAVE_STUB
RigidState owner_state(const ContactView&) { return {}; }

// FLIGHTWEAVE_STUB
SocketShape shape_of_socket(const Socket&) { return {}; }

// FLIGHTWEAVE_STUB
SocketShape shape_of_memory(const DockMemory&) { return {}; }

// FLIGHTWEAVE_STUB
bool has_moved(const DockMemory&, const Socket&) { return true; }

// FLIGHTWEAVE_STUB
Vec3 seat_origin(const SocketShape&, Vec3) { return {}; }

// FLIGHTWEAVE_STUB
double depth_at_distance(const SocketShape&, Vec3, double) { return 0; }

// FLIGHTWEAVE_STUB
ShoeState shoe_state(const AgentView&, const RigidState&, const SocketShape&) { return {}; }

// FLIGHTWEAVE_STUB
bool in_tolerance(const ShoeState&, const CaptureTolerance&) { return false; }

// FLIGHTWEAVE_STUB
double funnel_room(const SocketShape&, double, double) { return -infinity; }

// FLIGHTWEAVE_STUB
double attitude_envelope(double, double) { return 0; }

}  // namespace flightweave::detail
