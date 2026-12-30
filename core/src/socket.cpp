// Module "socket", release B. Contracts are in socket.h.
//
// FLIGHTWEAVE_STUB. Nothing in this file works yet. Every function gives the answer that lets
// nobody near a socket, and nothing calls it: step() refuses a snapshot that uses sockets
// (validate.cpp, refuse_docking) and assign() says NotImplemented.
#include "socket.h"

#include <cmath>

#include "flightweave/pilot.h"

namespace flightweave::detail {

// Needed by travel.cpp; the version of the geometry package replaces it.
RigidState advance_rigid(const RigidState& state, double seconds) {
    return {state.position + state.velocity * seconds, state.velocity,
            turned(state.orientation, state.angular_velocity, seconds), state.angular_velocity};
}

// FLIGHTWEAVE_STUB
RigidState owner_state(const ContactView&) { return {}; }

// Needed by travel.cpp; the version of the geometry package replaces it.
SocketShape shape_of_socket(const Socket& socket) {
    return {socket.position,      socket.axis,         socket.orientation,
            socket.funnel_radius, socket.funnel_slope, socket.capture.position};
}

// FLIGHTWEAVE_STUB
SocketShape shape_of_memory(const DockMemory&) { return {}; }

// FLIGHTWEAVE_STUB
bool has_moved(const DockMemory&, const Socket&) { return true; }

// Needed by travel.cpp; the version of the geometry package replaces it.
Vec3 seat_origin(const SocketShape& shape, Vec3 control_point) {
    return shape.position - rotate(shape.orientation, control_point);
}

// Needed by travel.cpp; the version of the geometry package replaces it.
double depth_at_distance(const SocketShape& shape, Vec3 seat, double distance) {
    const double b = dot(seat, shape.axis);
    const double radicand = b * b - length_squared(seat) + distance * distance;
    if (!(radicand >= 0)) return 0;
    const double depth = std::sqrt(radicand) - b;
    return depth > 0 ? depth : 0;
}

// FLIGHTWEAVE_STUB
ShoeState shoe_state(const AgentView&, const RigidState&, const SocketShape&) { return {}; }

// FLIGHTWEAVE_STUB
bool in_tolerance(const ShoeState&, const CaptureTolerance&) { return false; }

// FLIGHTWEAVE_STUB
double funnel_room(const SocketShape&, double, double) { return -infinity; }

// FLIGHTWEAVE_STUB
double attitude_envelope(double, double) { return 0; }

}  // namespace flightweave::detail
