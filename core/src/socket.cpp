// Module "socket", release B: where a socket, a seat and a shoe are. Contracts are in socket.h.
#include "socket.h"

#include <cmath>

#include "flightweave/pilot.h"

namespace flightweave::detail {
namespace {

// How far a socket may differ from the pose remembered at the entry, as a share of its own capture
// tolerances, before it has moved (docking.h, the slot pose).
constexpr double pose_share = 0.01;

// Half the turn from `b` to `a`, as |sin(angle / 2)|: the vector part of a b^-1. The same for q
// and -q.
double half_turn(const Quat& a, const Quat& b) {
    const Quat between = a * conjugate(b);
    return length(Vec3{between.x, between.y, between.z});
}

}  // namespace

RigidState advance_rigid(const RigidState& state, double seconds) {
    RigidState out = state;
    out.position = state.position + state.velocity * seconds;
    out.orientation = turned(state.orientation, state.angular_velocity, seconds);
    return out;
}

RigidState owner_state(const ContactView& owner) {
    RigidState state;
    state.position = owner.position;
    state.velocity = owner.velocity;
    state.orientation = turned(owner.in->orientation, owner.in->angular_velocity, owner.in->age);
    state.angular_velocity = owner.in->angular_velocity;
    return state;
}

SocketShape shape_of_socket(const Socket& socket) {
    SocketShape shape;
    shape.position = socket.position;
    shape.axis = socket.axis;
    shape.orientation = socket.orientation;
    shape.funnel_radius = socket.funnel_radius;
    shape.funnel_slope = socket.funnel_slope;
    shape.funnel_depth = socket.capture.position;
    return shape;
}

SocketShape shape_of_memory(const DockMemory& memory) {
    SocketShape shape;
    shape.position = memory.position;
    shape.axis = memory.axis;
    shape.orientation = memory.orientation;
    shape.funnel_radius = memory.funnel_radius;
    shape.funnel_slope = memory.funnel_slope;
    shape.funnel_depth = memory.funnel_depth;
    return shape;
}

bool has_moved(const DockMemory& memory, const Socket& socket) {
    const double angle = pose_share * socket.capture.angle;
    return memory.owner != socket.owner ||
           length(memory.position - socket.position) > pose_share * socket.capture.position ||
           length(memory.axis - socket.axis) > angle ||
           2.0 * half_turn(socket.orientation, memory.orientation) > angle;
}

Vec3 seat_origin(const SocketShape& shape, Vec3 control_point) {
    return shape.position - rotate(shape.orientation, control_point);
}

double depth_at_distance(const SocketShape& shape, Vec3 seat, double distance) {
    const double along = dot(seat, shape.axis);
    const double radicand = along * along - length_squared(seat) + distance * distance;
    if (!(radicand > 0)) {
        return 0;
    }
    const double depth = std::sqrt(radicand) - along;
    return depth > 0 ? depth : 0;
}

ShoeState shoe_state(const AgentView& agent, const RigidState& owner, const SocketShape& shape) {
    const Vec3 w = owner.angular_velocity;
    const Vec3 out = rotate(owner.orientation, shape.axis);
    const Vec3 socket = rotate(owner.orientation, shape.position);
    const Vec3 shoe = agent.position + rotate(agent.in->orientation, agent.in->control_point);
    const Vec3 r = shoe - owner.position;
    const Vec3 error = r - socket;

    ShoeState state;
    state.depth = dot(error, out);
    state.side = length(error - out * state.depth);
    state.distance = length(error);
    const Vec3 velocity =
            point_velocity(agent.velocity, agent.in->orientation, agent.in->angular_velocity,
                           agent.in->control_point) -
            owner.velocity;
    state.speed_error = length(velocity - cross(w, socket));
    state.closing = -dot(velocity - cross(w, r), out);

    const double h = half_turn(agent.in->orientation, owner.orientation * shape.orientation);
    // The arc sine by its series. Written so that a NaN is a large error too.
    state.angle_error = h <= 0.5 ? 2.0 * (h + h * h * h / 6.0 + 3.0 * h * h * h * h * h / 40.0)
                                 : 1.05;
    state.rate_error = length(agent.in->angular_velocity - w);
    return state;
}

bool in_tolerance(const ShoeState& shoe, const CaptureTolerance& capture) {
    return shoe.distance <= capture.position && shoe.speed_error <= capture.speed &&
           shoe.angle_error <= capture.angle && shoe.rate_error <= capture.rate;
}

double funnel_room(const SocketShape& shape, double depth, double side) {
    const double behind = depth + shape.funnel_depth;
    const double beside =
            shape.funnel_radius + shape.funnel_slope * (depth > 0 ? depth : 0.0) - side;
    return behind < beside ? behind : beside;
}

double attitude_envelope(double capture_angle, double depth) {
    const double x = depth > 0 ? depth : 0.0;
    return capture_angle * (1.0 + (x < 1.0 ? x : 1.0));
}

}  // namespace flightweave::detail
