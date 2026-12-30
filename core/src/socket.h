// Internal, release B. Module "socket": where a socket, a seat and a shoe are. Geometry only: no
// configuration, no memory, no decision.
//
// NOTATION, used in all release B headers and in docs/design-b.md:
//   owner       position o, velocity V, attitude R, angular velocity w (reference axes)
//   socket      p, axis n (unit, out), attitude Q (docked body axes to owner axes); owner axes
//   agent       body origin b, velocity v; control point c in body axes
//   seat        s = p - Q c: the body origin of a docked agent, owner axes
//   shoe        b + A c, with A the agent's attitude; its velocity is AgentView::point_velocity
//   depth xi    of a shoe: along the axis, outward from the socket. A body origin AT DEPTH xi,
//               turned as docked, is at s + xi n.
#pragma once

#include <cstdint>

#include "flightweave/docking.h"
#include "model.h"

namespace flightweave::detail {

// `state` after `seconds` at constant velocity and constant angular velocity. Uses turned().
RigidState advance_rigid(const RigidState& state, double seconds);

// The owner at the decision instant: position and velocity of the view (already advanced by
// Contact::age), attitude turned on by age * angular_velocity.
RigidState owner_state(const ContactView& owner);

// The fields of `socket` that are flown by; funnel_depth = capture.position.
SocketShape shape_of_socket(const Socket& socket);

// The same from what was remembered on entering the corridor.
SocketShape shape_of_memory(const DockMemory& memory);

// Is the socket still where it was on entering? Another owner, |p - p'| > 0.01 capture.position,
// |n - n'| > 0.01 capture.angle, or an angle between Q and Q' above 0.01 capture.angle: moved. The
// angle is 2 |(x, y, z)| of Q conjugate(Q'), which q and -q share. Always against the pose
// remembered at the entry, so that small steps add up to a move and are not forgiven one by one.
bool has_moved(const DockMemory& memory, const Socket& socket);

// s = p - Q c.
Vec3 seat_origin(const SocketShape& shape, Vec3 control_point);

// The depth at which a body origin is `distance` from the owner's centre:
//   b = s . n,  xi = sqrt(b^2 - |s|^2 + distance^2) - b,  at least 0;
// 0 as well if the axis never comes that close (negative radicand).
double depth_at_distance(const SocketShape& shape, Vec3 seat, double distance);

// Everything measured on the real shoe, at the decision instant. With r = shoe - o,
// e = r - R p and N = R n:
//   depth = e . N            side = |e - depth N|            distance = |e|
//   speed_error = |v_shoe - (V + w x R p)|
//   closing = -(v_shoe - V - w x r) . N
//   angle_error = angle of A (R Q)^-1, in [0, pi]. From the vector part of the quaternion,
//                 h = |(x, y, z)|, without trigonometry: 2 (h + h^3 / 6 + 3 h^5 / 40) while
//                 h <= 1/2, else pi / 3 at least: 1.05. It is compared with 0.2 rad at most:
//                 validation keeps capture.angle at or below 0.1, and attitude_envelope() doubles
//                 it. There the series is short by less than 1e-8.
//   rate_error = |angular velocity of the agent - w|
ShoeState shoe_state(const AgentView& agent, const RigidState& owner, const SocketShape& shape);

// All four of distance, speed_error, angle_error, rate_error at or below the tolerance.
bool in_tolerance(const ShoeState& shoe, const CaptureTolerance& capture);

// Room left in the funnel, m, negative outside it: the smaller of
//   depth + funnel_depth   and   funnel_radius + funnel_slope max(depth, 0) - side.
double funnel_room(const SocketShape& shape, double depth, double side);

// The attitude error a shoe may have at `depth`: capture_angle * (1 + min(max(depth, 0), 1)).
double attitude_envelope(double capture_angle, double depth);

}  // namespace flightweave::detail
