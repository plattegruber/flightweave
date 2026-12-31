// Internal, release B. Module "travel": how long an agent would take to a socket, flying alone. An
// estimate for assign(), never a promise and never part of a check. + - * / and sqrt only.
#pragma once

#include "flightweave/config.h"
#include "flightweave/math.h"
#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "model.h"

namespace flightweave::detail {

// Length of the way from `from` to `to` that stays outside the ball (centre, radius): straight if
// it does; else tangent, arc, tangent. An end inside the ball shrinks the ball to it. The angles
// come from the chord, halved four times, and the series of the arcsine.
double way_round(Vec3 from, Vec3 to, Vec3 center, double radius);

struct TransitLimits {
    double acceleration = 0;   // m/s^2, planning
    double brake = 0;          // m/s^2, arrival brake
    double cruise = 0;         // m/s
    double response_time = 0;  // s, of the arrival curve
    double ramp_time = 1.0;    // s, what release A's smoothing of a start costs
    double end_speed = 0.10;   // m/s, at which the last metres count as flown: entry_speed
};

// Seconds to fly `distance` with `along` and `across` the speeds now, along the way and off it:
// turn back if along < 0, ramp up to c, cruise, and close in on release A's arrival curve, which
// takes the last d(c) = c^2 / (2 b) + T c metres,
//   t = across / (2 a) + |along| / a if along < 0
//     + (c - u) / a + ramp / 2 + rest / c + (c - end_speed) / b + T ln(c / end_speed)
// where c is the cruise speed or the largest the distance allows, and rest what neither the ramp
// nor the curve has covered. The ramp costs its half only for a change of speed of more than a *
// ramp, less in proportion. An agent that is faster than the curve allows brakes until it is on it,
// and comes back if it cannot stop in time. Continuous in all four: an estimate that jumps would
// make matches flicker.
double transit_time(double distance, double along, double across, const TransitLimits& limits);

// ln(x) for x >= 1e-6: halved or doubled into [1, 2), then twice the series of artanh to z^21.
double natural_log(double x);

// Seconds until `agent` is ready to latch in `socket` with nobody else about:
//   transit     to the staging point where it is NOW, by way_round() of the owner's S, speeds
//               relative to the owner's velocity. At the policy's cruise speed, the speed cap, or
//               release A's leg cap of that way and the speed of the staging point on top; not
//               below the speed it has already. (Where the station will be on arrival, found by
//               iteration, was tried: on turning owners it was farther from the time flown.)
//   align       max(0, angle_error / turn_rate - transit)
//   corridor    from the staging depth on the braking curve of approach_law, at approach_speed,
//               and 1 / speed_gain for the start. A lower speed found by entry_test counts only in
//               the corridor: outside it is known for the socket the agent is committed to and for
//               no other, and a drone that was weighed with it went to and fro between two.
//   hold_time
// For an agent already in the corridor only what is left of the last two, from the depth it has.
// `full_radius` is that of the owner (dock.h) as assign() knows it. `memory` is its DockMemory or
// nullptr. Infinity if it cannot go there at all, or assign() would send it where step() refuses
// it (resolve_docks in dock.h): a turn ability that is not > 0 (CannotDock) and, unless it is in
// that corridor already, an axis into the owner (AxisInward), a spin it cannot follow or stay with
// (SpinTooFast) and a Socket::staging too near (StagingTooClose).
double arrival_alone(const Agent& agent, const Socket& socket, const Contact& owner,
                     double full_radius, const DockMemory* memory, const Config& config,
                     double cruise_speed, double dt);

}  // namespace flightweave::detail
