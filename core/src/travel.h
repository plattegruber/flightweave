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
// turn back if along < 0, ramp up to c, cruise, brake, and close in on the exponential end of
// release A's arrival curve,
//   t = across / (2 a) + (c - u) / a + ramp / 2 + rest / c + c / b + T ln(c / end_speed)
// where c is the cruise speed, that of release A's leg cap, or the largest the distance allows.
double transit_time(double distance, double along, double across, const TransitLimits& limits);

// ln(x) for x >= 1e-6: halved or doubled into [1, 2), then twice the series of artanh to z^21.
double natural_log(double x);

// Seconds until `agent` is ready to latch in `socket` with nobody else about:
//   transit     to the staging point where it is NOW, by way_round() of the owner's S, speeds
//               relative to the owner's velocity, |w| x staging distance added to along's target
//   align       max(0, angle_error / turn_rate - transit)
//   corridor    staging depth at approach_speed, and the end of the braking curve:
//               xi / v + v / (2 B) + ln(v / capture.speed) / k (k of approach_law)
//   hold_time
// For an agent already in the corridor only what is left of the last two; for a locked one 0.
// `memory` is its DockMemory or nullptr. Infinity if it cannot go there at all: both turn
// abilities must be > 0, the axis must lead away from the owner (s . n >= 0), and the staging
// point must be one it can hold (resolve_docks in dock.h, SpinTooFast), or assign() would send it
// where step() refuses it.
double arrival_alone(const Agent& agent, const Socket& socket, const Contact& owner,
                     const DockMemory* memory, const Config& config, double cruise_speed,
                     double dt);

}  // namespace flightweave::detail
