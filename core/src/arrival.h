// Internal. Arriving: the speed an agent may have at a given distance from its slot, the
// cruise cap that leaves room to turn, and the conditions for keeping station.
#pragma once

#include "flightweave/settings.h"
#include "flightweave/snapshot.h"
#include "model.h"

namespace flightweave::detail {

// Closing speed allowed at `distance` (m, >= 0) from the slot:
//   s(d) = sqrt(2 b d + (b T)^2) - b T
// with b = `brake` (m/s^2) and T = `settle_time` (s, 1 / Style::stiffness). Far away this is
// the constant-deceleration curve sqrt(2 b d); near the slot it becomes d / T, an exponential
// settle. Its implied deceleration is below b everywhere. Zero at zero.
double arrival_speed(double distance, double brake, double settle_time);

// Deceleration of a body that follows that curve at closing speed `speed`:
//   s b / (s + b T).
// The preferred manoeuvre adds it as feedforward so the curve is tracked without lag.
double arrival_deceleration(double speed, double brake, double settle_time);

// Cruise cap from the length of the leg: the speed from which braking at `brake` takes
// `fraction` of `leg_length`, sqrt(2 * brake * fraction * leg_length). An agent with little
// braking authority flies slower so that the leg has room for its turns.
double leg_speed_cap(double leg_length, double brake, double fraction);

// Smoothstep from 0 at `inner` to 1 at `outer`: 3 x^2 - 2 x^3 on x = (d - inner) / (outer -
// inner), clamped. With inner == outer it is a step at that distance.
double berth_fade(double distance, double inner, double outer);

// Inside the arrival tolerances: guided point within position_tolerance of the target and
// relative speed below speed_tolerance.
bool inside_arrival(const AgentView& agent, const ArrivalPolicy& policy);

// A holding agent has left its station: further than
// Safety::hold_allowance_factor * position_tolerance from the target.
bool hold_lost(const AgentView& agent, const ArrivalPolicy& policy, const Config& config);

// Allowance added to a holding agent's radius: hold_allowance_factor * position_tolerance.
double hold_allowance(const ArrivalPolicy& policy, const Config& config);

}  // namespace flightweave::detail
