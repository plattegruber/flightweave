// Internal. The preferred velocity: what an agent would fly if nothing were in its way.
//
// Built from the snapshot alone (never from another agent's choice in the same tick), so it
// does not depend on the order agents are processed in. Priority, lowest first, each later
// step able to override the earlier ones:
//
//   1. goal      v_goal = target velocity + direction to the aim * min(cruise, arrival speed)
//   2. style     + flock terms (bounded, faded near the berth) and the seeded lane offset
//   3. stall     + sidestep round the body that has been limiting it (progress.h)
//   4. corridor  held inside the route corridor
//   5. detour    turned out of any obstacle's tangent cone
//   6. cap       shortened to the cruise speed relative to the rest velocity
//
// Whatever comes out is only a preference. The selection (select.h) decides what is flown.
#pragma once

#include <cstdint>

#include "model.h"

namespace flightweave::detail {

// The cruise speed in force for one agent, relative to its rest velocity:
//   min(planning.speed_cap * Traits::speed_factor, Style::cruise_speed, route speed cap,
//       leg_speed_cap(memory.leg_length, planning.arrival_brake, brake_leg_fraction)).
// The leg cap never applies to an agent without a goal, and is never below the speed of the
// agent's own slot relative to the rest velocity (w x r in a rotating frame), so that a
// member on its station can ride it.
double cruise_speed(const World& world, std::uint32_t agent, const Traits& traits,
                    double route_speed_cap);

// The preference of guided agent `agent`. Updates the latches it owns in `memory`
// (waypoint_index, leg_length = max(leg_length, distance), virtual slot, detour latch,
// lateral_axis carried perpendicular to the heading, coasting).
//
//   Target Valid with a goal:
//     d = |aim - point|, e = unit(aim - point); on the final leg
//       v_goal = target.velocity + e * min(cruise, arrival_speed(d, arrival_brake, 1/stiffness))
//       feedforward = target.acceleration - e * arrival_deceleration(...) while the arrival
//                     curve, not the cruise cap, sets the speed
//     and on a route leg v_goal = rest velocity + e * cruise.
//     phase Approach while the arrival curve sets the speed, else Transit;
//     wants_hold = on the final leg and (inside_arrival, or already holding and not hold_lost).
//     Never beside an owner (AgentView::beside): no slot but a place that goes with it. There the
//     phase is Transit and the reason NoGoal, unless it gives way.
//   Target Valid without a goal, StaleTarget, MissingTarget:
//     velocity = the agent's present velocity, feedforward zero (coast under protection);
//     nothing else is applied to it.
// With a goal, style, stall, corridor, detour and cap are then applied as listed above.
// Stall stage 4 (Blocked) with the detour reporting the route blocked: velocity = the rest
// velocity, no sidestep, no feedforward. The agent stands until the way is open.
// memory.coasting is the coast deadband latch: set while |velocity error| <= coast_deadband,
// kept up to twice that, and never set while a feedforward is being tracked. For the agent
// that stands Blocked the deadband is a fiftieth of coast_deadband.
Preference preferred_velocity(const World& world, std::uint32_t agent, AgentMemory& memory);

}  // namespace flightweave::detail
