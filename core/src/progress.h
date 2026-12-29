// Internal. Progress detection: noticing that an agent is stuck, escalating in fixed steps,
// and latching arrival. Sides change only here, at most once per cooldown, so an agent can
// neither alternate sides nor freeze for ever without saying so.
#pragma once

#include <cstdint>

#include "flightweave/settings.h"
#include "model.h"
#include "route.h"

namespace flightweave::detail {

// The stall ladder, once per tick per guided agent, BEFORE its preference is built.
// Progress means what is left to fly fell Progress::progress_epsilon below
// memory.best_remaining; that resets the ladder (stage 0, progress_tick = tick).
// What is left to fly is the way to the target from where the agent can first be at rest
// relative to it: with r the vector to the target, w its velocity relative to the target's
// and b = planning.arrival_brake, s = |w|^2 / 2b and
//     path to go = s + |r - s * unit(w)|.
// That is the distance itself on a normal approach (straight at the target, able to stop
// there), d + 2s flying straight away from it, 2s - d when it must overshoot, and never less
// than the distance. So an agent that is carried away from its target and brakes is making
// progress, and one that passes its target at speed has not been as close as it looked.
// An agent within progress_epsilon of its target (by distance) is there as far as this
// measure can tell and is never stalled either (the last half metre of the arrival curve
// takes seconds); best_remaining still records what is left to fly, so that one passing
// through its target at speed does not leave a record it cannot improve on.
// An agent that is holding, has no goal or no valid target never stalls, and its
// best_remaining is forgotten: it starts afresh from wherever it is when it flies again.
// So does one whose target was moved: when what is left to fly has grown since the last tick
// (memory.last_remaining) by more than the agent's and the target's own motion can account
// for (largest_growth in progress.cpp: about |w| dt + 3 |w| a dt / b), the target was given
// a new place or velocity, and the record against the old one is dropped. A jump smaller
// than that bound (a few metres at cruise) is not noticed and needs no new record.
// Without progress for t seconds ((tick - progress_tick) * dt):
//   t >= waiting_after   stage 1: Status::Waiting, Reason::Stalled
//   t >= sidestep_after  stage 2: the preference gains a sidestep (stall_sidestep)
//   t >= flip_after      stage 3: flip the passing side against memory.limiter (and the detour
//                        normal with it if the limiter is the detour obstacle), once per
//                        stall, and not within flip_cooldown of the last flip (has_flipped,
//                        flip_tick); Reason::SideFlipped. With nothing to flip, or inside the
//                        cooldown, the stage is still 3 and the flip is tried again each tick.
//   t >= blocked_after   stage 4: Status::Blocked, host assistance requested
// Writes the stage to memory.stall_stage and returns it.
//
// `aim`, if given and not on the final leg, is the waypoint the agent is being flown at
// (route_peek, route.h): while a waypoint of the route is still ahead, progress is measured
// against that aim and not against the group's final target, which a run of the route may
// lead away from. A waypoint is flown through, so what is left to fly to it has no stopping
// distance in it: it is d + u^2 / b, with d the distance to the aim and u the speed that
// carries the agent away from it (0 while it closes). route_aim starts the record afresh
// when the waypoint is reached.
std::uint8_t update_stall(const AgentView& agent, AgentMemory& memory, const Config& config,
                          Tick tick, double dt, const RouteAim* aim = nullptr);

// The sidestep of stage 2 and above: sidestep_fraction * cruise along the latched side
// against memory.limiter, made perpendicular to the direction of the aim (the unit of that
// perpendicular part; the agent's lateral axis if the side lies along the aim). If no side is
// latched and the limiter is the detour obstacle, the side the detour plane implies is used.
// Zero below stage 2 or without a limiter or side. At stage 4 with the route blocked the
// preference drops it again and asks for rest (preferred_velocity, after the detour).
Vec3 stall_sidestep(const World& world, std::uint32_t agent, const AgentMemory& memory,
                    Vec3 aim_direction, double cruise);

// Arrival latch, once per tick per guided agent, AFTER its decision:
//   inside   = target valid with a goal and inside_arrival (arrival.h); hold_since restarts
//              whenever it becomes true
//   arrived  = set once inside for ArrivalPolicy::hold_time without a break; it then stays
//              while the agent is inside or still holding, and drops when it is neither
//   holding  = the hold candidate was chosen this tick
// An agent without a group uses a default ArrivalPolicy.
void update_arrival(const AgentView& agent, const ArrivalPolicy& policy, bool chose_hold,
                    AgentMemory& memory, Tick tick, double dt);

}  // namespace flightweave::detail
