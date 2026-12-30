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
// So does one whose target was put somewhere else (notice_moved_target), and one that has more
// left to fly than at the last tick (memory.last_remaining) by more than the agent's and the
// target's own motion can account for (largest_growth in progress.cpp: about
// |w| dt + 3 |w| a dt / b): its target was given another velocity, or its way round taken
// berths changed.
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

// A MOVED TARGET. Once per tick per guided agent, before update_stall. Nothing tells the library
// that a destination or a slot was given a new value, or a frame put somewhere else: a group's
// revision need not change for it, and an agent without a group has none. With r the vector
// from the agent to its target and w its velocity relative to the target's, r changes by
// -w dt in a tick, up to a dt^2 (a: the agent's limits plus the target's feedforward). If it
// is further than that and progress_epsilon from where it should be, the target was moved (or
// the body was): the record against the old one is dropped, as on a new leg, and with it a
// stand-off, which was about the way to the old one. A smaller jump is not noticed.
void notice_moved_target(const AgentView& agent, AgentMemory& memory, const Config& config,
                         std::uint32_t elapsed_ticks, double dt);

// Whether the agent has been Blocked so long that everything the ladder has to offer was tried:
// blocked_after + 3 flip_cooldown without progress (the senior's stand-off begins at
// blocked_after and lasts two; the third is to use the room it made). From here on the
// preference is the way to its berth and nothing else: no sidestep, and the comfort gap to
// other agents counts again. So it comes to rest in front of what blocks it and moves on when
// that has gone, instead of being flown to and fro beside it for as long as it stands there.
// A stand-off it has not had yet in this stall is still taken, once.
bool has_given_up(const World& world, const AgentMemory& memory);

// STAND-OFF. Two stalled agents can shut each other in: one stopped short of its berth because
// another waits beside it, and that one cannot leave because of the first. Neither sidestep nor
// flip ends that, both keep the agent where the trouble is. So one of them backs out: for twice
// Progress::flip_cooldown it flies straight away from the other at the sidestep speed, until
// the two centres are three times both radii apart (it then waits there), and its berth does
// not count as about to be taken meanwhile (berth.cpp), which opens the way past it.
//
// update_stand_off, once per tick per guided agent, after update_stall of ALL agents (it reads
// the other's stage and writes only the agent's own memory, so the order does not matter).
// Begins when this agent and the agent that limits it are both at stage 3 or above, have the
// same rest velocity, and this one has been without progress for half way between flip_after
// and blocked_after (the junior: lower priority, then higher id) or for blocked_after (the
// other, if that did not help). If just one of them is as good as at its berth (nearer than its
// own radius) the other is the junior, and that one stays, unless the other is held up by a
// third and so will not move. Once per stall, and not twice running for the same agent: what
// one retreat did not solve is left to the host, and the agent stays Blocked. Forgotten when
// the agent holds, has no goal or is given another target or leg (notice_moved_target,
// begin_leg). It changes the preference only, never a check.
void update_stand_off(const World& world, std::uint32_t agent, AgentMemory& memory);

// Whether the agent with this memory is backing out on this tick.
bool backing_out(const World& world, const AgentMemory& memory);

// Unit vector straight away from the agent it backs out from. Zero if it is not backing out,
// if that agent has left the snapshot, or if the two centres coincide.
Vec3 stand_off_away(const World& world, std::uint32_t agent, const AgentMemory& memory);

// m, how much further it has to back out. Zero if it is far enough or that agent has left.
double stand_off_room(const World& world, std::uint32_t agent, const AgentMemory& memory);

// The sidestep of stage 2 and above: sidestep_fraction * cruise along the latched side
// against memory.limiter, made perpendicular to the direction of the aim (the unit of that
// perpendicular part; the agent's lateral axis if the side lies along the aim). If no side is
// latched and the limiter is the detour obstacle, the side the detour plane implies is used.
// Zero below stage 2 or without a limiter or side. The preference shortens it to the speed
// asked for toward the aim, and drops it when the agent has given up (has_given_up) and at
// stage 4 with the route blocked, where it asks for rest (preferred_velocity).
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
