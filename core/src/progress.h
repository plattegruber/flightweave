// Internal. Progress detection: noticing that an agent is stuck, escalating in fixed steps,
// and latching arrival. Sides change only here, at most once per cooldown, so an agent can
// neither alternate sides nor freeze for ever without saying so.
#pragma once

#include <cstdint>

#include "flightweave/settings.h"
#include "model.h"

namespace flightweave::detail {

// The stall ladder, once per tick per guided agent, BEFORE its preference is built.
// Progress means the distance to the target fell Progress::progress_epsilon below
// memory.best_remaining; that resets the ladder (stage 0, progress_tick = tick).
// An agent that is holding, has no goal or no valid target never stalls.
// Without progress for t seconds ((tick - progress_tick) * dt):
//   t >= waiting_after   stage 1: Status::Waiting, Reason::Stalled
//   t >= sidestep_after  stage 2: the preference gains a sidestep (stall_sidestep)
//   t >= flip_after      stage 3: flip the passing side against memory.limiter (or the detour
//                        normal if the limiter is the detour obstacle), once, and not within
//                        flip_cooldown of the last flip; Reason::SideFlipped
//   t >= blocked_after   stage 4: Status::Blocked, host assistance requested
// Returns the stage.
std::uint8_t update_stall(const AgentView& agent, AgentMemory& memory, const Config& config,
                          Tick tick, double dt);

// The sidestep of stage 2 and above: sidestep_fraction * cruise along the latched side
// against memory.limiter, made perpendicular to the direction of the aim. Zero below stage 2
// or without a limiter or side.
Vec3 stall_sidestep(const World& world, std::uint32_t agent, const AgentMemory& memory,
                    Vec3 aim_direction, double cruise);

// Arrival latch, once per tick per guided agent, AFTER its decision:
//   inside   = inside_arrival (arrival.h); hold_since restarts whenever it becomes true
//   arrived  = inside for ArrivalPolicy::hold_time without a break
//   holding  = the hold candidate was chosen this tick
// An agent without a group uses a default ArrivalPolicy.
void update_arrival(const AgentView& agent, const ArrivalPolicy& policy, bool chose_hold,
                    AgentMemory& memory, Tick tick, double dt);

}  // namespace flightweave::detail
