// Internal. From a decision to an order, and to the plan that Memory keeps of it.
// The order, the committed plan and the contingency path that was checked describe the same
// motion; this module is the only place where one is written from the other.
#pragma once

#include <cstdint>

#include "flightweave/guidance.h"
#include "model.h"

namespace flightweave::detail {

// The order for an agent that is not guided: kind None, Status::NoControl, Reason::NotGuided
// (Uncontrolled, Excluded) or ControlLost (authority 0, pilot NoControl); everything else
// default. Its memory keeps no plan.
Guidance no_control_order(const AgentView& agent, Tick tick);

// The order for a guided agent.
//   kind      Hold for candidate::hold; Stop for brake, and for keep once its brake tick has
//             come; Coast when the acceleration is exactly zero; else Velocity
//   velocity  commit_start (path.h); acceleration and commit_time per guidance.h
//   target_*  the agent's target and offset (filled for every kind when the target is valid)
//   caps      speed_cap = cruise in force, acceleration_cap = planning acceleration,
//             rest_velocity and fallback_brake of the chosen contingency
//   validity  issued_tick = tick, valid_until_tick = candidate.brake_tick
//   status    the most severe of: UnavoidableConflict (tier 3, 4), Blocked (stall stage 4),
//             MissingTarget / StaleTarget (target), LimitedAuthority (derated this tick),
//             Waiting (stall stage >= 1, or rest velocity kept), else Valid
//   reason    the cause of that status; for Valid, why the order differs from the preferred
//             one (limiter kind), else the preference's reason
//   phase     Hold; Recover (tier >= 3 or keep chosen over preferred); Yield (Waiting);
//             Avoid (a candidate other than hold, preferred, repeat or coast was chosen
//             because of a limiter); else the preference's phase
//   host_assist  Blocked or UnavoidableConflict
//   diagnosis limiter, closest time and gap, violation time from the evaluation
Guidance make_order(const World& world, std::uint32_t agent, const Preference& preference,
                    const Decision& decision, const AgentMemory& memory, bool derated);

// Writes the chosen plan into `memory`: has_plan, order kind, plan_tick, brake_tick, the
// shifted schedule (orders still in flight after this tick, then the chosen acceleration),
// rest velocity, fallback brake, response delay, hold allowance, the planned position and
// velocity one tick ahead (state_at(contingency, dt)), intent velocity, candidate index,
// limiter, phase, status and reason.
void commit_plan(const World& world, std::uint32_t agent, const Decision& decision,
                 const Guidance& order, AgentMemory& memory);

// Clears the plan of an agent that is not guided (keeps id, group, traits and sides).
void clear_plan(AgentMemory& memory);

}  // namespace flightweave::detail
