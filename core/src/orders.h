// Internal. From a decision to an order, and to the plan that Memory keeps of it.
// The order, the committed plan and the contingency path that was checked describe the same
// motion; this module is the only place where one is written from the other.
#pragma once

#include <cstdint>

#include "flightweave/guidance.h"
#include "model.h"

namespace flightweave::detail {

// The order for an agent that is not guided: kind None, Status::NoControl, Reason::NotGuided
// (Uncontrolled, Excluded) or ControlLost (authority 0, pilot NoControl); id set, issued_tick
// and valid_until_tick both `tick`; everything else default. Its memory keeps no plan.
Guidance no_control_order(const AgentView& agent, Tick tick);

// The order for a guided agent.
//   kind      Hold for candidate::hold; Stop for brake, and for keep once its brake tick has
//             come (candidate.brake_tick <= tick); Coast when the acceleration is exactly
//             zero; else Velocity
//   in flight the first `latency_ticks` entries of the last plan's schedule that are still
//             ahead (index tick - plan_tick onward), zero where it has run out
//   velocity  commit_start (path.h); acceleration and commit_time per guidance.h
//   target_*  the agent's target and offset (filled for every kind when the target is valid)
//   caps      speed_cap = cruise in force, or the largest speed of the order's own reference
//             relative to the rest velocity if that is more (not for Hold);
//             acceleration_cap = the larger of the planning acceleration, the planning
//             share of the braking and fallback_brake (the expiry branch must fit under it),
//             rest_velocity and fallback_brake of the chosen contingency (for keep: the
//             remembered brake of the plan it continues, which is never above this tick's
//             planning brake: limit_plan_brake)
//   validity  issued_tick = tick, valid_until_tick = candidate.brake_tick, not before tick
//   status    the most severe of: UnavoidableConflict (tier 3, 4), Blocked (stall stage 4),
//             MissingTarget / StaleTarget (target), LimitedAuthority (derated this tick),
//             Waiting (stall stage >= 1, or rest velocity kept), else Valid
//   reason    the cause of that status (a conflict is InvariantLost for tier 4 unless the
//             limiter is a contact, else ConflictImminent; Waiting is RestTransition before
//             GoalInsideKeepOut / RouteBlocked (the preference knows why it cannot arrive)
//             before SideFlipped / Stalled); for Valid: NoCleanStop (tier 1), ContingencyKept (keep),
//             why the order differs from the preferred one (limiter kind), else the
//             preference's reason
//   phase     Hold; Recover (tier >= 3 or keep chosen over preferred); Yield (stalled or
//             rest velocity kept, whatever status outranks Waiting);
//             Avoid (a candidate other than hold, preferred, repeat or coast was chosen
//             because of a limiter); else the preference's phase
//   host_assist  Blocked or UnavoidableConflict
//   diagnosis limiter, closest time and gap, violation time from the evaluation; with no
//             limiter there, for a stalled agent what its preferred manoeuvre ran into (a
//             failed check or a body inside the comfort gap), else the preference's route
//             blocker or the obstacle being routed round
//   docking   an agent with a dock: approach_order() (approach.h) if it is in the corridor, then
//             dock_order() (dock.h). One that makes room beside a docking: Waiting, MakingRoom
Guidance make_order(const World& world, std::uint32_t agent, const Preference& preference,
                    const Decision& decision, const AgentMemory& memory, bool derated);

// Writes the chosen plan into `memory`: has_plan, order kind, plan_tick, brake_tick, the
// shifted schedule (orders still in flight after this tick, then the chosen acceleration),
// rest velocity, fallback brake, response delay, hold allowance, the planned position and
// velocity one tick ahead (state_at(contingency, dt)), intent velocity, candidate index,
// limiter, phase, status and reason. The schedule's last entry is the candidate's acceleration
// (a Stop order's own is zero, its checked path brakes through the commit). A keep leaves the
// remembered response delay as it was; hold allowance is non-zero only for a Hold.
void commit_plan(const World& world, std::uint32_t agent, const Decision& decision,
                 const Guidance& order, AgentMemory& memory);

// Clears the plan of an agent that is not guided, with its stall and arrival latches (keeps
// id, group, lateral axis, sides, route and detour latches, authority and the flip record).
// Status NoControl, Reason::None: the caller copies the reason from the order if it wants it.
void clear_plan(AgentMemory& memory);

}  // namespace flightweave::detail
