// Module "orders": from a decision to an order and to the plan Memory keeps of it. Specified
// in orders.h.
//
// Three things describe the motion an agent was certified for: the candidate that selection
// chose (its acceleration, rest velocity, brake tick), the contingency path that was swept
// (World::contingency), and the plan in AgentMemory from which the next tick rebuilds the
// remainder of that path. The order is written from the candidate, the plan from the order
// and the candidate, and the planned state from the path itself. Nothing is recomputed, clamped
// or smoothed on the way.
#include "orders.h"

#include <array>
#include <cstddef>
#include <span>

#include "approach.h"
#include "arrival.h"
#include "dock.h"
#include "path.h"

namespace flightweave::detail {

namespace {

// Accelerations already on their way to the pilot: in_flight_schedule (path.h), the one
// definition shared with candidates and selection.
struct InFlight {
    std::array<Vec3, max_latency_ticks> acceleration{};
    std::uint32_t count = 0;

    std::span<const Vec3> view() const { return {acceleration.data(), count}; }
};

InFlight in_flight(const AgentMemory& memory, Tick tick, std::uint32_t latency_ticks) {
    InFlight out;
    out.count = in_flight_schedule(memory, tick, latency_ticks, out.acceleration);
    return out;
}

// The group's policy; an agent without a group uses the default one.
ArrivalPolicy arrival_policy(const World& world, const AgentView& agent) {
    if (agent.group < world.groups.size() && world.groups[agent.group].in != nullptr) {
        return world.groups[agent.group].in->arrival;
    }
    return {};
}

// Did something stand in the way of this manoeuvre: a failed check, a pass on the wrong side,
// or a body inside the comfort gap (required + comfort_margin + closing_time_margin * closing
// speed, select.h)? Only reasons and phases are derived from this, never an order.
bool impeded(const Evaluation& evaluation, const Selection& selection) {
    if (evaluation.tier != tier::clear || evaluation.wrong_side) {
        return true;
    }
    if (evaluation.limiter.kind == Entity::None) {
        return false;
    }
    const double closing = evaluation.closing_speed > 0 ? evaluation.closing_speed : 0.0;
    return evaluation.closest_gap < evaluation.required_gap + selection.comfort_margin +
                                            selection.closing_time_margin * closing;
}

// Why an agent deviates for `body`.
Reason avoid_reason(const World& world, const AgentView& self, BodyRef body) {
    if (body.kind == Entity::Agent && body.index < world.agents.size()) {
        const AgentView& other = world.agents[body.index];
        if (!other.guided) {
            return Reason::AvoidTraffic;  // uncontrolled: traffic that never yields
        }
        if (other.in != nullptr && self.in != nullptr && other.in->priority > self.in->priority) {
            return Reason::YieldPriority;
        }
        return Reason::AvoidAgent;
    }
    if (body.kind == Entity::Contact && body.index < world.contacts.size()) {
        return world.contacts[body.index].obstacle ? Reason::AvoidObstacle : Reason::AvoidTraffic;
    }
    return Reason::None;
}

// The keep candidate after its brake tick, and the brake candidate, are Stop orders.
bool is_stop(const Candidate& chosen, Tick tick) {
    return chosen.index == candidate::brake ||
           (chosen.index == candidate::keep && chosen.brake_tick <= tick);
}

}  // namespace

Guidance no_control_order(const AgentView& agent, Tick tick) {
    Guidance order;  // kind None, Status::NoControl, Phase::Inactive
    if (agent.in != nullptr) {
        order.id = agent.in->id;
        order.reason = agent.in->state == FlightState::Active ? Reason::ControlLost
                                                              : Reason::NotGuided;
    } else {
        order.reason = Reason::NotGuided;
    }
    // Stamped so a host can tell a fresh "no control" from a stale one; it expires at once.
    order.issued_tick = tick;
    order.valid_until_tick = tick;
    return order;
}

Guidance make_order(const World& world, std::uint32_t agent, const Preference& preference,
                    const Decision& decision, const AgentMemory& memory, bool derated) {
    const AgentView& self = world.agents[agent];
    const Config& config = *world.config;
    const Candidate& chosen = decision.chosen;
    const Evaluation& evaluation = decision.evaluation;
    const bool keep = chosen.index == candidate::keep && memory.has_plan;

    Guidance order;
    order.id = self.in->id;

    // --- Kind.
    if (chosen.index == candidate::hold) {
        order.kind = OrderKind::Hold;
    } else if (is_stop(chosen, world.tick)) {
        order.kind = OrderKind::Stop;
    } else if (chosen.acceleration == Vec3{}) {
        order.kind = OrderKind::Coast;
    } else {
        order.kind = OrderKind::Velocity;
    }

    // --- Reference motion. The velocity at second 0 is where the commit begins once the
    // orders still in flight have had their effect: the same start the candidate's paths
    // were built from.
    const InFlight flying = in_flight(memory, world.tick, self.planning.latency_ticks);
    PlanStart start;
    start.position = self.position;
    start.velocity = self.velocity;
    start.in_flight = flying.view();
    start.dt = world.dt;
    start.radius = self.radius;
    order.velocity = commit_start(start).velocity;
    if (order.kind == OrderKind::Velocity) {
        order.acceleration = chosen.acceleration;
        order.commit_time = world.dt;
    }

    // --- Target: for every kind, so a pilot can see where the agent is bound.
    const bool has_target = self.target.status == Status::Valid && self.target.has_goal;
    if (has_target) {
        const ArrivalPolicy policy = arrival_policy(world, self);
        // Where the point is when the order takes hold. The timeline of an order counts from
        // its receipt, latency_ticks periods after the snapshot, and the pilot advances the
        // point from there: the point of the snapshot instant would leave a lagged pilot on
        // station frame speed * latency behind its slot. Guidance::velocity allows for the
        // same delay through the orders still in flight.
        const double lead = static_cast<double>(self.planning.latency_ticks) * world.dt;
        order.target_position = self.target.position + self.target.velocity * lead +
                                self.target.acceleration * (0.5 * lead * lead);
        order.target_velocity = self.target.velocity + self.target.acceleration * lead;
        order.target_acceleration = self.target.acceleration;
        order.target_offset = self.target.offset;
        order.position_tolerance = policy.position_tolerance;
        order.velocity_tolerance = policy.speed_tolerance;
    }
    order.group = self.in->group;
    order.anchor_kind = self.target.anchor_kind;
    order.anchor = self.target.anchor;
    order.control_point = self.in->control_point;

    // --- Caps and the expiry branch. The keep candidate IS the remainder of the last plan,
    // so it expires the way that plan brakes out: with the brake remembered for it, which
    // step() has already limited to what the body can do now (limit_plan_brake), so it is
    // never above this tick's planning value.
    order.rest_velocity = chosen.rest_velocity;
    // The cruise in force binds the preferred motion. The candidates are limited by the
    // planning speed alone, so avoidance (or a start above cruise) can take the reference
    // above it; the cap is then the fastest that reference gets, so that a pilot which
    // enforces the cap can always follow the reference. Relative to the rest velocity the
    // speed of a reference is largest at the start or at the end of its commit: it is
    // linear in between and brakes towards the rest velocity afterwards. A Hold has no such
    // reference: its cap limits the closing on the target point.
    order.speed_cap = preference.cruise;
    if (order.kind != OrderKind::Hold) {
        const double at_start = length(order.velocity - order.rest_velocity);
        const double at_end = length(order.velocity + order.acceleration * order.commit_time -
                                     order.rest_velocity);
        if (at_start > order.speed_cap) {
            order.speed_cap = at_start;
        }
        if (at_end > order.speed_cap) {
            order.speed_cap = at_end;
        }
    }
    order.fallback_brake = keep ? memory.fallback_brake : self.planning.contingency_brake;
    // The cap is the most this order can ask of the pilot: the planning acceleration, the
    // planning share of the braking (a commit against the motion may use it, and for an
    // agent that brakes harder than it accelerates that is more than either of the others),
    // and the expiry brake.
    const double braking_share = config.safety.acceleration_fraction *
                                 self.in->ability.max_braking * self.planning.scale;
    order.acceleration_cap = self.planning.acceleration;
    if (braking_share > order.acceleration_cap) {
        order.acceleration_cap = braking_share;
    }
    if (order.fallback_brake > order.acceleration_cap) {
        order.acceleration_cap = order.fallback_brake;
    }
    order.issued_tick = world.tick;
    // A Stop is the expiry branch from second 0. Its brake tick may lie in the past (keep
    // after expiry); the order never claims a validity that ends before it was issued.
    order.valid_until_tick = chosen.brake_tick > world.tick ? chosen.brake_tick : world.tick;

    // --- Status: the most severe that applies. Status values ascend in severity.
    const bool conflict = evaluation.tier >= tier::conflict;
    const bool stalled = memory.stall_stage >= 1;
    const bool blocked = memory.stall_stage >= 4;
    const bool flipped = memory.stall_stage == 3 && memory.has_flipped &&
                         memory.flip_tick >= memory.progress_tick;
    // A stalled agent whose aim lies inside an obstacle's detour radius: that is why nothing
    // routes it round. One that cannot hold the aim at all says so stalled or not.
    const bool goal_in_keep_out = preference.goal_inside_keep_out ||
                                  (stalled && preference.goal_near_obstacle);
    const bool deviates = chosen.index != candidate::hold && chosen.index != candidate::preferred;
    const bool because_of_limiter = deviates && impeded(decision.preferred, config.selection);
    // What the preferred manoeuvre ran into, else what the chosen one comes closest to.
    const BodyRef cause = decision.preferred.limiter.kind != Entity::None
                                  ? decision.preferred.limiter
                                  : evaluation.limiter;

    if (conflict) {
        order.status = Status::UnavoidableConflict;
        // Tier 4 is a lost invariant. Between cooperating agents that is InvariantLost; lost
        // against an obstacle it is reported like any other conflict with something that will
        // not move aside. Tier 3 is a predicted conflict with traffic.
        const bool with_agent = evaluation.limiter.kind != Entity::Contact;
        order.reason = evaluation.tier >= tier::invariant_lost && with_agent
                               ? Reason::InvariantLost
                               : Reason::ConflictImminent;
    } else if (blocked) {
        order.status = Status::Blocked;
        order.reason = goal_in_keep_out          ? Reason::GoalInsideKeepOut
                       : preference.route_blocked ? Reason::RouteBlocked
                                                  : Reason::Stalled;
    } else if (self.target.status == Status::MissingTarget) {
        order.status = Status::MissingTarget;
        order.reason = Reason::TargetMissing;
    } else if (self.target.status == Status::StaleTarget) {
        order.status = Status::StaleTarget;
        order.reason = Reason::TargetStale;
    } else if (derated) {
        order.status = Status::LimitedAuthority;
        order.reason = self.in->feedback.status == PilotStatus::Saturated
                               ? Reason::PilotSaturated
                               : Reason::AuthorityReduced;
    } else if (decision.kept_rest_velocity) {
        order.status = Status::Waiting;
        order.reason = Reason::RestTransition;  // the cause, even if progress stalled meanwhile
    } else if (self.give_way.active) {
        // Off its station on purpose, until the body it gives way to has gone by.
        order.status = Status::Waiting;
        order.reason = self.give_way.room ? Reason::MakingRoom
                                          : avoid_reason(world, self, self.give_way.body);
    } else if (stalled) {
        order.status = Status::Waiting;
        // What it is waiting for, if the preference knows: a goal it must not enter or a
        // route it cannot fly are the cause from the first second, not only once Blocked.
        order.reason = goal_in_keep_out          ? Reason::GoalInsideKeepOut
                       : preference.route_blocked ? Reason::RouteBlocked
                       : flipped                  ? Reason::SideFlipped
                                                  : Reason::Stalled;
    } else {
        order.status = Status::Valid;
        order.reason = preference.reason;
        if (order.kind == OrderKind::Hold && order.reason == Reason::GoalInsideKeepOut) {
            order.reason = Reason::None;  // it is holding the goal: nothing keeps it out
        }
        if (evaluation.tier == tier::no_clean_stop) {
            order.reason = Reason::NoCleanStop;
        } else if (chosen.index == candidate::keep) {
            order.reason = Reason::ContingencyKept;
        } else if (because_of_limiter) {
            const Reason avoiding = avoid_reason(world, self, cause);
            if (avoiding != Reason::None) {
                order.reason = avoiding;
            }
        }
        if (order.reason == Reason::None && !self.target.has_goal) {
            order.reason = Reason::NoGoal;
        }
    }

    // --- Phase.
    if (order.kind == OrderKind::Hold) {
        order.phase = Phase::Hold;
    } else if (conflict || chosen.index == candidate::keep) {
        order.phase = Phase::Recover;
    } else if (stalled || decision.kept_rest_velocity || self.give_way.active) {
        order.phase = Phase::Yield;
    } else if (because_of_limiter && chosen.index != candidate::repeat &&
               chosen.index != candidate::coast) {
        order.phase = Phase::Avoid;
    } else {
        order.phase = preference.phase;
    }

    order.host_assist =
            order.status == Status::Blocked || order.status == Status::UnavoidableConflict;

    // --- Diagnosis. The body the chosen manoeuvre comes closest to; if selection met nothing,
    // whatever shaped the preference instead: the contact that blocks the route, or the
    // obstacle being routed round.
    Named limiter = name_of(world, evaluation.limiter);
    if (limiter.kind == Entity::None && stalled) {
        // An agent that has stopped making progress usually stands still, and standing still
        // meets nothing. What keeps it there is the body its preferred manoeuvre runs into: a
        // failed check, or a neighbour inside the comfort gap that makes moving on cost more
        // than waiting. Name that one, so that a stall says what it is waiting for and the
        // stall ladder (progress.h) has something to step round and to flip against.
        limiter = name_of(world, decision.preferred.limiter);
    }
    if (limiter.kind == Entity::None) {
        limiter = name_of(world, preference.route_blocker);
    }
    if (limiter.kind == Entity::None && preference.phase == Phase::Detour &&
        memory.detour_obstacle != no_id) {
        limiter = {Entity::Contact, memory.detour_obstacle};
    }
    order.limiting_kind = limiter.kind;
    order.limiting_id = limiter.id;
    order.time_to_closest = evaluation.closest_time;
    order.closest_gap = evaluation.closest_gap;
    order.time_to_violation = conflict ? evaluation.violation_time : infinity;

    // --- Release B: led out of the way of a docking; and what the socket has to say to it.
    if (self.give_way.active && self.give_way.room && order.reason == Reason::MakingRoom) {
        const Named who = name_of(world, self.give_way.body);
        order.limiting_kind = who.kind;
        order.limiting_id = who.id;
    }
    if (self.dock != npos) {
        const DockView& dock = world.docks[self.dock];
        const DockMemory& docking = world.dock_memory[self.dock];
        if (in_corridor(docking)) {
            approach_order(world, dock, docking, decision, order);
        }
        dock_order(world, dock, docking, order);
    }
    return order;
}

void commit_plan(const World& world, std::uint32_t agent, const Decision& decision,
                 const Guidance& order, AgentMemory& memory) {
    const AgentView& self = world.agents[agent];
    const Candidate& chosen = decision.chosen;
    // Read from the old plan before anything of it is overwritten.
    const bool keep = chosen.index == candidate::keep && memory.has_plan;
    const InFlight flying = in_flight(memory, world.tick, self.planning.latency_ticks);

    memory.guided = true;
    memory.has_plan = true;
    memory.order = order.kind;
    memory.plan_tick = world.tick;
    memory.brake_tick = order.valid_until_tick;

    // The schedule: what is still in flight, then this tick's own acceleration. That last
    // entry is the CANDIDATE's, not the order's: a Stop order carries zero acceleration, but
    // its checked path brakes through the commit period, and the remainder built from this
    // schedule next tick must be that path. A hold rides its slot and has none.
    memory.schedule = {};
    for (std::uint32_t k = 0; k < flying.count; ++k) {
        memory.schedule[k] = flying.acceleration[k];
    }
    memory.schedule[flying.count] =
            order.kind == OrderKind::Hold ? Vec3{} : chosen.acceleration;
    memory.schedule_count = static_cast<std::uint8_t>(flying.count + 1);

    // The expiry branch, exactly as ordered. For keep the order repeated the remembered rest
    // velocity and brake, and the response delay that plan was certified with stays as well.
    memory.rest_velocity = order.rest_velocity;
    memory.fallback_brake = order.fallback_brake;
    if (!keep) {
        memory.response_delay = self.planning.response_delay;
    }
    memory.hold_allowance = order.kind == OrderKind::Hold
                                    ? hold_allowance(arrival_policy(world, self), *world.config)
                                    : 0.0;

    // Where the checked path puts the body one tick from now; next tick's tracking error is
    // measured against it (planning_limits.h).
    const PathState ahead = state_at(world.contingency[agent], world.dt);
    memory.planned_position = ahead.position;
    memory.planned_velocity = ahead.velocity;

    memory.intent_velocity = chosen.intent_velocity;
    memory.candidate_index = chosen.index;
    memory.limiter_kind = order.limiting_kind;
    memory.limiter_id = order.limiting_id;
    memory.phase = order.phase;
    memory.status = order.status;
    memory.reason = order.reason;
}

void clear_plan(AgentMemory& memory) {
    const AgentMemory blank{};
    memory.guided = false;

    memory.has_plan = false;
    memory.order = OrderKind::None;
    memory.plan_tick = blank.plan_tick;
    memory.brake_tick = blank.brake_tick;
    memory.schedule_count = 0;
    memory.schedule = {};
    memory.rest_velocity = {};
    memory.fallback_brake = 0;
    memory.response_delay = 0;
    memory.hold_allowance = 0;
    memory.planned_position = {};
    memory.planned_velocity = {};
    memory.intent_velocity = {};
    memory.candidate_index = 0;
    memory.coasting = false;

    // It is not being flown toward anything: no stall to time, no station kept. The flip
    // record stays, so the cooldown still holds if control comes back.
    memory.best_remaining = blank.best_remaining;
    memory.last_remaining = blank.last_remaining;
    memory.last_to_target = blank.last_to_target;
    memory.stand_off_id = no_id;
    memory.stand_off_tick = 0;
    memory.berth_blocked = false;
    memory.berth_direction = 0;
    memory.berth_extra = 0;
    memory.progress_tick = blank.progress_tick;
    memory.stall_stage = 0;
    memory.limiter_kind = Entity::None;
    memory.limiter_id = no_id;
    memory.holding = false;
    memory.hold_since = blank.hold_since;
    memory.inside = false;
    memory.arrived = false;

    memory.phase = Phase::Inactive;
    memory.status = Status::NoControl;
    memory.reason = Reason::None;
}

}  // namespace flightweave::detail
