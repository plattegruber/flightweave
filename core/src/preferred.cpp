// Module "preferred": the preferred velocity, composed in priority order from the goal, the
// style, the stall sidestep, the corridor, the detour and the cruise cap.
#include "preferred.h"

#include <cmath>

#include "arrival.h"
#include "berth.h"
#include "detour.h"
#include "flock.h"
#include "hashing.h"
#include "progress.h"
#include "route.h"

namespace flightweave::detail {

namespace {

const GroupView* group_of(const World& world, const AgentView& agent) {
    return agent.group != npos ? &world.groups[agent.group] : nullptr;
}

// cruise_speed() with the leg length given, so that preferred_velocity can use the value it
// has just updated whichever AgentMemory object it was handed.
double cruise_for(const World& world, const AgentView& agent, const Traits& traits,
                  double route_speed_cap, double leg_length) {
    double cruise = agent.planning.speed_cap * traits.speed_factor;
    const GroupView* group = group_of(world, agent);
    if (group != nullptr && group->in != nullptr && group->in->style.cruise_speed < cruise) {
        cruise = group->in->style.cruise_speed;
    }
    if (route_speed_cap < cruise) {
        cruise = route_speed_cap;
    }
    if (has_goal(agent)) {
        double leg = leg_speed_cap(leg_length, agent.planning.arrival_brake,
                                   world.config->routing.brake_leg_fraction);
        // The leg cap is about room to brake and turn on the way to the slot. It must not
        // stop a member that is on its slot from riding it: in a rotating frame the slot
        // itself moves at w x r relative to the rest velocity, and a leg of zero length would
        // otherwise cap the member below the speed of its own station.
        const double riding = length(agent.target.velocity - agent.target.rest_velocity);
        if (agent.dock != npos || agent.rides || agent.give_way.room) {
            // The staging point rides with the owner, and so may a slot beside it, or the place an
            // agent is led to from there (room.h): to get there takes more than its own speed.
            leg = leg + riding;
        } else if (leg < riding) {
            leg = riding;
        }
        if (leg < cruise) {
            cruise = leg;
        }
    }
    return cruise > 0.0 ? cruise : 0.0;
}

// The persistent lateral axis, carried along: kept perpendicular to the heading (unit, in the
// rest frame) by removing what has turned into it. It is left alone when it is already
// perpendicular to rounding, so that a steady heading leaves Memory bit for bit unchanged.
void carry_lateral_axis(AgentMemory& memory, Vec3 heading, std::uint64_t seed, Id id) {
    if (memory.lateral_axis == Vec3{}) {
        memory.lateral_axis = hashed_unit_vector(seed, id, no_id, channel::lateral_axis);
    }
    const double into = dot(memory.lateral_axis, heading);
    if (into < 1e-9 && into > -1e-9 && !(memory.lateral_axis == Vec3{})) {
        return;
    }
    const Vec3 across = memory.lateral_axis - heading * into;
    if (length_squared(across) > 1e-12) {
        memory.lateral_axis = normalized(across);
        return;
    }
    // The heading has turned onto the axis itself: take a new one, seeded as before.
    const Vec3 fresh = hashed_perpendicular(heading, seed, id, no_id, channel::lateral_axis);
    if (!(fresh == Vec3{})) {
        memory.lateral_axis = fresh;
    }
}

// Share of Selection::coast_deadband within which an agent that is Blocked in front of a
// blocked route is left to coast (preferred_velocity, after the detour).
constexpr double stranded_deadband_share = 0.02;

// Coast latch with hysteresis: a velocity error inside the deadband is left alone, and stays
// left alone until it exceeds twice the deadband. Never while a feedforward is being tracked:
// dropping it would let the error grow and the latch chatter.
void update_coasting(AgentMemory& memory, const Preference& preference, Vec3 velocity,
                     double deadband) {
    const double error2 = length_squared(preference.velocity - velocity);
    const double hold = memory.coasting ? 2.0 * deadband : deadband;
    memory.coasting = preference.feedforward == Vec3{} && error2 <= hold * hold;
}

}  // namespace

double cruise_speed(const World& world, std::uint32_t agent, const Traits& traits,
                    double route_speed_cap) {
    return cruise_for(world, world.agents[agent], traits, route_speed_cap,
                      world.memory[agent].leg_length);
}

Preference preferred_velocity(const World& world, std::uint32_t agent, AgentMemory& memory) {
    const AgentView& self = world.agents[agent];
    const Config& config = *world.config;
    const GroupView* group = group_of(world, self);
    const Id id = self.in != nullptr ? self.in->id : no_id;
    // An ungrouped agent has no art direction: default responses, no variation, no flock.
    const bool styled = group != nullptr && group->in != nullptr;
    const Style style = styled ? group->in->style : Style{};
    const Vec3 rest = preference_rest_velocity(self);

    Preference out;

    // --- No goal, or no usable target: keep the present velocity. Coasting under protection
    // is exactly that; nothing is added to it and nothing is capped, so the preferred
    // manoeuvre is zero acceleration and the selection alone decides what else is needed.
    if (!has_goal(self)) {
        out.velocity = self.velocity;
        out.goal_velocity = self.velocity;
        out.cruise = cruise_for(world, self, out.traits, infinity, memory.leg_length);
        out.response_time = style.response_time;
        out.phase = Phase::Transit;
        memory.berth_blocked = false;
        memory.berth_direction = 0;
        memory.berth_extra = 0.0f;
        out.reason = self.target.status == Status::StaleTarget
                             ? Reason::TargetStale
                             : self.target.status == Status::MissingTarget ? Reason::TargetMissing
                                                                           : Reason::NoGoal;
        update_coasting(memory, out, self.velocity, config.selection.coast_deadband);
        return out;
    }

    // --- Leg bookkeeping and the persistent variation, faded out toward the berth.
    const double distance = length(self.target.position - self.point);
    if (distance > memory.leg_length) {
        memory.leg_length = distance;
    }
    out.distance = distance;
    const double fade = berth_fade(distance, style.berth_inner, style.berth_outer);
    if (styled) {
        out.traits = fade_traits(base_traits(world.seed, id, style.variation), fade);
    }
    out.response_time = style.response_time * out.traits.response_factor;

    // --- Where to aim: the next waypoint of the route, or the target itself.
    RouteAim aim;
    if (styled && group->in->waypoint_count > 0) {
        // route_aim reads the frame orientation from the Group; for an anchored frame the
        // orientation in force is the anchor's, which only the GroupView has.
        Group resolved = *group->in;
        resolved.frame.orientation = group->orientation;
        aim = route_aim(resolved, world.snapshot->waypoints, self, memory);
    } else {
        aim.position = self.target.position;
        aim.velocity = self.target.velocity;
        aim.acceleration = self.target.acceleration;
        aim.final_leg = true;
    }
    // A berth behind berths that are taken is flown to round them (berth.h). Not from a
    // station that is being held, nor toward a stand-off (giveway.h), which is no berth.
    BerthRoute berth;
    if (aim.final_leg && !self.give_way.active && !memory.holding) {
        berth = berth_route(world, agent, aim.position, memory.berth_blocked,
                            memory.berth_direction);
    }
    memory.berth_blocked = berth.blocked;
    memory.berth_direction = berth.direction;
    memory.berth_extra = berth.active ? static_cast<float>(berth.remaining - distance) : 0.0f;
    if (berth.active) {
        aim.position = berth.aim;
    }
    const double cruise = cruise_for(world, self, out.traits, aim.speed_cap, memory.leg_length);
    out.cruise = cruise;

    // The seeded lane offset moves the aim sideways (across the line to it), so that members
    // fly their own lanes in transit. It is part of the faded traits: zero at the berth.
    Vec3 to_aim = aim.position - self.point;
    double lane_shift = 0.0;
    {
        const Vec3 along = normalized(to_aim);
        const double spacing = self.spacing > 0.0 ? self.spacing : style.spacing;
        const Vec3 lane = out.traits.lane_offset * (0.25 * spacing);
        // Not on the way round taken berths: that way is laid clear of them as it is.
        if (!berth.active && !(along == Vec3{}) && !(lane == Vec3{})) {
            const Vec3 shift = lane - along * dot(lane, along);
            aim.position = aim.position + shift;
            to_aim = aim.position - self.point;
            lane_shift = length(shift);
        }
    }
    const double aim_distance = length(to_aim);
    const Vec3 direction = aim_distance > 0.0 ? to_aim * (1.0 / aim_distance) : Vec3{};

    // --- 1. Goal.
    Vec3 velocity{};
    if (aim.final_leg) {
        const double settle = 1.0 / style.stiffness;
        const double brake = self.planning.arrival_brake;
        // On the way round taken berths the curve runs on the whole way that is left.
        const double curve =
                arrival_speed(berth.active ? berth.remaining : aim_distance, brake, settle);
        if (curve < cruise) {
            // On the arrival curve. Its own deceleration is fed forward, so the velocity
            // error stays near zero instead of lagging by (response time * deceleration).
            velocity = aim.velocity + direction * curve;
            out.feedforward =
                    aim.acceleration - direction * arrival_deceleration(curve, brake, settle);
            out.phase = Phase::Approach;
            out.reason = Reason::ArrivalBraking;
        } else {
            velocity = aim.velocity + direction * cruise;
            out.feedforward = aim.acceleration;
            out.phase = Phase::Transit;
        }
    } else {
        // A run that ends at a waypoint. Where the run after it has a corridor, the agent
        // slows for the turn: it comes down the arrival curve, not to rest at the waypoint
        // but to the speed at which the turn keeps that corridor (turn_speed, route.h). At
        // full cruise it swung out of the next corridor by several radii at every turn, and
        // the corridor's own pull (step 4) only brought it back afterwards.
        double speed = cruise;
        bool slowing = false;
        if (aim.has_turn && !(direction == Vec3{})) {
            const double settle = 1.0 / style.stiffness;
            const double brake = self.planning.arrival_brake;
            const double turn =
                    turn_speed(aim, direction, lane_shift, brake, out.response_time);
            if (turn < cruise && brake > 0.0) {
                // The arrival curve, moved along so that it reads `turn` where the waypoint
                // counts as reached: s(D) = turn at D = turn (turn + 2 b T) / 2 b.
                const double left = aim_distance > aim.reach ? aim_distance - aim.reach : 0.0;
                const double curve = arrival_speed(
                        left + turn * (turn + 2.0 * brake * settle) / (2.0 * brake), brake,
                        settle);
                if (curve < cruise) {
                    speed = curve;
                    slowing = true;
                    if (left > 0.0) {
                        out.feedforward =
                                -direction * arrival_deceleration(curve, brake, settle);
                    }
                }
            }
        }
        velocity = rest + direction * speed;
        out.phase = Phase::Transit;
        if (slowing) {
            out.reason = Reason::CorridorLimit;
        }
    }
    if (out.phase == Phase::Transit && out.reason == Reason::None &&
        cruise < self.planning.speed_cap * out.traits.speed_factor) {
        out.reason = Reason::SpeedCap;
    }
    // Comfort is a wish. Among agents that shut each other in it closes the last way out. Not
    // for ever: without it nothing keeps an agent in one place among others that stand still.
    const bool given_up = has_given_up(world, memory);
    out.squeeze = (memory.stall_stage >= 3 && !given_up) || berth.through_gap;
    if (berth.active) {
        out.phase = Phase::Detour;
        out.reason = Reason::Detour;
    }
    out.goal_velocity = velocity;

    // --- 2. Style: bounded flock terms, faded near the berth.
    if (styled) {
        const FlockTerms flock = flock_terms(world, agent, style, out.traits, cruise, fade);
        out.cohesion = flock.cohesion;
        out.alignment = flock.alignment;
        out.separation = flock.separation;
        velocity = velocity + flock.total;
    }

    // --- 3. Stall sidestep (zero until the ladder has reached it, and once it has given up).
    // Never faster than the agent is asked to fly at its aim. A share of cruise, it was
    // several times that near the berth, and an agent held up a metre short of it was flown
    // to and fro beside it, a new way with every change of what limited it.
    if (!given_up) {
        const double toward = length(out.goal_velocity - rest);
        out.sidestep = stall_sidestep(world, agent, memory, direction, cruise);
        const double across = length(out.sidestep);
        if (across > toward) {
            out.sidestep = out.sidestep * (toward / across);
        }
    }
    velocity = velocity + out.sidestep;

    // --- 3b. Making room in a stand-off (progress.h): straight away from the other one, as
    // far as it takes, and waiting there for the rest of the time.
    if (const Vec3 away = stand_off_away(world, agent, memory); length_squared(away) > 0.0) {
        const double full = config.progress.sidestep_fraction * cruise;
        const double curve = arrival_speed(stand_off_room(world, agent, memory),
                                           self.planning.arrival_brake, 1.0 / style.stiffness);
        velocity = rest + away * (curve < full ? curve : full);
        out.feedforward = {};
        out.sidestep = {};
    }

    // --- 4. Corridor. An agent that is outside it is not "held inside a corridor": it is
    // steered back all the same, and says that the route is not being flown as given, so
    // that the group asks for a new one while it lasts.
    bool outside = false;
    if (aim.has_corridor) {
        bool limited = false;
        velocity = corridor_limit(aim, self.point, velocity, out.response_time, limited);
        // Outside: past the start of the run and further than the radius from its axis.
        // Behind the start (an agent that has just turned at a waypoint, a little short of
        // it and abreast of its group) it is still joining the run.
        outside = outside_corridor(aim, self.point) &&
                  dot(self.point - aim.corridor_from, aim.corridor_to - aim.corridor_from) > 0.0;
        if (limited && !outside) {
            out.reason = Reason::CorridorLimit;
        }
    }

    // --- 5. Detour, after everything that could steer back into the obstacle.
    const ArrivalPolicy policy = styled ? group->in->arrival : ArrivalPolicy{};
    const DetourResult detour = apply_detour(world, agent, aim.position, velocity, cruise,
                                             out.traits, aim.has_corridor ? &aim : nullptr,
                                             aim.final_leg ? hold_allowance(policy, config) : 0.0,
                                             memory);
    velocity = detour.velocity;
    if (detour.active) {
        out.phase = Phase::Detour;
        out.reason = Reason::Detour;
    }
    if (detour.blocked || outside) {
        out.route_blocked = true;
        out.reason = Reason::RouteBlocked;
    }
    // An aim inside a detour radius is a fault only if it cannot be held there. A berth
    // that can (3 m from a hull, say) is flown to like any other; if the agent stalls on
    // the way, orders.cpp and diagnostics.cpp name this as the cause.
    if (detour.goal_too_close) {
        out.goal_inside_keep_out = true;
        out.reason = Reason::GoalInsideKeepOut;
    } else if (detour.goal_inside) {
        out.goal_near_obstacle = true;
    }
    // Blocked (stall stage 4), and the way on is blocked: the ladder has tried its sidestep and its flip, the
    // host has been asked for help, and there is nothing left for this agent to try. It
    // comes to rest and stays there. Flown on, the sidestep carried it to and fro across the
    // face of what blocks it for as long as that stood there. The stage and the detour are
    // both worked out afresh every tick from where the agent is, so it starts again as soon
    // as the way is open (the route is no longer blocked) or it makes progress.
    const bool stranded = memory.stall_stage >= 4 && detour.blocked;
    if (stranded) {
        velocity = rest;
        out.sidestep = {};
        out.feedforward = {};
    }
    if (detour.blocked && detour.obstacle != npos) {
        out.route_blocker = {Entity::Contact, detour.obstacle};
    } else if (detour.goal_inside && detour.goal_obstacle != npos) {
        out.route_blocker = {Entity::Contact, detour.goal_obstacle};
    }

    // --- 6. Cap, relative to the rest velocity. Shortened, never turned.
    {
        const Vec3 relative = velocity - rest;
        const double speed2 = length_squared(relative);
        if (speed2 > cruise * cruise) {
            velocity = rest + relative * (cruise / std::sqrt(speed2));
        }
    }
    out.velocity = velocity;

    if (self.beside != npos && !self.give_way.active) {
        out.phase = Phase::Transit;
        out.reason = Reason::NoGoal;  // nowhere the host sent it (dock.h, dock_targets)
    }

    // --- Latches.
    // A stand-off (giveway.h) is not a station: nothing is held there.
    // (One that stays beside an owner has its goal where it is: held, it would keep what speed the
    // tolerances leave it, and drift.)
    out.wants_hold = aim.final_leg && !self.give_way.active && self.beside == npos &&
                     (inside_arrival(self, policy) ||
                      (memory.holding && !hold_lost(self, policy, config)));
    {
        // The heading is only meaningful while the agent is asked to move: near the slot the
        // direction of a millimetre of error would spin the axis for nothing.
        const Vec3 relative = velocity - rest;
        const double floor = 0.02 * self.planning.speed_cap;
        if (length_squared(relative) > floor * floor) {
            carry_lateral_axis(memory, normalized(relative), world.seed, id);
        } else if (memory.lateral_axis == Vec3{}) {
            memory.lateral_axis = hashed_unit_vector(world.seed, id, no_id, channel::lateral_axis);
        }
    }
    // The deadband suits a velocity that is tracked in passing. For an agent that is to stand
    // until its host has helped it, coasting at up to the deadband (5 cm/s) is a drift of
    // three metres a minute: it is braked to a fiftieth of that before it is left alone.
    update_coasting(memory, out, self.velocity,
                    stranded ? stranded_deadband_share * config.selection.coast_deadband
                             : config.selection.coast_deadband);
    return out;
}

}  // namespace flightweave::detail
