// Module "approach", release B: one agent in one corridor. Contracts are in approach.h.
#include "approach.h"

#include <cmath>

#include "arrival.h"
#include "bounds.h"
#include "canonical.h"
#include "dock.h"
#include "dodge.h"
#include "flightweave/pilot.h"
#include "path.h"
#include "planning_limits.h"
#include "select.h"
#include "socket.h"
#include "sweep.h"

namespace flightweave::detail {
namespace {

constexpr double forecast_step = 0.25;   // s
constexpr int max_forecast_steps = 400;
constexpr double forecast_arrived = 0.02;  // m: the braking curve ends in an exponential
constexpr double standing_drift = 0.1;     // m, by which a body that stands there may come nearer
constexpr double near_depth = 1.0;       // m: entry_test looks closer up to here
constexpr int near_depths = 10;          // in steps of a tenth of it
constexpr double far_depth_step = 0.5;   // m
constexpr int max_depths = 200;
constexpr int max_speeds = 3;            // approach_speed, and its half, and its quarter
constexpr double step_out = 0.1;         // m: how closely depth_to_part_at looks
constexpr int max_steps_out = 20;
// m. A dodge is flown by release A's selection, not by the plain manoeuvre it is judged by.
constexpr double dodge_margin = 1.0;
// In steps of forecast_step: how much later than now one that stays may still leave.
constexpr std::array<int, 12> later_steps{4, 8, 12, 16, 24, 32, 44, 60, 80, 120, 180, 240};
constexpr int finer_speeds = 2;          // then twice the middle to the next larger one

const DockMemory& memory_of(const World& world, const DockView& dock) {
    return world.dock_memory[world.agents[dock.agent].dock];
}

double order_coast_time(const World& world) {
    return static_cast<double>(world.config->safety.order_grace_ticks) * world.dt;
}

// The gains of the law: with a long period less than Config says.
struct Gains {
    double speed = 0;     // 1/s
    double position = 0;  // 1/s
    double brake = 0;     // m/s^2, B of approach.h
    double settle = 0;    // s, 1 / position: g = B * settle

    // The braking curve of the way in (arrival.h) at `depth` >= 0.
    double curve(double depth) const { return arrival_speed(depth, brake, settle); }
};

Gains approach_gains(const World& world, const Planning& planning) {
    const DockingPolicy& policy = world.config->docking;
    Gains gains;
    const double fastest = 0.5 / world.dt;
    gains.speed = policy.speed_gain < fastest ? policy.speed_gain : fastest;
    gains.position =
            policy.position_gain < 0.5 * gains.speed ? policy.position_gain : 0.5 * gains.speed;
    gains.brake = policy.approach_brake_fraction * planning.acceleration;
    gains.settle = 1.0 / gains.position;
    return gains;
}

// The pilot errs by a share of what it does. DockView::uncertainty has the share of the contingency
// brake; but the way out pushes with no more than retreat_push, and only its brake, and perhaps
// what is committed or in flight, is more than that. The same for a body that accelerates as it
// brakes.
void allow_for_pilot(const World& world, const Planning& planning, double declared,
                     RetreatQuery& query) {
    double most = query.commit_time > 0 ? length(query.commit) : 0.0;
    for (const Vec3& earlier : query.in_flight) {
        const double size = length(earlier);
        most = size > most ? size : most;
    }
    most = most > query.push ? most : query.push;
    most = most < query.brake ? most : query.brake;
    const double spared =
            world.config->docking.pilot_uncertainty * (planning.contingency_brake - most);
    query.uncertainty = declared - spared;
    query.brake_uncertainty = spared;
}

// What every way out of this agent has in common; the commit is the caller's, by commit_to().
RetreatQuery retreat_query(const World& world, const DockView& dock,
                           std::span<const Vec3> in_flight) {
    const AgentView& me = world.agents[dock.agent];
    RetreatQuery query;
    query.position = me.position;
    query.velocity = me.velocity;
    query.in_flight = in_flight;
    query.dt = world.dt;
    query.coast_time = order_coast_time(world);
    query.response = me.planning.response_delay;
    query.owner = dock.owner;
    query.shape = dock.shape;
    query.arm = rotate(dock.owner.orientation * dock.shape.orientation, me.in->control_point);
    query.tilt = dock.shoe.angle_error;
    query.keep_out = dock.keep_out;
    query.brake = me.planning.contingency_brake;
    query.push = me.planning.retreat_push;
    query.speed_cap = me.planning.speed_cap;
    allow_for_pilot(world, me.planning, dock.uncertainty, query);
    query.dwell = world.config->safety.traffic_dwell;
    query.radius = me.radius;
    return query;
}

void commit_to(const World& world, const DockView& dock, Vec3 acceleration, double seconds,
               RetreatQuery& query) {
    query.commit = acceleration;
    query.commit_time = seconds;
    allow_for_pilot(world, world.agents[dock.agent].planning, dock.uncertainty, query);
}

std::span<const Vec3> flying(const ApproachHead& head) {
    return {head.in_flight.data(), head.in_flight_count};
}

RetreatQuery retreat_query(const World& world, const DockView& dock, const ApproachHead& head) {
    RetreatQuery query = retreat_query(world, dock, flying(head));
    query.slip = head.slip;
    query.drift = head.drift;
    return query;
}

double in_flight_time(const World& world, const DockView& dock) {
    return static_cast<double>(world.agents[dock.agent].planning.latency_ticks) * world.dt;
}

// m/s^2, over the `seconds` that begin at `t`.
Vec3 mean_acceleration(const Path& path, double t, double seconds) {
    return (state_at(path, t + seconds).velocity - state_at(path, t).velocity) * (1.0 / seconds);
}

Vec3 centripetal(const RigidState& owner, Vec3 position) {
    const Vec3 w = owner.angular_velocity;
    return cross(w, cross(w, position - owner.position));
}

double contact_radius_at(const ContactView& contact, double t) {
    return contact.radius + contact.age_growth + contact.growth * t +
           0.5 * contact.growth2 * t * t;
}

// The bodies the candidates of this agent are checked against: all but the owner of its socket.
// `rest` is the velocity its plans end at.
std::span<ActiveBody> bodies_but_owner(const World& world, const DockView& dock, Vec3 rest,
                                       AgentMemory& memory, std::span<ActiveBody> scratch,
                                       std::uint32_t& evictions) {
    AgentView& me = world.agents[dock.agent];
    const Vec3 wanted = me.target.rest_velocity;
    me.target.rest_velocity = rest;
    Preference none;
    none.velocity = me.velocity;
    const std::uint32_t count =
            collect_bodies(world, dock.agent, none, memory, scratch, evictions, false);
    me.target.rest_velocity = wanted;
    std::uint32_t kept = 0;
    for (std::uint32_t k = 0; k < count; ++k) {
        if (!(scratch[k].body == BodyRef{Entity::Contact, dock.contact})) {
            scratch[kept] = scratch[k];
            ++kept;
        }
    }
    return scratch.first(kept);
}

// The list was made for release A's brake-out, which is over long before a way out is: how far
// check F looks follows from the plan itself (select.h, collect_bodies).
void look_as_far_as(const World& world, const Path& plan, std::span<ActiveBody> bodies) {
    const Safety& safety = world.config->safety;
    for (ActiveBody& body : bodies) {
        if (body.invariant && body.horizon == infinity) {
            continue;
        }
        double rest_time = plan.rest_time;
        if (body.body.kind == Entity::Agent &&
            world.contingency[body.body.index].rest_time > rest_time) {
            rest_time = world.contingency[body.body.index].rest_time;
        }
        const double until = rest_time + safety.traffic_dwell;
        body.horizon = until < safety.max_horizon ? until : safety.max_horizon;
    }
}

// The search of select_dock(): candidates in, the best so far kept with what belongs to it.
struct DockSearch {
    const World& world;
    const DockView& dock;
    const AgentMemory& memory;
    const ApproachHead& head;
    std::span<ActiveBody> bodies;
    Path intent;
    Decision& decision;
    Retreat plan{};
    bool found = false;

    bool done() const { return found && decision.evaluation.tier == tier::clear; }

    void consider(std::uint8_t index, Vec3 acceleration, const Retreat& way, double cost,
                  bool swept) {
        const Evaluation seen = judge(index, acceleration, way, cost, swept);
        if (!found) {
            decision.preferred = seen;
        }
        if (!found || better(seen, index, decision.evaluation, decision.chosen.index)) {
            take(index, acceleration, way, cost, seen);
        }
    }

    Evaluation judge(std::uint8_t index, Vec3 acceleration, const Retreat& way, double cost,
                     bool swept) {
        const Candidate candidate = candidate_of(index, acceleration, way, cost);
        look_as_far_as(world, way.path, bodies);
        world.docks[world.agents[dock.agent].dock].astray = way.astray;
        Evaluation seen = evaluate(world, dock.agent, candidate, way.path, intent, bodies,
                                   decision.pair_checks);
        ++decision.generated;
        ++decision.evaluated;
        if (!way.certified) {
            // Lost against the owner, whatever else it runs into.
            seen.tier = tier::invariant_lost;
            seen.failed = Check::Invariant;
            seen.limiter = BodyRef{Entity::Contact, dock.contact};
            seen.required_gap = 0;
            seen.violation_time = 0;
            if (way.margin < seen.violation_gap) {
                seen.violation_gap = way.margin;
            }
        } else if (swept && seen.tier < tier::correct_later) {
            seen.tier = tier::correct_later;
            seen.failed = Check::Intent;
        }
        switch (seen.failed) {
            case Check::Invariant: ++decision.rejected_invariant; break;
            case Check::CleanStop: ++decision.rejected_clean_stop; break;
            case Check::Intent: ++decision.rejected_intent; break;
            case Check::None: break;
        }
        return seen;
    }

    void take(std::uint8_t index, Vec3 acceleration, const Retreat& way, double cost,
              const Evaluation& seen) {
        found = true;
        decision.chosen = candidate_of(index, acceleration, way, cost);
        decision.evaluation = seen;
        plan = way;
    }

    Candidate candidate_of(std::uint8_t index, Vec3 acceleration, const Retreat& way,
                           double cost) const {
        Candidate candidate;
        candidate.index = index;
        candidate.valid = true;
        candidate.base_cost = cost;
        candidate.acceleration = acceleration;
        candidate.intent_velocity = dock.owner.velocity;
        candidate.hold_time = order_coast_time(world);
        if (index == candidate::keep) {
            // It commits nothing. What the schedule holds of it is the mean over the period.
            candidate.acceleration = mean_acceleration(way.path, head.lead, world.dt);
            candidate.rest_velocity = memory.rest_velocity;
            candidate.brake_tick = memory.brake_tick;
        } else {
            candidate.rest_velocity = dock.owner.velocity;
            candidate.brake_tick = world.tick + 1 + world.config->safety.order_grace_ticks;
        }
        return candidate;
    }

    // What the retreat begins with if it begins now.
    Vec3 flight() const {
        const AgentView& me = world.agents[dock.agent];
        RetreatQuery query = retreat_query(world, dock, head);
        query.coast_time = 0;
        const Retreat out = plan_retreat(query);
        return out.retreat_time > 0
                       ? out.retreat
                       : approach_acceleration(head.velocity, dock.owner.velocity,
                                               me.planning.contingency_brake, world.dt);
    }

    // The way out after committing `acceleration` for a period.
    Retreat after(Vec3 acceleration) const {
        RetreatQuery query = retreat_query(world, dock, head);
        commit_to(world, dock, acceleration, world.dt, query);
        return plan_retreat(query);
    }
};

// The dock of whoever is in the corridor of `socket`, or in one that shares `corridor`; npos.
std::uint32_t corridor_holder(const World& world, Id socket, Id corridor, std::uint32_t not_dock) {
    for (std::uint32_t k = 0; k < world.dock_memory.size(); ++k) {
        const DockMemory& other = world.dock_memory[k];
        if (k != not_dock && in_corridor(other) &&
            (other.socket == socket || (corridor != no_id && other.corridor == corridor))) {
            return k;
        }
    }
    return npos;
}

// Whatever a failed attempt to enter may have touched, put back.
struct Untouched {
    AgentView& view;
    AgentMemory& memory;
    Decision& decision;
    const Vec3 rest_velocity;
    const Vec3 target_rest_velocity;
    const std::uint8_t side_count;
    const std::array<PassingSide, max_side_entries> sides;

    Untouched(AgentView& v, AgentMemory& m, Decision& d)
        : view(v),
          memory(m),
          decision(d),
          rest_velocity(v.rest_velocity),
          target_rest_velocity(v.target.rest_velocity),
          side_count(m.side_count),
          sides(m.sides) {}

    void put_back() const {
        view.rest_velocity = rest_velocity;
        view.target.rest_velocity = target_rest_velocity;
        memory.side_count = side_count;
        memory.sides = sides;
        decision = Decision{};
    }
};

// The conditions of entry that ask about this agent and its corridor alone, in the order of
// approach.h. False: the reason is in the dock.
bool at_the_gate(const World& world, std::uint32_t index, const AgentMemory& memory,
                 bool& tested) {
    DockView& dock = world.docks[index];
    DockMemory& mine = world.dock_memory[index];
    const AgentView& me = world.agents[dock.agent];
    const DockingPolicy& policy = world.config->docking;
    if (!mine.front || !dock.wanted) {
        return false;
    }
    const bool on_station = memory.has_plan && !me.give_way.active && has_goal(me) &&
                            length(me.position - me.target.position) <= policy.entry_position &&
                            length(me.velocity - me.target.velocity) <= policy.entry_speed;
    if (!on_station) {
        mine.stage = DockStage::Transit;
        return false;
    }
    if (mine.stage != DockStage::Staged) {
        mine.stage = DockStage::Staged;
        mine.turn_best = 0;
    }
    dock.aligned = dock.shoe.angle_error <= policy.entry_angle &&
                   dock.shoe.rate_error <= policy.entry_rate;
    if (!dock.aligned) {
        dock.reason = Reason::Aligning;
        return false;
    }
    const std::uint32_t holder = corridor_holder(world, mine.socket, mine.corridor, index);
    if (holder != npos) {
        dock.reason = Reason::CorridorTaken;
        dock.blocker = BodyRef{Entity::Agent, world.docks[holder].agent};
        return false;
    }
    if (!mine.cleared) {
        dock.reason = Reason::OwnerCrowded;
        return false;
    }
    // ask_for_room has usually looked at the depths already.
    dock.approach_speed = mine.approach_speed;
    if (!(mine.approach_speed > 0)) {
        tested = true;
        if (!entry_test(world, dock, mine)) {
            dock.reason = Reason::NoWayOut;
            return false;
        }
    }
    return true;
}

// --- Where a way leads -------------------------------------------------------------------------

// Where the body origin is, every forecast_step seconds from now on.
struct Trail {
    std::array<Vec3, max_forecast_steps + 1> place{};
    int count = 0;
    int near = max_forecast_steps + 1;  // how many of them are looked at for guided agents
    // s, from when on it is a plain brake: a plan's. Along the axis at a speed: -1, not known.
    double plain_from = -1;
};

// m, the depth at which a body on its way out at withdraw_speed becomes an ordinary agent: where it
// may stop for good, and not only a little outside S, where the pilot's error and the owner's could
// bring it back into S before it rests.
double depth_to_part_at(const World& world, const DockView& dock) {
    const double outside = depth_at_distance(dock.shape, dock.seat, dock.keep_out);
    const Vec3 out = rotate(dock.owner.orientation, dock.shape.axis);
    RetreatQuery query = retreat_query(world, dock, std::span<const Vec3>{});
    double depth = outside;
    for (int k = 0; k < max_steps_out; ++k, depth += step_out) {
        const Vec3 r = rotate(dock.owner.orientation, dock.seat + dock.shape.axis * depth);
        query.position = dock.owner.position + r;
        query.velocity = dock.owner.velocity + cross(dock.owner.angular_velocity, r) +
                         out * world.config->docking.withdraw_speed;
        commit_to(world, dock, centripetal(dock.owner, query.position), world.dt, query);
        const Retreat way = plan_retreat(query);
        if (way.certified && way.retreat_time == 0) {
            break;
        }
    }
    return depth;
}

// depth_to_part_at() for one that is outside S already, and has to know whether to stop. Until then
// it goes as far as S, whatever comes of it there: 0.
double parts_at(const World& world, const DockView& dock, const DockMemory& mine) {
    const bool there = length(world.agents[dock.agent].position - dock.owner.position) >=
                       dock.keep_out;
    return mine.stage == DockStage::Leaving && there ? depth_to_part_at(world, dock) : 0.0;
}

// How many places a Trail needs to show the way out at withdraw_speed, to `parting` or S, the brake
// at its end and the dwell after it. The other ways are looked at for as long.
int places_to_leave(const World& world, const DockView& dock, double parting = 0) {
    const AgentView& me = world.agents[dock.agent];
    const double speed = world.config->docking.withdraw_speed;
    const double depth = dock.shoe.depth > 0 ? dock.shoe.depth : 0.0;
    double outside = depth_at_distance(dock.shape, dock.seat, dock.keep_out);
    outside = parting > outside ? parting : outside;
    const double left = outside > depth ? outside - depth : 0.0;
    const double fastest = speed + length(dock.owner.angular_velocity) * dock.keep_out;
    const double brake = me.planning.contingency_brake;
    const double seconds = left / speed + (brake > 0 ? fastest / brake : 0.0) +
                           world.config->safety.traffic_dwell;
    const double steps = seconds / forecast_step;
    return steps < max_forecast_steps - 1 ? static_cast<int>(steps) + 2 : max_forecast_steps + 1;
}

// `speed` as in corridor_forecast(): in, 0, or out, from where the body is, on the axis or beside
// it. It has the speed along the axis that it has now, and changes that as the law does once an
// order reaches it: one that has just been on its way out goes on out for a while. Outside S, or
// further out at `parting`, it brakes as release A does.
void follow_axis(const World& world, const DockView& dock, double speed, Trail& trail,
                 double parting = 0) {
    trail.plain_from = -1;
    const AgentView& me = world.agents[dock.agent];
    const Gains gains = approach_gains(world, me.planning);
    const double brake = me.planning.contingency_brake;
    double outside = depth_at_distance(dock.shape, dock.seat, dock.keep_out);
    outside = parting > outside ? parting : outside;
    double depth = dock.shoe.depth > 0 ? dock.shoe.depth : 0.0;
    double rate = -dock.shoe.closing;                                              // m/s, outward
    double held = static_cast<double>(me.planning.latency_ticks) * world.dt;  // s, as it is
    // m, owner axes: how far beside that it is, which the law takes away at the position gain.
    Vec3 beside = rotate(conjugate(dock.owner.orientation), me.position - dock.owner.position) -
                  dock.seat;
    beside = beside - dock.shape.axis * dot(beside, dock.shape.axis);
    const double kept = 1.0 - gains.position * forecast_step;
    for (int k = 0; k < trail.count; ++k) {
        const double t = forecast_step * k;
        const RigidState owner = advance_rigid(dock.owner, t);
        const Vec3 r = rotate(owner.orientation, dock.seat + dock.shape.axis * depth + beside);
        beside = beside * (kept > 0 ? kept : 0.0);
        if (speed < 0 && depth >= outside && brake > 0) {
            const Vec3 moves = cross(owner.angular_velocity, r) +
                               rotate(owner.orientation, dock.shape.axis) * rate;
            const double fast = length(moves);
            const double lasts = fast / brake;
            for (int j = k; j < trail.count; ++j) {
                const double since = forecast_step * (j - k);
                const double s = since < lasts ? since : lasts;
                trail.place[static_cast<std::size_t>(j)] =
                        owner.position + dock.owner.velocity * since + r +
                        moves * (lasts > 0 ? s * (1.0 - 0.5 * s / lasts) : 0.0);
            }
            return;
        }
        trail.place[static_cast<std::size_t>(k)] = owner.position + r;
        const double curve = gains.curve(depth);
        const double wanted = speed > 0 ? -(curve < speed ? curve : speed) : -speed;
        const double ruled = held < forecast_step ? forecast_step - held : 0.0;
        held = held > forecast_step ? held - forecast_step : 0.0;
        // What the law takes away of the difference in that time, to second order: all in all the
        // body goes as far as it does under the law.
        const double share = gains.speed * ruled / (1.0 + 0.5 * gains.speed * ruled);
        double change = (wanted - rate) * (share < 1.0 ? share : 1.0);
        const double most = me.planning.acceleration * ruled;
        change = change > most ? most : (change < -most ? -most : change);
        depth += rate * (forecast_step - ruled) + (rate + 0.5 * change) * ruled;
        rate = rate + change;
        depth = depth > 0 ? depth : 0.0;
        if (speed < 0) {
            depth = depth < outside ? depth : outside;
        }
    }
}

void follow_path(const Path& path, Trail& trail) {
    for (int k = 0; k < trail.count; ++k) {
        trail.place[static_cast<std::size_t>(k)] = state_at(path, forecast_step * k).position;
    }
    trail.plain_from = path.count > 0 ? path.rest_time - path.segments[path.count - 1].duration : 0;
}

// Has nobody told guided agent `k` where to go?
bool is_idle(const World& world, std::uint32_t k) {
    const AgentView& agent = world.agents[k];
    return agent.body && agent.guided && agent.dock == npos && !has_goal(agent);
}

// Where guided agent `k` will be while orders come. For most their plan is as good a guess as any.
// But one that is idle goes on as it is, and its plan is to brake to a standstill in the reference
// frame: beside an owner that flies on it looks as if it left, and it stays.
const Path& foreseen(const World& world, std::uint32_t k) {
    return is_idle(world, k) ? world.intent[k] : world.contingency[k];
}

// m, the least there is on the way beyond what has to be kept from everybody but the owner: from
// the bodies nobody guides, and with `guided` from the others too, who are where they are
// foreseen(). What is nearer than that already has to come no nearer, as in corridor_forecast().
// Without `loose` from the guided ones alone.
double room_along(const World& world, const DockView& dock, const Trail& trail, bool guided,
                  int stops = max_forecast_steps, bool loose = true) {
    const AgentView& me = world.agents[dock.agent];
    double least = infinity;
    const double grown = world.config->safety.max_horizon;  // s, as far as uncertainty grows here
    const auto meet = [&](BodyRef body, int count, const auto& place, const auto& radius) {
        double asked = required_gap(world, dock.agent, body);
        const auto at = [&](int k) {
            // Once it has stopped it goes with the owner (its turning is left out).
            const int until = k < stops ? k : stops;
            const Vec3 held = trail.place[static_cast<std::size_t>(until)];
            return until == k ? held
                              : held + dock.owner.velocity * (forecast_step * (k - until));
        };
        Vec3 before = at(0) - place(0.0);
        const double now = length(before) - me.radius - radius(0.0) - standing_drift;
        asked = now < asked ? now : asked;
        for (int k = 1; k < count; ++k) {
            const double t = forecast_step * k;
            const Vec3 then = at(k) - place(t);
            const double spare = chord_closest(before, then).distance - me.radius -
                                 radius(t < grown ? t : grown) - asked;
            least = spare < least ? spare : least;
            before = then;
        }
    };
    for (std::uint32_t k = 0; k < world.contacts.size(); ++k) {
        const ContactView& contact = world.contacts[k];
        if (loose && k != dock.contact) {
            meet(BodyRef{Entity::Contact, k}, trail.count,
                 [&](double t) { return contact.position + contact.velocity * t; },
                 [&](double t) { return contact_radius_at(contact, t); });
        }
    }
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const AgentView& other = world.agents[k];
        if (k == dock.agent || !other.body || (other.guided ? !guided : !loose)) {
            continue;
        }
        const Path& path = foreseen(world, k);
        meet(BodyRef{Entity::Agent, k},
             other.guided && trail.near < trail.count ? trail.near : trail.count,
             [&](double t) { return state_at(path, t).position; },
             [&](double t) { return radius_at(path, t); });
    }
    return least;
}

// room_along() of a way out. At its end it is an ordinary agent, and can get out of the way
// (dodge.h): what the trail does after that counts only if it is better than any dodge. That is
// about bodies nobody guides; the others count as they are met all the way.
struct RoomOut {
    double room = 0;    // m
    bool sure = false;  // it keeps the gap by itself, or by dodge_margin
};
RoomOut room_out(const World& world, const DockView& dock, const Trail& trail, bool guided) {
    const double as_it_is = room_along(world, dock, trail, guided);
    if (!(as_it_is < 0)) {
        return {as_it_is, true};
    }
    const auto place = [&](int k) { return trail.place[static_cast<std::size_t>(k)]; };
    // S is not enough: until its plan is a plain brake it stays on the axis (keep_docks, is_out).
    const double distance =
            trail.plain_from < 0
                    ? length(dock.seat + dock.shape.axis * depth_to_part_at(world, dock))
                    : dock.keep_out;
    const auto outside = [&](int k) {
        const double t = forecast_step * k;
        return t >= trail.plain_from &&
               length(place(k) - dock.owner.position - dock.owner.velocity * t) >= distance;
    };
    int left = 1;
    while (left < trail.count && !outside(left)) {
        ++left;
    }
    if (left >= trail.count) {
        return {as_it_is, false};
    }
    Trail first = trail;
    first.count = left + 1;
    first.near = first.near < first.count ? first.near : first.count;
    const double by_guided =
            guided ? room_along(world, dock, trail, true, max_forecast_steps, false) : infinity;
    const double by_loose = room_along(world, dock, first, false);
    const double until_then = by_loose < by_guided ? by_loose : by_guided;
    if (!(until_then > as_it_is)) {
        return {as_it_is, false};
    }
    DodgeStart start;
    start.agent = dock.agent;
    start.owner = dock.contact;
    start.owner_now = dock.owner;
    start.keep_out = dock.keep_out;
    start.since = forecast_step * left;
    start.position = place(left);
    start.velocity = (place(left) - place(left - 1)) * (1.0 / forecast_step);
    const double then = best_dodge(world, start, dodge_margin).room;
    const double best = then < until_then ? then : until_then;
    return {best > as_it_is ? best : as_it_is, until_then >= 0 && then >= dodge_margin};
}

// May it still go on in? Whatever took its right to the corridor from it, the socket has to be
// there, free and where it was.
bool socket_awaits(const World& world, const DockView& dock, const DockMemory& memory) {
    if (dock.socket == npos || dock.contact == npos || !(memory.approach_speed > 0)) {
        return false;
    }
    const SocketView& socket = world.sockets[dock.socket];
    return socket.in->state == SocketState::Open && socket.locked == npos &&
           !has_moved(memory, *socket.in);
}

// At rest with the owner it does not stay clear of an agent: the owner carries it there later on.
// Another plan of either may prevent it, so better() prefers that to a conflict; but the way it
// takes meanwhile must not lead there.
bool meets_agent(const Evaluation& seen) {
    return (seen.tier == tier::no_clean_stop || seen.tier == tier::conflict) &&
           seen.limiter.kind == Entity::Agent;
}

// room_along() of what the search has chosen. Agents that are guided keep clear of a plan that is
// certified against theirs; they count only when that is lost.
RoomOut room_ahead(const DockSearch& search, const DockMemory& mine) {
    const World& world = search.world;
    const DockView& dock = search.dock;
    const std::uint8_t chosen = search.decision.chosen.index;
    const bool leaving = mine.stage == DockStage::Leaving;
    const double parting = parts_at(world, dock, mine);
    Trail trail;
    trail.near = places_to_leave(world, dock, parting);
    const bool guided = search.decision.evaluation.tier == tier::invariant_lost;
    if (chosen == candidate::brake || chosen == candidate::keep || leaving) {
        trail.count = max_forecast_steps + 1;
        if (chosen == candidate::preferred) {
            follow_axis(world, dock, -world.config->docking.withdraw_speed, trail, parting);
        } else {
            follow_path(search.plan.path, trail);
        }
        return room_out(world, dock, trail, guided);
    }
    trail.count = trail.near;
    {
        const double speed = chosen == candidate::preferred ? dock.approach_speed
                             : chosen == candidate::nudge   ? 0.25 * dock.approach_speed
                                                            : 0.0;
        follow_axis(world, dock, speed, trail, parting);
    }
    const double room = room_along(world, dock, trail, guided);
    return {room, !(room < 0)};
}

// Inside, but it has just come out of S again and goes on out: something came, and its plan was to
// flee. Did it turn round now, would it be in time? It stops, and goes in. If it is called back on
// that way it may go on as far as the owner's clearance, as the owner is now, and has to wait
// there, or where it is when it is nearer already: the bodies nobody guides have to pass it by.
bool comes_back_in_time(const World& world, const DockView& dock) {
    const AgentView& me = world.agents[dock.agent];
    const double fast = length(me.velocity - dock.owner.velocity);
    const double brake = me.planning.contingency_brake;
    if (!(brake > 0) || !(dock.approach_speed > 0) || dock.contact == npos) {
        return false;
    }
    // From where it comes to rest, that much later.
    const double lost = fast / brake;
    const int late = static_cast<int>(lost / forecast_step) + 1;
    DockView there = dock;
    there.shoe.depth = (dock.shoe.depth > 0 ? dock.shoe.depth : 0.0) + 0.5 * fast * lost;
    there.shoe.closing = 0;
    Trail in;
    // Until it is in: slower than approach_speed towards the end, so twice as long.
    const double steps = (lost + 2.0 * there.shoe.depth / dock.approach_speed +
                          world.config->safety.traffic_dwell) /
                         forecast_step;
    in.count = steps < max_forecast_steps ? static_cast<int>(steps) + 1 : max_forecast_steps + 1;
    follow_axis(world, there, dock.approach_speed, in);
    Trail trail;
    trail.count = in.count;
    for (int k = 0; k < trail.count; ++k) {
        const int since = k > late ? k - late : 0;
        trail.place[static_cast<std::size_t>(k)] =
                in.place[static_cast<std::size_t>(since)] +
                dock.owner.velocity * (forecast_step * (k - since));
    }
    const ContactView& owner = world.contacts[dock.contact];
    const double allowed = owner.in->proxy.radius + owner.margin + me.radius +
                           world.config->safety.min_surface_gap +
                           world.config->safety.tracking_tolerance;
    constexpr int stride = 4;  // from the first such place on, a second apart
    for (int stops = 0; stops < trail.count;) {
        const Vec3 off = trail.place[static_cast<std::size_t>(stops)] - dock.owner.position -
                         dock.owner.velocity * (forecast_step * stops);
        if (length(off) > allowed) {
            ++stops;
            continue;
        }
        if (room_along(world, dock, trail, false, stops) < 0) {
            return false;
        }
        stops += stride;
    }
    return true;
}

// If not, it does not turn round at the first tick on which going in looks possible again, only to
// flee once more from deeper in, or to be called back in front of what comes: it leaves, and enters
// by the conditions of entry, as all do.
bool has_fled(const World& world, const DockView& dock, const DockMemory& mine) {
    const AgentView& me = world.agents[dock.agent];
    const Vec3 from = me.position - dock.owner.position;
    const Vec3 moves = me.velocity - dock.owner.velocity;
    const double distance = length(from);
    // It may have been faster by one period of braking a tick ago.
    const double step = (length(moves) + me.in->ability.max_braking * world.dt) * world.dt;
    return mine.stage == DockStage::Inside && distance >= dock.keep_out &&
           distance - step < dock.keep_out &&
           dot(moves, from) > world.config->docking.entry_speed * distance &&
           !comes_back_in_time(world, dock);
}

// Is what is left of its last plan release A's own, outside S from beginning to end? Then it is an
// ordinary agent in all but name (keep_docks, dock.h).
bool is_out(const World& world, const DockView& dock, const DockMemory& mine,
            const AgentMemory& plan) {
    return mine.stage == DockStage::Leaving && mine.retreat_time == 0 && plan.has_plan &&
           plan.order == OrderKind::Approach &&
           approach_remainder(world, dock, mine, plan).margin == infinity;
}

// `way` never comes nearer than S again. Is it a plain plan, so that it is_out() on the next tick,
// or will it be before anybody comes: is the way clear until it ends? Then it goes on out, and
// round what comes, instead of going back in front of it.
bool soon_out(const World& world, const DockView& dock, const Retreat& way) {
    if (way.retreat_time == 0) {
        return true;
    }
    const double steps = way.path.rest_time / forecast_step;
    Trail trail;
    trail.count = max_forecast_steps + 1;
    trail.near = steps < max_forecast_steps - 1 ? static_cast<int>(steps) + 2
                                                : max_forecast_steps + 1;
    follow_path(way.path, trail);
    return !(room_out(world, dock, trail, true).room < 0);
}

// The best plan there is leads into somebody, or what comes of it does. The plans say what would
// happen if the orders stopped; what does happen is one of these, and they are compared by where
// they lead (select_dock, approach.h).
// With `sound` the plan it has is certified and nobody is in its way yet. Then the others are looked
// at for as long as anything is foreseen, not only for the time that leaving takes: somebody who
// comes after that finds the one that stayed. And only one that is clear until then takes its place.
void take_clearest(DockSearch& search, const DockMemory& mine, bool sound) {
    const World& world = search.world;
    const DockView& dock = search.dock;
    const AgentView& me = world.agents[dock.agent];
    const bool leaving = mine.stage == DockStage::Leaving;
    const bool guided = search.decision.evaluation.tier == tier::invariant_lost ||
                        meets_agent(search.decision.evaluation);

    struct Best {
        bool found = false;
        bool keeps = false;
        bool sure = false;
        bool certified = false;
        double room = -infinity;
        std::uint8_t index = 0;
        Vec3 acceleration{};
        Retreat way{};
        Evaluation evaluation{};
    } best;
    const double parting = parts_at(world, dock, mine);
    Trail trail;
    trail.count = max_forecast_steps + 1;
    const int soon = places_to_leave(world, dock, parting);
    trail.near = sound ? trail.count : soon;
    const auto weigh = [&](std::uint8_t index, Vec3 acceleration, const Retreat& way,
                           bool swept, bool out) {
        RoomOut ahead;
        if (out) {
            ahead = room_out(world, dock, trail, guided);
        } else {
            ahead = {room_along(world, dock, trail, guided), true};
            if (ahead.room < 0 && soon < trail.count) {
                // Whoever comes after the time that leaving takes can still be left to.
                Trail first = trail;
                first.count = soon;
                const double until_then = room_along(world, dock, first, guided);
                ahead = until_then >= 0 ? RoomOut{until_then, false} : ahead;
            }
        }
        const double room = ahead.room;
        const Evaluation seen = search.judge(index, acceleration, way, 0, false);
        const bool keeps = room >= 0 && !swept;
        const bool sure = keeps && ahead.sure;
        const bool certified = way.certified && seen.tier < tier::conflict;
        // Of two ways that are not certified, the one that comes less near to the owner.
        const bool safer = certified != best.certified ? certified
                                                       : !way.certified && !best.way.certified &&
                                                                 way.margin > best.way.margin;
        const bool wins = !best.found || (keeps != best.keeps               ? keeps
                                          : sure != best.sure          ? sure
                                          : keeps || room == best.room ? safer
                                                                       : room > best.room);
        if (wins) {
            best = {true, keeps, sure, certified, room, index, acceleration, way, seen};
        }
    };
    const auto along_axis = [&](std::uint8_t index, double speed, bool swept) {
        // Inside, with nobody in the corridor before it is latched: what comes later is no reason
        // against staying, and it leaves when that is near.
        trail.count = speed < 0 || leaving || dock.swept || sound ? max_forecast_steps + 1
                                                                  : trail.near;
        follow_axis(world, dock, speed, trail, parting);
        const Vec3 acceleration = approach_law(world, dock, mine, me, search.head, speed);
        weigh(index, acceleration, search.after(acceleration), swept, speed < 0);
        trail.count = max_forecast_steps + 1;
    };
    const auto flee = [&] {
        const Vec3 acceleration = search.flight();
        const Retreat way = search.after(acceleration);
        follow_path(way.path, trail);
        weigh(candidate::brake, acceleration, way, false, true);
    };

    // The last plan, while the owner moves as it did then: it was clear when it was made.
    const auto carry_on = [&] {
        const AgentMemory& plan = search.memory;
        if (!plan.has_plan || plan.order != OrderKind::Approach ||
            !(plan.rest_velocity == dock.owner.velocity)) {
            return;
        }
        const Retreat way = approach_remainder(world, dock, mine, plan);
        follow_path(way.path, trail);
        weigh(candidate::keep, {}, way, false, true);
    };

    if (leaving) {
        along_axis(candidate::preferred, -world.config->docking.withdraw_speed, false);
        flee();
        along_axis(candidate::coast, 0, false);
        // Once it is out it has no business in there any more, and can dodge better where it is.
        if (socket_awaits(world, dock, mine) &&
            length(me.position - dock.owner.position) < dock.keep_out) {
            along_axis(candidate::nudge, mine.approach_speed,
                       corridor_forecast(world, dock, mine.approach_speed) < infinity);
        }
    } else {
        along_axis(candidate::preferred, dock.approach_speed, dock.swept);
        along_axis(candidate::coast, 0, false);
        flee();
    }
    carry_on();
    if (sound && !(best.keeps && best.certified)) {
        return;
    }
    search.take(best.index, best.acceleration, best.way, 0, best.evaluation);
}

// The way out of agent `k`, locked in socket `socket`, if the host lets go now. Changes the
// agent's view to that of one that has just been let go; the caller puts it back.
Retreat way_out_of_lock(const World& world, std::uint32_t k, std::uint32_t socket,
                        DockView& dock) {
    AgentView& me = world.agents[k];
    const Config& config = *world.config;
    const SocketView& view = world.sockets[socket];
    const ContactView& owner = world.contacts[view.owner];

    dock.agent = k;
    dock.socket = socket;
    dock.contact = view.owner;
    dock.owner = owner_state(owner);
    dock.shape = shape_of_socket(*view.in);
    dock.capture = view.in->capture;
    dock.seat = seat_origin(dock.shape, me.in->control_point);
    dock.orientation = dock.owner.orientation * dock.shape.orientation;
    dock.shoe.angle_error = dock.capture.angle;

    const double age =
            world.snapshot != nullptr ? world.snapshot->clock.snapshot_age : 0.0;
    me.planning = planning_limits(*me.in, AgentMemory{}, config, world.dt, age, {});
    dock.full_radius = size_of_others(world, view.owner, k);
    dock.keep_out = dock.full_radius + me.radius + config.safety.min_surface_gap +
                    config.safety.tracking_tolerance + owner.margin;
    dock.uncertainty = view.in->motion_uncertainty +
                       config.docking.pilot_uncertainty * me.planning.contingency_brake;

    const Vec3 r = rotate(dock.owner.orientation, dock.seat);
    me.guided = true;
    me.body = true;
    me.position = dock.owner.position + r;
    me.velocity = dock.owner.velocity + cross(dock.owner.angular_velocity, r);
    me.rest_velocity = dock.owner.velocity;
    me.target.status = Status::Valid;
    me.target.rest_velocity = dock.owner.velocity;

    const std::array<Vec3, max_latency_ticks> none{};
    RetreatQuery query =
            retreat_query(world, dock, {none.data(), me.planning.latency_ticks});
    commit_to(world, dock, centripetal(dock.owner, me.position), world.dt, query);
    return plan_retreat(query);
}

// Does `way` keep required_gap + release_margin from everybody's published plan? Tier 0 to 2 of
// evaluate() without its check N, which is not asked here. `who` is in it, if not.
bool clear_of_everybody(const World& world, const DockView& dock, const Retreat& plan,
                        std::span<const Guidance> orders, std::span<ActiveBody> scratch,
                        BodyRef& who) {
    const std::uint32_t k = dock.agent;
    const Path& way = plan.path;
    AgentMemory blank;
    std::uint32_t evictions = 0;
    std::uint32_t count = static_cast<std::uint32_t>(
            bodies_but_owner(world, dock, dock.owner.velocity, blank, scratch, evictions).size());
    // Those let go before it on this tick are not bodies yet; their ways out are published.
    for (std::uint32_t j = 0; j < world.agents.size() && count < scratch.size(); ++j) {
        if (j == k || orders[j].phase != Phase::ReadyToRelease) {
            continue;
        }
        const std::uint32_t socket = find_socket(world.sockets, world.agents[j].in->docking.socket);
        ActiveBody& body = scratch[count];
        body = ActiveBody{};
        body.body = BodyRef{Entity::Agent, j};
        const Safety& safety = world.config->safety;
        body.required_gap = safety.min_surface_gap + 2.0 * safety.tracking_tolerance;
        body.stop_gap = body.required_gap;
        body.comfort_gap = body.required_gap;
        body.invariant =
                world.contacts[world.sockets[socket].owner].velocity == dock.owner.velocity;
        body.horizon = body.invariant ? infinity : 0.0;
        ++count;
    }
    const std::span<ActiveBody> bodies = scratch.first(count);
    for (ActiveBody& body : bodies) {
        // What its first plan will be asked for (select.h, late_by).
        body.has_dock = true;
        body.required_gap += world.config->docking.release_margin + plan.astray;
        body.stop_gap = body.required_gap;
        body.comfort_gap = body.required_gap;
        body.anticipation = 0;
    }
    look_as_far_as(world, way, bodies);
    Candidate candidate;
    candidate.index = candidate::preferred;
    candidate.valid = true;
    candidate.rest_velocity = dock.owner.velocity;
    std::uint32_t checks = 0;
    const Evaluation seen = evaluate(world, k, candidate, way, way, bodies, checks);
    who = seen.limiter;
    return seen.tier == tier::clear || seen.tier == tier::correct_later;
}

// Who is idle and in the way out of `dock`, as it is flown while orders come: along the axis at
// withdraw_speed. By the required gap and release_margin, like the plans; {} if nobody.
BodyRef who_idles_in_the_way(const World& world, const DockView& dock) {
    Trail trail;
    trail.count = places_to_leave(world, dock);
    follow_axis(world, dock, -world.config->docking.withdraw_speed, trail);
    const AgentView& me = world.agents[dock.agent];
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        if (k == dock.agent || !is_idle(world, k)) {
            continue;
        }
        const BodyRef body{Entity::Agent, k};
        const Path& path = foreseen(world, k);
        const double asked = required_gap(world, dock.agent, body) +
                             world.config->docking.release_margin + me.radius;
        Vec3 before = trail.place[0] - path.position;
        for (int j = 1; j < trail.count; ++j) {
            const double t = forecast_step * j;
            const Vec3 then = trail.place[static_cast<std::size_t>(j)] - state_at(path, t).position;
            if (chord_closest(before, then).distance < asked + radius_at(path, t)) {
                return body;
            }
            before = then;
        }
    }
    return {};
}

// `keep` coasts, and here the way in is slowing down for the socket: every tick of it is one tick
// of braking lost, and it would arrive too fast. Going on by the law is taken in its place if that
// keeps the required gap, as `keep` does, without the allowance for a late pilot.
void brake_for_socket(DockSearch& search, const DockMemory& mine) {
    const World& world = search.world;
    const DockView& dock = search.dock;
    const AgentView& me = world.agents[dock.agent];
    const double depth = dock.shoe.depth > 0 ? dock.shoe.depth : 0.0;
    if (mine.stage != DockStage::Inside || dock.swept ||
        !(approach_gains(world, me.planning).curve(depth) < dock.shoe.closing)) {
        return;
    }
    for (ActiveBody& body : search.bodies) {
        body.has_dock = false;
    }
    const Vec3 acceleration =
            approach_law(world, dock, mine, me, search.head, dock.approach_speed);
    const Retreat way = search.after(acceleration);
    const Evaluation seen = search.judge(candidate::preferred, acceleration, way, 0, false);
    if (seen.tier == tier::clear) {
        search.take(candidate::preferred, acceleration, way, 0, seen);
    }
}

// The search ended with `keep`, clear of everybody, because every new plan comes a little too near
// to a body: a new one allows for a late pilot (select.h, late_by), and `keep` is asked for no more
// than the required gap. Kept tick after tick it is flown, and then the pilot is late, in front of
// that body. If it would come too near by that, and to go on in or to stay is clear of whatever
// nobody guides for as long as it is foreseen, that is taken in its place.
void stay_if_clear(DockSearch& search, const DockMemory& mine) {
    const World& world = search.world;
    const DockView& dock = search.dock;
    const AgentView& me = world.agents[dock.agent];
    Trail trail;
    trail.count = places_to_leave(world, dock);
    follow_path(search.plan.path, trail);
    world.docks[me.dock].astray = search.plan.astray;
    const double late = late_by(world, dock.agent, search.plan.path);
    if (!(room_along(world, dock, trail, false) < late)) {
        return;
    }
    trail.count = max_forecast_steps + 1;
    const auto clear = [&](std::uint8_t index, double speed) {
        follow_axis(world, dock, speed, trail);
        if (room_along(world, dock, trail, false) < 0) {
            return false;
        }
        const Vec3 acceleration = approach_law(world, dock, mine, me, search.head, speed);
        const Retreat way = search.after(acceleration);
        const Evaluation seen = search.judge(index, acceleration, way, 0, false);
        if (!way.certified || seen.tier >= tier::conflict) {
            return false;
        }
        search.take(index, acceleration, way, 0, seen);
        return true;
    };
    if (mine.stage != DockStage::Inside || !clear(candidate::preferred, dock.approach_speed)) {
        clear(candidate::coast, 0);
    }
}

// It was let in because nobody comes through before it is latched, and now the way out after going
// on would be a close call with somebody who does come, and slowing down would not. But who slows
// down is still there when he comes. If that is so, and going on in is clear of whatever nobody
// guides for as long as it is foreseen, it goes on in.
void go_on_in(DockSearch& search, const DockMemory& mine) {
    const World& world = search.world;
    const DockView& dock = search.dock;
    if (mine.stage != DockStage::Inside || dock.swept || !(dock.approach_speed > 0)) {
        return;
    }
    Trail trail;
    trail.count = max_forecast_steps + 1;
    follow_axis(world, dock, 0, trail);
    // The orders may stop at any time, but as a rule they do not; and `brake`, or `keep` once its
    // coast is over, does leave: out of a socket nobody comes near, in front of somebody.
    const BodyRef who = search.decision.preferred.limiter;
    const bool leaves = (search.decision.chosen.index == candidate::brake ||
                         search.decision.chosen.index == candidate::keep) &&
                        (who.kind == Entity::Contact ||
                         (who.kind == Entity::Agent && !world.agents[who.index].guided));
    if (!leaves && !(room_along(world, dock, trail, false) < 0)) {
        return;
    }
    follow_axis(world, dock, dock.approach_speed, trail);
    if (room_along(world, dock, trail, false) < 0) {
        return;
    }
    const Vec3 acceleration = approach_law(world, dock, mine, world.agents[dock.agent],
                                           search.head, dock.approach_speed);
    const Retreat way = search.after(acceleration);
    const Evaluation seen = search.judge(candidate::preferred, acceleration, way, 0, false);
    if (way.certified && seen.tier < tier::conflict) {
        search.take(candidate::preferred, acceleration, way, 0, seen);
    }
}

// Is there anybody room_along() looks at without `guided`?
bool anybody_loose(const World& world, const DockView& dock) {
    for (std::uint32_t k = 0; k < world.contacts.size(); ++k) {
        if (k != dock.contact) {
            return true;
        }
    }
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        if (k != dock.agent && world.agents[k].body && !world.agents[k].guided) {
            return true;
        }
    }
    return false;
}

// Inside, and somebody nobody guides will come over the socket, sooner or later. Until then it may
// stay as long as it can still leave, and no longer: he may close the way out long before he is
// there. So whether it leaves now is decided by whether it could leave later. If a later way out is
// clear, and the one it is about to take is not, it stays; if none is and the one now is, it leaves.
void leave_in_time(DockSearch& search, const DockMemory& mine) {
    const World& world = search.world;
    const DockView& dock = search.dock;
    if (!anybody_loose(world, dock)) {
        return;
    }
    const std::uint8_t chosen = search.decision.chosen.index;
    const bool called = mine.stage == DockStage::Leaving;
    if (called && !(length(world.agents[dock.agent].position - dock.owner.position) <
                    dock.keep_out)) {
        return;
    }
    const bool leaves = chosen == candidate::brake || chosen == candidate::keep ||
                        (called && chosen == candidate::preferred);
    Trail trail;
    trail.count = max_forecast_steps + 1;
    follow_axis(world, dock, leaves || called ? 0 : dock.approach_speed, trail);
    const double staying = room_along(world, dock, trail, false);
    if (!(staying < 0)) {
        return;
    }
    if (leaves) {
        follow_path(search.plan.path, trail);
        if (room_out(world, dock, trail, false).sure) {
            return;
        }
    }
    const Vec3 flight = search.flight();
    const Retreat now = search.after(flight);
    if (!now.certified) {
        return;
    }
    Trail out;
    out.count = max_forecast_steps + 1;
    follow_path(now.path, out);
    // Once it is on its way out for that it goes on. It does not turn round for a later way that is
    // only just open again, nor, unless it was called back and may turn round anyway, because this
    // one has become a little worse than it had to be to set out, as long as it is better than to be
    // there when he comes. To and fro it would be in there until none is open.
    const std::uint8_t last = search.memory.candidate_index;
    const bool leaving = !leaves && search.memory.has_plan &&
                         (last == candidate::brake ||
                          (last == candidate::keep && dock.shoe.closing < 0));
    const RoomOut room = room_out(world, dock, out, false);
    const bool in_time = room.sure || (leaving && !called && room.room > staying);
    if (!leaves && !in_time) {
        return;
    }
    // It turns with the owner until it leaves, and then the way out has turned as well.
    const auto clear_after = [&](int wait) {
        const Quat turn = turned(Quat{}, dock.owner.angular_velocity, forecast_step * wait);
        const Vec3 from = out.place[0] - dock.owner.position;
        for (int k = 0; k < trail.count; ++k) {
            const int gone = k - wait;
            const double t = forecast_step * k;
            const Vec3 beside =
                    gone < 0 ? rotate(turned(Quat{}, dock.owner.angular_velocity, t), from)
                             : rotate(turn, out.place[static_cast<std::size_t>(gone)] -
                                                    dock.owner.position -
                                                    dock.owner.velocity * (forecast_step * gone));
            trail.place[static_cast<std::size_t>(k)] =
                    dock.owner.position + dock.owner.velocity * t + beside;
        }
        trail.plain_from = out.plain_from + forecast_step * wait;
        return room_out(world, dock, trail, false).sure;
    };
    bool later = false;
    for (std::size_t k = 0; k < later_steps.size() && !later && !leaving; ++k) {
        later = clear_after(later_steps[k]);
    }
    if (later == leaves) {
        const AgentView& me = world.agents[dock.agent];
        const std::uint8_t index = leaves ? candidate::coast : candidate::brake;
        const Vec3 acceleration =
                leaves ? approach_law(world, dock, mine, me, search.head, 0) : flight;
        const Retreat way = leaves ? search.after(acceleration) : now;
        const Evaluation seen = search.judge(index, acceleration, way, 0, false);
        if (way.certified && seen.tier < tier::conflict) {
            search.take(index, acceleration, way, 0, seen);
        }
    }
}

}  // namespace

ApproachHead approach_head(const World& world, const DockView& dock) {
    const AgentView& me = world.agents[dock.agent];
    const AgentMemory& plan = world.memory[dock.agent];
    ApproachHead head;
    head.in_flight_count =
            in_flight_schedule(plan, world.tick, me.planning.latency_ticks, head.in_flight);
    head.lead = static_cast<double>(head.in_flight_count) * world.dt;

    if (plan.has_plan && plan.order == OrderKind::Approach) {
        const DockMemory& memory = memory_of(world, dock);
        const Tick covered = plan.plan_tick + plan.schedule_count;
        const Tick brake_tick = plan_brake_tick(plan);
        // What the order asks for by itself, at the beginning of a period: the retreat and the
        // brake start from there, and not from what the body was pushed to.
        const auto asked = [&](Tick period) {
            Vec3 velocity = plan.planned_velocity;  // at plan_tick + 1
            for (std::uint32_t k = 1; k < plan.schedule_count; ++k) {
                if (plan.plan_tick + k < period) {
                    velocity = velocity + plan.schedule[k] * world.dt;
                }
            }
            const Tick coasted = period < brake_tick ? period : brake_tick;
            if (coasted > covered) {
                velocity = velocity + memory.coast_acceleration *
                                              (static_cast<double>(coasted - covered) * world.dt);
            }
            if (period <= brake_tick) {
                return velocity;
            }
            const double gone = static_cast<double>(period - brake_tick) * world.dt;
            const double run = gone < memory.retreat_time ? gone : memory.retreat_time;
            velocity = velocity + memory.retreat_acceleration * run;
            const Vec3 excess = velocity - plan.rest_velocity;
            const double speed = length(excess);
            const double braked = plan.fallback_brake * (gone - run);
            return braked < speed ? velocity - excess * (braked / speed)
                   : gone > run   ? plan.rest_velocity
                                  : velocity;
        };
        bool braking = false;
        for (std::uint32_t k = 0; k < head.in_flight_count; ++k) {
            const Tick period = world.tick + k;
            if (period < covered) {
                continue;
            }
            if (period < brake_tick) {
                head.in_flight[k] = memory.coast_acceleration;
                continue;
            }
            head.in_flight[k] = (asked(period + 1) - asked(period)) * (1.0 / world.dt);
            const double left =
                    memory.retreat_time - static_cast<double>(period - brake_tick) * world.dt;
            if (left < world.dt) {
                // The brake is in it, and may end in it.
                braking = true;
                const double pull = length(memory.retreat_acceleration);
                const double most = left > 0 && pull > plan.fallback_brake ? pull
                                                                           : plan.fallback_brake;
                head.slip += most * world.dt * world.dt / 3.0;
            }
        }
        if (braking) {
            const double pushed = length(me.velocity - asked(world.tick));
            const double declared = dock.uncertainty * world.dt *
                                    static_cast<double>(world.tick - plan.plan_tick);
            head.drift = pushed > declared ? pushed : declared;
        }
    }

    PlanStart start;
    start.position = me.position;
    start.velocity = me.velocity;
    start.in_flight = flying(head);
    start.dt = world.dt;
    start.radius = me.radius;
    const PathState state = commit_start(start);
    head.position = state.position;
    head.velocity = state.velocity;
    head.owner = advance_rigid(dock.owner, head.lead);
    head.arm = rotate(head.owner.orientation * dock.shape.orientation, me.in->control_point);
    return head;
}

Vec3 approach_law(const World& world, const DockView& dock, const DockMemory& memory,
                  const AgentView& agent, const ApproachHead& head, double speed) {
    const Vec3 w = head.owner.angular_velocity;
    const Vec3 out = rotate(head.owner.orientation, dock.shape.axis);
    const Vec3 r = head.position + head.arm - head.owner.position;
    const Vec3 x = head.velocity + cross(w, head.arm) - head.owner.velocity - cross(w, r);
    const Vec3 error = r - rotate(head.owner.orientation, dock.shape.position);
    const double depth = dot(error, out);
    const Vec3 side = error - out * depth;
    const Gains gains = approach_gains(world, agent.planning);

    double closing = speed;
    double feedforward = 0;
    if (speed > 0) {
        const double curve = depth > 0 ? gains.curve(depth) : gains.position * depth;
        if (curve < speed) {
            closing = curve;
            if (depth > 0) {
                feedforward = arrival_deceleration(curve, gains.brake, gains.settle);
            }
        }
    }
    // Turned round on its way out, a late pilot swings past what it is asked for by a share of the
    // whole change, and that is several times the approach speed. So it is stopped first.
    const double outward = dot(x, out);
    if (closing > 0 && outward > 0) {
        closing = closing > outward ? closing - outward : 0.0;
    }
    // Called back and staying, because somebody comes through the way out: it has no business any
    // nearer, and stops as hard as if it left.
    if (speed == 0 && outward < 0 && memory.stage == DockStage::Leaving) {
        const double back = world.config->docking.withdraw_speed;
        const double stopped = -outward * (1.0 / (gains.speed * world.dt) - 1.0);  // by one period
        closing = stopped < back ? -stopped : -back;
    }
    const Vec3 control =
            (out * -closing - side * gains.position - x) * gains.speed + out * feedforward;
    const Vec3 turning = 2.0 * cross(w, x) + cross(w, cross(w, r)) - cross(w, cross(w, head.arm));
    return sustained_acceleration(*agent.in, agent.planning, *world.config,
                                  control + turning - memory.bias,
                                  head.velocity - head.owner.velocity, world.dt);
}

double corridor_forecast(const World& world, const DockView& dock, double speed) {
    const AgentView& me = world.agents[dock.agent];
    const Gains gains = approach_gains(world, me.planning);
    std::uint32_t adrift = 0;
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        adrift += k != dock.agent && world.agents[k].body && !world.agents[k].guided ? 1u : 0u;
    }
    if (adrift == 0 && world.contacts.size() <= (dock.contact != npos ? 1u : 0u)) {
        return infinity;
    }

    double depth = dock.shoe.depth > 0 ? dock.shoe.depth : 0.0;
    double stay = world.config->docking.latch_time;  // s, what is left of it once it is there
    const double outside = depth_at_distance(dock.shape, dock.seat, dock.keep_out);
    const bool inside = in_corridor(memory_of(world, dock));
    Vec3 start{};
    Vec3 before{};
    for (int step = 0; step < max_forecast_steps; ++step) {
        const double t = forecast_step * step;
        const RigidState owner = advance_rigid(dock.owner, t);
        const Vec3 here =
                owner.position + rotate(owner.orientation, dock.seat + dock.shape.axis * depth);
        if (step == 0) {
            before = here;
            start = here;
        }
        // Between two looks the bodies move on; the chord of their relative motion does not let
        // a fast one slip through.
        const double since = step > 0 ? forecast_step : 0.0;
        const auto comes = [&](Vec3 position, Vec3 velocity, double radius, double radius_now,
                               BodyRef body) {
            const Vec3 from = before - position - velocity * (t - since);
            const Vec3 to = here - position - velocity * t;
            double gap = required_gap(world, dock.agent, body);
            if (inside) {
                // What is nearer than that already and stays where it is does not come.
                const double now =
                        length(start - position) - me.radius - radius_now - standing_drift;
                gap = now < gap ? now : gap;
            }
            return chord_closest(from, to).distance < me.radius + radius + gap;
        };
        for (std::uint32_t k = 0; k < world.contacts.size(); ++k) {
            const ContactView& contact = world.contacts[k];
            if (k != dock.contact && comes(contact.position, contact.velocity,
                                           contact_radius_at(contact, t),
                                           contact_radius_at(contact, 0),
                                           BodyRef{Entity::Contact, k})) {
                return t;
            }
        }
        for (std::uint32_t k = 0; adrift > 0 && k < world.agents.size(); ++k) {
            const AgentView& other = world.agents[k];
            if (k != dock.agent && other.body && !other.guided &&
                comes(other.position, other.velocity,
                      other.radius + world.config->safety.uncontrolled_uncertainty * t,
                      other.radius,
                      BodyRef{Entity::Agent, k})) {
                return t;
            }
        }
        before = here;
        if (speed < 0) {
            if (depth >= outside) {
                break;
            }
            depth -= speed * forecast_step;
            depth = depth < outside ? depth : outside;
        } else if (!(speed > 0) || depth <= forecast_arrived) {
            stay -= forecast_step;
            if (stay < 0) {
                break;
            }
        } else {
            const double curve = gains.curve(depth);
            depth -= (curve < speed ? curve : speed) * forecast_step;
            depth = depth > 0 ? depth : 0.0;
        }
    }
    return infinity;
}

bool entry_test(const World& world, DockView& dock, DockMemory& memory) {
    dock.approach_speed = 0;
    memory.approach_speed = 0;
    if (dock.socket == npos) {
        return false;
    }
    const AgentView& me = world.agents[dock.agent];
    const Gains gains = approach_gains(world, me.planning);
    const Vec3 w = dock.owner.angular_velocity;
    const Vec3 out = rotate(dock.owner.orientation, dock.shape.axis);
    const double last = depth_at_distance(dock.shape, dock.seat, dock.keep_out);
    const DockMemory unbiased;

    ApproachHead head;
    head.owner = dock.owner;
    RetreatQuery query = retreat_query(world, dock, std::span<const Vec3>{});
    head.arm = query.arm;
    query.tilt = dock.capture.angle;
    const double commit_time = world.dt * static_cast<double>(1 + me.planning.latency_ticks);

    const auto passes = [&](double speed) {
        for (int k = 0; k < max_depths; ++k) {
            double depth = k <= near_depths
                                   ? near_depth * k / near_depths
                                   : near_depth + far_depth_step * (k - near_depths);
            const bool reached = depth >= last;
            depth = reached ? last : depth;
            const double curve = gains.curve(depth);
            const Vec3 r = rotate(dock.owner.orientation, dock.seat + dock.shape.axis * depth);
            head.position = dock.owner.position + r;
            head.velocity =
                    dock.owner.velocity + cross(w, r) - out * (curve < speed ? curve : speed);
            query.position = head.position;
            query.velocity = head.velocity;
            commit_to(world, dock, approach_law(world, dock, unbiased, me, head, speed),
                      commit_time, query);
            if (!plan_retreat(query).certified) {
                return false;
            }
            if (reached) {
                return true;
            }
        }
        return false;
    };

    double speed = world.sockets[dock.socket].in->approach_speed;
    double refused = 0;  // the next larger one
    int attempt = 0;
    while (!passes(speed)) {
        ++attempt;
        if (attempt == max_speeds) {
            return false;
        }
        refused = speed;
        speed *= 0.5;
    }
    for (int k = 0; refused > 0 && k < finer_speeds; ++k) {
        const double between = 0.5 * (speed + refused);
        (passes(between) ? speed : refused) = between;
    }
    dock.approach_speed = speed;
    memory.approach_speed = speed;
    return true;
}

bool select_dock(const World& world, std::uint32_t index, AgentMemory& memory,
                 std::span<ActiveBody> scratch, Decision& decision) {
    DockView& dock = world.docks[index];
    DockMemory& mine = world.dock_memory[index];
    AgentView& me = world.agents[dock.agent];
    const Vec3 rest = dock.owner.velocity;
    const bool entering = !in_corridor(mine);
    bool tested = false;  // entry_test on this very tick
    if (entering && !at_the_gate(world, index, memory, tested)) {
        return false;
    }

    dock.swept = mine.stage != DockStage::Leaving &&
                 corridor_forecast(world, dock, dock.approach_speed) < infinity;
    if (dock.swept) {
        dock.reason = Reason::CorridorSwept;
        if (entering) {
            return false;
        }
        if (length(me.position - dock.owner.position) >= dock.keep_out) {
            mine.stage = DockStage::Leaving;
        }
    } else if (!entering && has_fled(world, dock, mine)) {
        dock.reason = Reason::CorridorSwept;
        mine.stepped_back = Reason::CorridorSwept;
        mine.stage = DockStage::Leaving;
    }

    const Untouched before(me, memory, decision);
    me.rest_velocity = rest;
    me.target.rest_velocity = rest;
    const ApproachHead head = approach_head(world, dock);
    DockSearch search{world,
                      dock,
                      memory,
                      head,
                      bodies_but_owner(world, dock, rest, memory, scratch,
                                       decision.side_evictions),
                      approach_intent(world, dock),
                      decision};
    // A candidate that commits what the law asks for at `speed`.
    const auto consider = [&](std::uint8_t which, double speed, double cost, bool swept) {
        const Vec3 acceleration = approach_law(world, dock, mine, me, head, speed);
        search.consider(which, acceleration, search.after(acceleration), cost, swept);
    };

    if (entering) {
        consider(candidate::preferred, dock.approach_speed, 0, false);
        if (search.done() && !tested) {
            // The depths were last looked at when the owner was asked to grow, perhaps a while ago.
            const double speed = dock.approach_speed;
            if (!entry_test(world, dock, mine)) {
                before.put_back();
                dock.reason = Reason::NoWayOut;
                return false;
            }
            if (dock.approach_speed != speed) {
                search.found = false;
                consider(candidate::preferred, dock.approach_speed, 0, false);
            }
        }
        if (!search.done()) {
            const BodyRef limiter = decision.evaluation.limiter;
            before.put_back();
            const bool by_owner = limiter == BodyRef{Entity::Contact, dock.contact};
            // Somebody who wants in as well is before it. Anybody else has been asked to make room.
            const bool docking = limiter.kind == Entity::Agent &&
                                 world.agents[limiter.index].dock != npos;
            dock.reason = by_owner  ? Reason::NoWayOut
                          : docking ? Reason::CorridorTaken
                                    : Reason::OwnerCrowded;
            dock.blocker = by_owner ? BodyRef{} : limiter;
            return false;
        }
        mine.stage = DockStage::Inside;
        mine.front = false;
        mine.cleared = false;
        mine.turn_tick = world.tick;
        mine.turn_best = dock.shoe.depth;
    } else {
        bool relisted = false;
        const auto consider_new = [&] {
            if (mine.stage == DockStage::Inside) {
                consider(candidate::preferred, dock.approach_speed, 0, dock.swept);
                if (!search.done()) {
                    consider(candidate::nudge, 0.25 * dock.approach_speed, 1, dock.swept);
                }
                if (!search.done()) {
                    consider(candidate::coast, 0, 2, dock.swept);
                }
            } else {
                consider(candidate::preferred, -world.config->docking.withdraw_speed, 0, false);
            }
            if (!search.done()) {
                const Vec3 leave = search.flight();
                search.consider(candidate::brake, leave, search.after(leave), 3, false);
            }
        };
        consider_new();
        if (!search.done() && memory.has_plan && memory.order == OrderKind::Approach) {
            const Retreat kept = approach_remainder(world, dock, mine, memory);
            if (!kept.certified && me.planning.response_delay > 0) {
                // A late pilot has flown it away. New plans were asked for more than the required
                // gap (select.h, late_by) so that this one could be kept in their place. It
                // cannot, and nothing is gained by that any more.
                for (ActiveBody& body : search.bodies) {
                    body.has_dock = false;
                }
                search.found = false;
                consider_new();
            }
            if (!search.done()) {
                if (!(memory.rest_velocity == rest)) {
                    // It ends at the velocity the owner had then; which bodies share that one is
                    // another question.
                    search.bodies = bodies_but_owner(world, dock, memory.rest_velocity, memory,
                                                     scratch, decision.side_evictions);
                    relisted = true;
                }
                search.consider(candidate::keep, {}, kept, 4, false);
            }
        }
        const auto relist = [&] {
            if (relisted) {
                search.bodies = bodies_but_owner(world, dock, rest, memory, scratch,
                                                 decision.side_evictions);
                relisted = false;
            }
        };
        // The checks look as far as the plan and a few seconds more. What slows it down or turns it
        // round because of somebody may lead into who comes after that, and going on in may not.
        if (mine.stage == DockStage::Leaving || !search.done() ||
            decision.chosen.index != candidate::preferred) {
            // With the owner alone in the way, better() has taken the way that is least bad.
            const Evaluation& seen = decision.evaluation;
            const bool someone = (seen.tier >= tier::conflict || meets_agent(seen)) &&
                                 !(seen.limiter == BodyRef{Entity::Contact, dock.contact});
            if (someone || !room_ahead(search, mine).sure) {
                if (is_out(world, dock, mine, memory)) {
                    // Out here it can go round what comes as well as anybody.
                    before.put_back();
                    start_over(world, *me.in, mine);
                    dock.astray = 0;
                    return false;
                }
                relist();
                Vec3 leave = search.flight();
                Retreat way = search.after(leave);
                if (way.certified && way.retreat_time > 0) {
                    // Not far enough out to stop for good, whatever flight() says: on out.
                    leave = way.retreat;
                    way = search.after(leave);
                }
                if (mine.stage == DockStage::Leaving && way.certified &&
                    way.margin == infinity && soon_out(world, dock, way)) {
                    search.take(candidate::brake, leave, way, 0,
                                search.judge(candidate::brake, leave, way, 0, false));
                } else {
                    take_clearest(search, mine,
                                  mine.stage == DockStage::Inside && search.done() && !someone);
                }
            }
        }
        if (search.done() && decision.chosen.index != candidate::preferred) {
            relist();
            go_on_in(search, mine);
        }
        if (search.done() && decision.chosen.index == candidate::keep &&
            me.planning.response_delay > 0) {
            relist();
            stay_if_clear(search, mine);
            if (decision.chosen.index == candidate::keep) {
                brake_for_socket(search, mine);
            }
        }
        relist();
        leave_in_time(search, mine);
    }

    // It says so while it stands in there and could go on but for another agent.
    if (mine.stage == DockStage::Inside && dock.wanted && !dock.swept &&
        decision.preferred.tier != tier::clear &&
        decision.preferred.limiter.kind == Entity::Agent &&
        dock.shoe.depth > 2.0 * dock.capture.position &&
        dock.shoe.closing < 0.2 * dock.approach_speed) {
        dock.held_up = decision.preferred.limiter;
    }

    mine.coast_acceleration = search.plan.coast;
    mine.retreat_acceleration = search.plan.retreat;
    mine.retreat_time = search.plan.retreat_time;
    dock.retreat_margin = search.plan.margin;
    dock.astray = search.plan.astray;
    world.contingency[dock.agent] = search.plan.path;
    world.intent[dock.agent] = search.intent;
    if (!world.contingency_bounds.empty()) {
        world.contingency_bounds[dock.agent] = path_bounds(search.plan.path);
        world.intent_bounds[dock.agent] = path_bounds(search.intent);
    }
    world.decided[dock.agent] = 1;
    me.rest_velocity = decision.chosen.rest_velocity;
    return true;
}

Retreat approach_remainder(const World& world, const DockView& dock, const DockMemory& memory,
                           const AgentMemory& plan) {
    const ApproachHead head = approach_head(world, dock);
    RetreatQuery query = retreat_query(world, dock, head);
    query.response = plan.response_delay;
    const Tick brake_tick = plan_brake_tick(plan);
    const double ticks = brake_tick >= world.tick
                                 ? static_cast<double>(brake_tick - world.tick)
                                 : -static_cast<double>(world.tick - brake_tick);
    const double left = ticks * world.dt - head.lead;
    query.coast_time = left > 0 ? left : 0.0;
    double retreat_time = memory.retreat_time + (left < 0 ? left : 0.0);
    retreat_time = retreat_time > 0 ? retreat_time : 0.0;
    return check_retreat(query, memory.coast_acceleration, memory.retreat_acceleration,
                         retreat_time, plan.rest_velocity, plan.fallback_brake);
}

Path approach_intent(const World& world, const DockView& dock) {
    const AgentView& me = world.agents[dock.agent];
    Path path;
    path.position = me.position;
    path.velocity = me.velocity;
    path.radius = me.radius;
    const Vec3 excess = me.velocity - dock.owner.velocity;
    const double speed = length(excess);
    if (speed > 0 && me.planning.acceleration > 0) {
        append(path, speed / me.planning.acceleration,
               excess * (-me.planning.acceleration / speed));
    }
    return path;
}

void approach_order(const World& world, const DockView& dock, const DockMemory& memory,
                    const Decision& decision, Guidance& order) {
    // Not approach_head(): `memory` has the new coast and retreat already, and the periods after a
    // gap in the ticks are flown by the old ones. The path knows.
    const Path& path = world.contingency[dock.agent];
    const double lead = in_flight_time(world, dock);
    const PathState head = state_at(path, lead);
    const RigidState owner = advance_rigid(dock.owner, lead);
    const Candidate& chosen = decision.chosen;
    const bool keep = chosen.index == candidate::keep;
    order.kind = OrderKind::Approach;
    order.position = head.position;
    order.velocity = head.velocity;
    order.acceleration = keep ? Vec3{} : chosen.acceleration;
    order.commit_time = keep ? 0.0 : world.dt;
    order.valid_until_tick = chosen.brake_tick > world.tick ? chosen.brake_tick : world.tick;
    order.coast_acceleration = memory.coast_acceleration;
    order.retreat_acceleration = memory.retreat_acceleration;
    order.retreat_time = memory.retreat_time;

    const Vec3 w = owner.angular_velocity;
    const Vec3 r = rotate(owner.orientation, dock.shape.position);
    order.target_position = owner.position + r;
    order.target_velocity = owner.velocity + cross(w, r);
    order.target_acceleration = cross(w, cross(w, r));
    order.target_offset = dock.shape.position;
    order.position_tolerance = dock.capture.position;
    order.velocity_tolerance = dock.capture.speed;
    order.control_point = world.agents[dock.agent].in->control_point;
    order.socket = memory.socket;
    order.phase = memory.stage == DockStage::Leaving ? Phase::Withdraw
                  : memory.ready                     ? Phase::ReadyToLatch
                                                     : Phase::FinalApproach;

    // What the reference motion reaches must not be above the caps of its own order. The speed
    // relative to V is largest where two pieces meet.
    double t = 0;
    for (std::uint32_t k = 0; k <= path.count; ++k) {
        const double speed = length(state_at(path, t).velocity - dock.owner.velocity);
        order.speed_cap = speed > order.speed_cap ? speed : order.speed_cap;
        if (k < path.count) {
            const double size = length(path.segments[k].acceleration);
            order.acceleration_cap = size > order.acceleration_cap ? size : order.acceleration_cap;
            t += path.segments[k].duration;
        }
    }
}

void approach_schedule(const World& world, const DockView& dock, AgentMemory& memory) {
    const Path& path = world.contingency[dock.agent];
    for (std::uint32_t k = 0; k + 1 < memory.schedule_count; ++k) {
        memory.schedule[k] = mean_acceleration(path, world.dt * static_cast<double>(k), world.dt);
    }
}

Path first_way_out(const World& world, const DockView& dock) {
    const AgentView& me = world.agents[dock.agent];
    const std::array<Vec3, max_latency_ticks> none{};
    RetreatQuery query = retreat_query(world, dock, {none.data(), me.planning.latency_ticks});
    commit_to(world, dock, centripetal(dock.owner, me.position), world.dt, query);
    return plan_retreat(query).path;
}

Path way_if_let_go(const World& world, std::uint32_t agent, double& asked) {
    AgentView& me = world.agents[agent];
    const AgentView as_found = me;
    DockView dock;
    const Retreat way =
            way_out_of_lock(world, agent, find_socket(world.sockets, me.in->docking.socket), dock);
    asked = world.config->docking.release_margin + way.astray + late_by(world, agent, way.path);
    me = as_found;
    return way.path;
}

void grant_releases(const World& world, std::span<ActiveBody> scratch,
                    std::span<Guidance> orders) {
    const auto asks = [&](std::uint32_t k) {
        const Agent& agent = *world.agents[k].in;
        return agent.state == FlightState::Excluded && agent.docking.socket != no_id &&
               agent.docking.command == DockingCommand::Withdraw;
    };
    // In order of priority, then id, without room to sort in: every time the first of those that
    // come after the last one asked.
    std::uint32_t last = npos;
    for (std::size_t round = 0; round < world.agents.size(); ++round) {
        std::uint32_t k = npos;
        for (std::uint32_t j = 0; j < world.agents.size(); ++j) {
            const std::int64_t rank = world.agents[j].in->priority;
            const bool after = last == npos || rank < world.agents[last].in->priority ||
                               (rank == world.agents[last].in->priority && j > last);
            if (after && asks(j) && (k == npos || rank > world.agents[k].in->priority)) {
                k = j;
            }
        }
        if (k == npos) {
            return;
        }
        last = k;

        AgentView& me = world.agents[k];
        // Refused: why, and who or what it is waiting for.
        const auto withhold = [&](Reason reason, BodyRef body) {
            const Named who = name_of(world, body);
            orders[k].reason = reason;
            orders[k].limiting_kind = who.kind;
            orders[k].limiting_id = who.id;
        };
        const std::uint32_t socket = find_socket(world.sockets, me.in->docking.socket);
        if (socket == npos || world.sockets[socket].owner == npos) {
            withhold(Reason::SocketMissing, {});
            continue;
        }
        const Socket& seat = *world.sockets[socket].in;
        const ContactView& owner = world.contacts[world.sockets[socket].owner];
        const BodyRef on{Entity::Contact, world.sockets[socket].owner};
        if (owner.in->age > world.config->routing.max_target_age) {
            withhold(Reason::SocketMissing, on);
            continue;
        }
        if (dot(seat_origin(shape_of_socket(seat), me.in->control_point), seat.axis) < 0) {
            withhold(Reason::AxisInward, on);
            continue;
        }
        const std::uint32_t holder = corridor_holder(world, seat.id, seat.corridor, npos);
        std::uint32_t first = holder != npos ? world.docks[holder].agent : npos;
        for (std::uint32_t j = 0; j < world.agents.size() && seat.corridor != no_id; ++j) {
            if (first == npos && orders[j].phase == Phase::ReadyToRelease) {
                const std::uint32_t other =
                        find_socket(world.sockets, world.agents[j].in->docking.socket);
                first = world.sockets[other].in->corridor == seat.corridor ? j : npos;
            }
        }
        if (first != npos) {
            withhold(Reason::CorridorTaken, {Entity::Agent, first});
            continue;
        }

        const AgentView as_found = me;
        DockView dock;
        const Retreat way = way_out_of_lock(world, k, socket, dock);
        BodyRef who = on;
        bool granted = way.certified && clear_of_everybody(world, dock, way, orders, scratch, who);
        if (granted) {
            // The plan is what happens if the orders stop. While they come, somebody idle stays.
            const BodyRef idle = who_idles_in_the_way(world, dock);
            if (idle.kind != Entity::None) {
                granted = false;
                who = idle;
            }
        }
        me = as_found;
        if (!granted) {
            withhold(way.certified ? Reason::CorridorSwept : Reason::NoWayOut, who);
            continue;
        }
        orders[k].phase = Phase::ReadyToRelease;
        world.contingency[k] = way.path;
        world.intent[k] = way.path;
        if (!world.contingency_bounds.empty()) {
            world.contingency_bounds[k] = path_bounds(way.path);
            world.intent_bounds[k] = path_bounds(way.path);
        }
    }
}

}  // namespace flightweave::detail
