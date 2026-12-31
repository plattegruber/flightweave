// Module "giveway": leaving a station that lies in the way of a body which will not go
// round it. Specified in giveway.h.
#include "giveway.h"

#include <cmath>

#include "arrival.h"
#include "hashing.h"
#include "room.h"
#include "select.h"

namespace flightweave::detail {

namespace {

// Time the look-ahead is stretched by per second of flight to the stand-off: the agent is to
// be there, at rest, with time to spare.
constexpr double give_way_travel_factor = 1.5;
// s. Added to the look-ahead of an agent that is not holding (hysteresis).
constexpr double give_way_hysteresis = 2.0;
// The stand-off is never nearer to the required gap than this many sweep tolerances.
constexpr double give_way_floor_tolerances = 10.0;

// A body that will not go round the station.
struct GiveWayMover {
    BodyRef ref{};
    Id id = no_id;
    Vec3 position{};
    Vec3 velocity{};
    double radius = 0;   // m, now
    double growth = 0;   // m/s
    double growth2 = 0;  // m/s^2
};

// Seconds to fly `distance` from rest and stop there: acceleration `a` up to `cruise`, then
// brake `b`.
double give_way_travel_time(double distance, double a, double b, double cruise) {
    const double ramp = cruise * cruise / (2.0 * a) + cruise * cruise / (2.0 * b);
    if (cruise > 0.0 && ramp < distance) {
        return (distance - ramp) / cruise + cruise / a + cruise / b;
    }
    return std::sqrt(2.0 * distance * (a + b) / (a * b));
}

// Considers one body; replaces `best` if this one reaches the station sooner.
void give_way_consider(const World& world, std::uint32_t agent, const GiveWayMover& mover,
                       GiveWay& best, double& best_entry) {
    const AgentView& me = world.agents[agent];
    const AgentMemory& memory = world.memory[agent];
    const Config& config = *world.config;
    const Selection& selection = config.selection;

    if (me.dock != npos && mover.ref == BodyRef{Entity::Contact, world.docks[me.dock].contact}) {
        return;  // the owner of the socket it is bound for: its station rides with that one
    }
    if (mover.ref.kind == Entity::Contact && has_sockets(world, mover.ref.index) &&
        turns_with(world, mover.ref.index, me.target.position, me.target.velocity)) {
        return;  // so does this one's, and what room it has to make there is make_room()'s to say
    }

    // The body origin when the guided point is on station (as hold_path has it).
    const Vec3 station = me.target.position - me.arm;
    const Vec3 p = mover.position - station;
    const Vec3 u = mover.velocity - me.target.velocity;
    const double speed2 = length_squared(u);
    const double still = config.routing.static_speed_tolerance;
    if (!(speed2 > still * still)) {
        return;  // at rest relative to the station: nothing is coming
    }
    const double speed = std::sqrt(speed2);
    const double horizon = config.safety.max_horizon;
    const double closest = -dot(p, u) / speed2;  // s, closest approach of the track line
    const double grown_at = closest < 0.0 ? 0.0 : (closest > horizon ? horizon : closest);

    double margin = selection.comfort_margin + selection.closing_time_margin * speed;
    const double floor = give_way_floor_tolerances * config.safety.sweep_tolerance;
    if (margin < floor) {
        margin = floor;
    }
    const double rho = mover.radius + mover.growth * grown_at +
                       mover.growth2 * (0.5 * grown_at * grown_at) + me.radius +
                       required_gap(world, agent, mover.ref) + margin;

    // From the station to the nearest point of the track line.
    const Vec3 to_line = p + u * closest;
    const double miss2 = length_squared(to_line);
    if (!(miss2 < rho * rho)) {
        return;  // the body passes clear of the station
    }
    const double half = std::sqrt(rho * rho - miss2) / speed;
    const double entry = closest - half;
    const double exit = closest + half;
    if (!(exit > 0.0) || !(entry <= horizon)) {
        return;  // gone by, or too far ahead to say
    }

    // Can the two meet there at all? Not if the agent cannot be back before the body has
    // gone, with the dwell to spare.
    const double speed_cap = me.planning.speed_cap;
    if (!(speed_cap > 0.0) ||
        length(station - me.position) > speed_cap * (exit + config.safety.traffic_dwell)) {
        return;
    }

    // The side: across the track, away from it.
    const Vec3 along = u * (1.0 / speed);
    const Vec3 station_off = -to_line;
    const Vec3 from_body = me.position - mover.position;
    const Vec3 agent_off = from_body - along * dot(from_body, along);
    const double station_miss = std::sqrt(miss2);
    const double agent_miss = length(agent_off);
    const double min_miss = selection.side_min_miss;
    Vec3 side{};
    if (agent_miss > (station_miss > min_miss ? station_miss : min_miss)) {
        side = agent_off * (1.0 / agent_miss);
    } else if (station_miss > min_miss) {
        side = station_off * (1.0 / station_miss);
    } else {
        side = perpendicular_unit(along, memory.lateral_axis);
        if (side == Vec3{}) {
            side = hashed_perpendicular(along, world.seed, me.in->id, mover.id,
                                        channel::give_way);
        }
    }
    const double displacement = rho - dot(station_off, side);
    if (!(displacement > 0.0)) {
        return;
    }

    // Is it time to go?
    const double a = me.planning.acceleration;
    const double b = me.planning.arrival_brake;
    if (!(a > 0.0) || !(b > 0.0)) {
        return;  // it cannot move, or cannot stop where it is sent
    }
    double cruise = speed_cap;
    if (me.group != npos && world.groups[me.group].in != nullptr &&
        world.groups[me.group].in->style.cruise_speed < cruise) {
        cruise = world.groups[me.group].in->style.cruise_speed;
    }
    const double leg = leg_speed_cap(displacement, b, config.routing.brake_leg_fraction);
    if (leg < cruise) {
        cruise = leg;
    }
    double look = selection.anticipation_min + config.safety.traffic_dwell +
                  give_way_travel_factor * give_way_travel_time(displacement, a, b, cruise);
    if (!memory.holding) {
        look += give_way_hysteresis;
    }
    if (!(entry <= look)) {
        return;
    }

    if (!best.active || entry < best_entry) {
        best.active = true;
        best.body = mover.ref;
        best.station = me.target.position;
        best.offset = side * displacement;
        best_entry = entry;
    }
}

}  // namespace

std::span<const std::uint32_t> list_movers(const World& world, std::span<std::uint32_t> out) {
    std::uint32_t count = 0;
    for (std::uint32_t j = 0; j < world.agents.size(); ++j) {
        const AgentView& agent = world.agents[j];
        if (agent.body && agent.in != nullptr && (!agent.guided || world.memory[j].holding)) {
            out[count] = j;
            ++count;
        }
    }
    return out.first(count);
}

GiveWay give_way(const World& world, std::uint32_t agent,
                 std::span<const std::uint32_t> movers) {
    GiveWay result;
    const AgentView& me = world.agents[agent];
    if (!me.guided || !has_goal(me) || me.in == nullptr || world.config == nullptr) {
        return result;
    }
    const Config& config = *world.config;
    double entry = infinity;

    for (const std::uint32_t j : movers) {  // ascending id
        if (j == agent) {
            continue;
        }
        const AgentView& other = world.agents[j];
        GiveWayMover mover;
        mover.ref = {Entity::Agent, j};
        mover.id = other.in->id;
        mover.position = other.position;
        mover.velocity = other.velocity;
        mover.radius = other.radius;
        if (!other.guided) {
            mover.growth = config.safety.uncontrolled_uncertainty;
        } else {
            // A cooperating agent goes round unless it keeps station in a group with another
            // rest velocity; of two such agents the one of lower rank gives way. An agent
            // with this agent's rest velocity is never a body on a track, whatever its
            // velocity is at this instant: it keeps station beside this one, the invariant
            // covers the pair, and a holder that is settling or was pushed about moves at
            // more than static_speed_tolerance without going anywhere.
            const AgentMemory& theirs = world.memory[j];
            const bool outranks = other.in->priority != me.in->priority
                                          ? other.in->priority > me.in->priority
                                          : other.in->id > me.in->id;
            if (!outranks || other.rest_velocity == me.rest_velocity) {
                continue;
            }
            // Its track is its station's, not what its position loop is doing just now.
            if (has_goal(other)) {
                mover.velocity = other.target.velocity;
            }
            if (theirs.hold_allowance > 0.0) {
                mover.radius += theirs.hold_allowance;
            }
        }
        give_way_consider(world, agent, mover, result, entry);
    }
    for (std::uint32_t c = 0; c < world.contacts.size(); ++c) {  // ascending id
        const ContactView& contact = world.contacts[c];
        if (contact.in == nullptr) {
            continue;
        }
        GiveWayMover mover;
        mover.ref = {Entity::Contact, c};
        mover.id = contact.in->id;
        mover.position = contact.position;
        mover.velocity = contact.velocity;
        mover.radius = contact.radius + contact.age_growth;
        mover.growth = contact.growth;
        mover.growth2 = contact.growth2;
        give_way_consider(world, agent, mover, result, entry);
    }
    return result;
}

void apply_give_way(AgentView& agent, AgentMemory& memory) {
    if (!agent.give_way.active) {
        return;
    }
    agent.target.position = agent.give_way.station + agent.give_way.offset;
    if (agent.give_way.room || agent.give_way.refuge) {
        agent.target.velocity = agent.target.velocity + agent.give_way.velocity;
        agent.target.acceleration = agent.target.acceleration + agent.give_way.acceleration;
    }
    memory.holding = false;
}

}  // namespace flightweave::detail
