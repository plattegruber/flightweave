// Module "room", release B: the room a docking needs, and who leaves it. Contracts are in room.h.
#include "room.h"

#include <cmath>

#include "approach.h"
#include "arrival.h"
#include "canonical.h"
#include "dock.h"
#include "path.h"
#include "select.h"
#include "socket.h"

namespace flightweave::detail {
namespace {

constexpr double parked_margin = 0.5;   // m, beside an owner at which nobody comes or goes
constexpr double kept_slack = 0.5;      // m, by which a place that was found may be too near, and
                                       // by which a station must be out before it is gone back to
constexpr double beyond_slack = 0.25;   // m, what a place keeps more than it is asked for, so that
                                       // it does even when it is kept_slack too near
constexpr int straight_steps = 12;     // looks at the straight line of a station that turns
constexpr double worth_moving = 1.6;    // m, that another place must be nearer to the station
constexpr double place_margin = 0.5;    // m, between places, more than the required gap
constexpr double equal_ways = 0.05;     // m: of two places as good as each other the first
constexpr double least_step = 0.25;     // m
constexpr double farthest_place = 60.0;  // m
constexpr int most_steps = 48;
constexpr double pass_time = 10.0;      // s, a station that moves by is looked at so far ahead
constexpr int pass_steps = 5;
constexpr std::uint32_t retry_ticks = 16;  // a place that is good enough is compared this rarely

double nearest_on(Vec3 from, Vec3 to, Vec3 point) {
    const Vec3 along = to - from;
    const double size2 = length_squared(along);
    double share = size2 > 0 ? dot(point - from, along) / size2 : 0.0;
    share = share > 0 ? (share < 1 ? share : 1.0) : 0.0;
    return length(point - (from + along * share));
}

// The distance of `point` from a way; both from the owner's centre.
double from_way(const std::array<Vec3, way_nodes>& node, Vec3 point) {
    double least = nearest_on(node[0], node[1], point);
    const auto part = [&](std::size_t a, std::size_t b) {
        const double d = nearest_on(node[a], node[b], point);
        least = d < least ? d : least;
    };
    part(0, 2);
    part(2, 3);
    part(3, 4);
    part(4, 5);
    part(5, 6);
    part(6, 1);
    return least;
}

// `point` in the half plane through the spin axis `along` (unit): distance from it, and height.
Vec3 swept(Vec3 along, Vec3 point) {
    const double height = dot(point, along);
    return {length(point - along * height), height, 0};
}

std::array<Vec3, way_nodes> swept(Vec3 along, const std::array<Vec3, way_nodes>& node) {
    std::array<Vec3, way_nodes> out{};
    for (std::size_t k = 0; k < way_nodes; ++k) {
        out[k] = swept(along, node[k]);
    }
    return out;
}

// One agent that may have to make room.
struct Seeker {
    const World& world;
    const Rooms& rooms;
    std::uint32_t agent;
    std::uint32_t turns = npos;  // the owner its station turns with; npos: none
    // m, the body origin when it is there. But a slot is a place of the guided point, and the agent
    // does not turn with the owner: then the guided point, and `radius` covers the body however it
    // is turned about that.
    Vec3 station{};
    double radius = 0;
    // m, that it may hold beside its station, and what the others then keep from it on top.
    double slop = 0;

    Seeker(const World& w, const Rooms& r, std::uint32_t k) : world(w), rooms(r), agent(k) {
        const AgentView& me = world.agents[agent];
        for (std::uint32_t c = 0; c < world.contacts.size() && turns == npos; ++c) {
            if (turns_with(world, c, me.target.position, me.target.velocity)) {
                turns = c;
            }
        }
        station = turns != npos ? me.target.position : me.target.position - me.arm;
        radius = turns != npos ? me.radius + length(me.arm) : me.radius;
        const ArrivalPolicy policy =
                me.group != npos ? world.groups[me.group].in->arrival : ArrivalPolicy{};
        slop = policy.position_tolerance + hold_allowance(policy, *world.config);
    }

    Vec3 velocity_at(Vec3 offset) const {
        const Vec3 velocity = world.agents[agent].target.velocity;
        return turns != npos
                       ? velocity + cross(world.contacts[turns].in->angular_velocity, offset)
                       : velocity;
    }

    // m still missing at the station moved by `offset`, of what the rooms at contact `c` ask for;
    // -infinity: they ask for nothing. `who` it is for.
    double missing_at(std::uint32_t c, Vec3 offset, BodyRef* who) const {
        const ContactView& owner = world.contacts[c];
        const AgentView& me = world.agents[agent];
        const Safety& safety = world.config->safety;
        const double comfort = world.config->selection.comfort_margin;
        double size = owner.grown_radius;
        BodyRef grows{Entity::Contact, c};
        bool busy = false;
        for (std::uint32_t k = 0; k < rooms.count; ++k) {
            if (rooms.ways[k].contact == c) {
                busy = true;
                if (rooms.ways[k].reach >= size) {
                    size = rooms.ways[k].reach;
                    grows = BodyRef{Entity::Agent, rooms.ways[k].agent};
                }
            }
        }
        double worst = -infinity;
        const bool larger = size > owner.plain_radius;
        if (!busy && !larger) {
            return worst;
        }

        const Vec3 at = station + offset - owner.position;
        const Vec3 moves = velocity_at(offset) - owner.velocity;
        const double speed = length(moves);
        const double still = world.config->routing.static_speed_tolerance;
        const bool riding = c == turns;
        const bool passing = !riding && speed > still;
        const int looks = passing ? pass_steps : 1;
        const auto note = [&](double missing, BodyRef by) {
            if (missing > worst) {
                worst = missing;
                if (who != nullptr) {
                    *who = by;
                }
            }
        };
        if (larger) {
            const double need = size + radius +
                                required_gap(world, agent, BodyRef{Entity::Contact, c}) +
                                (busy ? comfort : parked_margin);
            for (int look = 0; look < looks; ++look) {
                note(need - length(at + moves * (pass_time * look / pass_steps)), grows);
            }
        }
        const Vec3 w = owner.in->angular_velocity;
        const double spin = length(w);
        for (std::uint32_t k = 0; k < rooms.count; ++k) {
            const RoomWay& way = rooms.ways[k];
            if (way.contact != c) {
                continue;
            }
            const double apart =
                    way.radius + radius + safety.min_surface_gap + 2.0 * safety.tracking_tolerance;
            const double asked = way.margin + slop + kept_slack + beyond_slack;
            const double need = apart + (asked > comfort ? asked : comfort);
            const BodyRef by{Entity::Agent, way.agent};
            if (riding) {
                note(need - from_way(way.node, at), by);
                const double brake = me.planning.contingency_brake;
                const double stops = brake > 0 ? 2.0 * world.dt + 0.5 * speed / brake : 0.0;
                note(need - from_way(way.node, at + moves * stops), by);
                // Check N lets it fly straight on, and somebody behind the axis into the axis.
                const double ahead = anticipation_time(world, way.agent,
                                                       BodyRef{Entity::Agent, agent}, speed);
                for (int look = 1; look <= straight_steps; ++look) {
                    const Vec3 there = at + moves * (ahead * look / straight_steps);
                    note(apart + slop + kept_slack + beyond_slack -
                                 nearest_on(way.node[0], way.node[1], there),
                         by);
                }
                continue;
            }
            const bool sweeps = spin * length(way.node[1]) > still;
            const Vec3 along = sweeps ? w * (1.0 / spin) : Vec3{};
            const std::array<Vec3, way_nodes> node = sweeps ? swept(along, way.node) : way.node;
            for (int look = 0; look < looks; ++look) {
                const Vec3 there = at + moves * (pass_time * look / pass_steps);
                note(need - from_way(node, sweeps ? swept(along, there) : there), by);
            }
        }
        return worst;
    }

    double missing(Vec3 offset, BodyRef* who) const {
        double worst = -infinity;
        for (std::uint32_t c = 0; c < world.contacts.size(); ++c) {
            BodyRef by{};
            const double here = missing_at(c, offset, &by);
            if (here > worst) {
                worst = here;
                if (who != nullptr) {
                    *who = by;
                }
            }
        }
        return worst;
    }

    // Where agent `j` belongs, body origin, and whether that says anything: the place it was led
    // to, the station it has, or where it stands if nobody sends it anywhere. `size`: its radius
    // about that.
    bool belongs(std::uint32_t j, Vec3& where, double& size) const {
        const AgentView& other = world.agents[j];
        size = other.radius;
        if (!other.body) {
            return false;
        }
        if (!other.guided || !has_goal(other)) {
            where = other.position;
            return true;
        }
        where = other.target.position - other.arm;
        if (turns != npos && other.dock == npos &&
            turns_with(world, turns, other.target.position, other.target.velocity)) {
            where = other.target.position;
            size += length(other.arm);
        }
        if (j < agent) {
            where = where + other.give_way.offset;  // asked already
        } else if (other.dock == npos) {
            where = where + remembered_offset(j);
        }
        return true;
    }

    // What agent `k` was told at the last tick, reference axes; zero if nothing.
    Vec3 remembered_offset(std::uint32_t k) const {
        const AgentMemory& memory = world.memory[k];
        if (memory.room_owner == no_id) {
            return {};
        }
        if (!memory.room_turns) {
            return memory.room_offset;
        }
        const std::uint32_t c = find_contact(world.contacts, memory.room_owner);
        return c != npos ? rotate(owner_state(world.contacts[c]).orientation, memory.room_offset)
                         : Vec3{};
    }

    // The same for a place: also clear of the bodies and places of the others.
    double missing_place(Vec3 offset) const {
        const Safety& safety = world.config->safety;
        const Vec3 place = station + offset;
        double worst = missing(offset, nullptr);
        for (std::uint32_t c = 0; c < world.contacts.size(); ++c) {
            const ContactView& contact = world.contacts[c];
            const double need = contact.radius + radius +
                                required_gap(world, agent, BodyRef{Entity::Contact, c}) +
                                world.config->selection.comfort_margin;
            const double here = need - length(place - contact.position);
            worst = here > worst ? here : worst;
        }
        for (std::uint32_t j = 0; j < world.agents.size(); ++j) {
            Vec3 where{};
            double size = 0;
            if (j == agent || !belongs(j, where, size)) {
                continue;
            }
            const double here = size + radius + safety.min_surface_gap +
                                2.0 * safety.tracking_tolerance + place_margin -
                                length(place - where);
            worst = here > worst ? here : worst;
        }
        return worst;
    }

    // Can it stay at that place of a turning owner?
    bool can_ride(Vec3 offset) const {
        if (turns == npos) {
            return true;
        }
        const ContactView& owner = world.contacts[turns];
        const Vec3 w = owner.in->angular_velocity;
        const double spin = length(w);
        const double before = length(cross(w, station - owner.position));
        const double after = length(cross(w, station + offset - owner.position));
        const Planning& planning = world.agents[agent].planning;
        const double share = world.config->docking.station_share;
        return after <= before ||
               (after <= share * planning.speed_cap && spin * after <= share * planning.acceleration);
    }

    // The nearest good place along unit `direction`; false: there is none.
    bool along(Vec3 direction, Vec3& offset) const {
        double go = 0;
        for (int step = 0; step < most_steps && go <= farthest_place; ++step) {
            const Vec3 there = direction * go;
            const double lacks = missing_place(there);
            if (!(lacks > 0)) {
                offset = there;
                return can_ride(there);
            }
            go += lacks > least_step ? lacks : least_step;
        }
        return false;
    }

    bool find_place(Vec3& best) const {
        const Vec3 position = world.agents[agent].position;
        bool found = false;
        double least = infinity;
        const auto attempt = [&](Vec3 direction) {
            const double size = length(direction);
            Vec3 offset{};
            if (!(size > 1e-6) || !along(direction * (1.0 / size), offset)) {
                return;
            }
            // Nearer to where it is counts too: it is not sent across the corridor.
            const double cost = length(offset) + 0.5 * length(station + offset - position);
            if (!found || cost < least - equal_ways) {
                found = true;
                least = cost;
                best = offset;
            }
        };
        for (std::uint32_t c = 0; c < world.contacts.size(); ++c) {
            if (world.contacts[c].grown_radius > world.contacts[c].plain_radius || c == turns) {
                attempt(station - world.contacts[c].position);
            }
        }
        for (std::uint32_t k = 0; k < rooms.count; ++k) {
            const Vec3 at = station - world.contacts[rooms.ways[k].contact].position;
            const Vec3 axis = normalized(rooms.ways[k].node[1] - rooms.ways[k].node[0]);
            attempt(at);
            attempt(at - rooms.ways[k].node[0] - axis * dot(at - rooms.ways[k].node[0], axis));
        }
        const Quat axes = turns != npos ? owner_state(world.contacts[turns]).orientation : Quat{};
        for (int code = 0; code < 27; ++code) {
            const Vec3 direction{static_cast<double>(code % 3 - 1),
                                 static_cast<double>(code / 3 % 3 - 1),
                                 static_cast<double>(code / 9 - 1)};
            attempt(rotate(axes, direction));
        }
        return found;
    }
};

void forget(AgentMemory& memory) {
    memory.room_owner = no_id;
    memory.room_turns = false;
    memory.room_offset = {};
}

}  // namespace

bool turns_with(const World& world, std::uint32_t contact, Vec3 position, Vec3 velocity) {
    const ContactView& owner = world.contacts[contact];
    const double still = world.config->routing.static_speed_tolerance;
    const Vec3 turning = cross(owner.in->angular_velocity, position - owner.position);
    return length(turning) > still && length(velocity - owner.velocity - turning) <= still;
}

bool has_sockets(const World& world, std::uint32_t contact) {
    for (const SocketView& socket : world.sockets) {
        if (socket.owner == contact) {
            return true;
        }
    }
    return false;
}

RoomWay way_of(const World& world, const DockView& dock, const Planning& planning, bool staging) {
    const AgentView& me = world.agents[dock.agent];
    RoomWay way;
    way.agent = dock.agent;
    way.contact = dock.contact;
    way.radius = me.radius;
    way.reach = length(dock.seat) + me.radius;
    const RigidState owner{{}, {}, dock.owner.orientation, dock.owner.angular_velocity};
    const auto axis_at = [&](double depth, double t) {
        return rotate(advance_rigid(owner, t).orientation, dock.seat + dock.shape.axis * depth);
    };
    const double edge = depth_at_distance(dock.shape, dock.seat, dock.keep_out);
    way.node.fill(axis_at(0, 0));
    way.node[1] = axis_at(staging && dock.staging_depth > edge ? dock.staging_depth : edge, 0);
    const double push = planning.retreat_push;
    const double brake = planning.contingency_brake;
    if (!(push > 0) || !(brake > 0) || !(edge > 0)) {
        return way;
    }
    // One acceleration, constant in the reference axes, that begins with the velocity of the turning
    // axis at `depth` and is where the axis has the depth `edge` by then; from there on the brake.
    struct Out {
        Vec3 middle{};  // halfway in time
        Vec3 edge{};
        Vec3 end{};
    };
    const auto leave = [&](double depth) {
        const Vec3 from = axis_at(depth, 0);
        const Vec3 rides = cross(owner.angular_velocity, from);
        double time = std::sqrt(2.0 * (edge - depth) / push);
        // The axis turning away helps or hinders: the time for which it takes just the push.
        const Vec3 first = axis_at(edge, time) - from - rides * time;
        const double pull = 2.0 * length(first) / (time * time);
        time = time * std::sqrt(pull / push);
        Out out;
        out.edge = axis_at(edge, time);
        const Vec3 gone = out.edge - from - rides * time;
        out.middle = from + rides * (0.5 * time) + gone * 0.25;
        const Vec3 speed = time > 0 ? rides + gone * (2.0 / time) : rides;
        out.end = out.edge + speed * (length(speed) / (2.0 * brake));
        return out;
    };
    const Out seat = leave(0);
    way.node[2] = seat.middle;
    way.node[3] = seat.edge;
    way.node[4] = seat.end;
    way.node[5] = leave(edge / 3.0).end;
    way.node[6] = leave(edge * (2.0 / 3.0)).end;
    return way;
}

Rooms collect_rooms(const World& world) {
    Rooms rooms;
    const auto add = [&](const RoomWay& way) {
        if (rooms.count < max_ways) {
            rooms.ways[rooms.count] = way;
            ++rooms.count;
        }
    };
    for (std::uint32_t i = 0; i < world.docks.size(); ++i) {
        const DockView& dock = world.docks[i];
        const DockMemory& mine = world.dock_memory[i];
        if (dock.contact == npos) {
            continue;
        }
        if (in_corridor(mine)) {
            add(way_of(world, dock, world.agents[dock.agent].planning, false));
        } else if (mine.front && dock.wanted && mine.approach_speed > 0) {
            add(way_of(world, dock, world.agents[dock.agent].planning, true));
        }
    }
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const Agent& in = *world.agents[k].in;
        DockView dock;
        Planning planning;
        if (in.state == FlightState::Excluded && in.docking.command == DockingCommand::Withdraw &&
            in.docking.socket != no_id && locked_dock(world, k, dock, planning)) {
            RoomWay way = way_of(world, dock, planning, false);
            const Path out = way_if_let_go(world, k, way.margin);
            for (std::uint32_t n = 2; n <= 4; ++n) {
                const double t = out.rest_time * static_cast<double>(n - 1) / 3.0;
                way.node[n] = state_at(out, t).position - dock.owner.position -
                              dock.owner.velocity * t;
            }
            add(way);
        }
    }
    rooms.any = rooms.count > 0;
    for (const ContactView& contact : world.contacts) {
        rooms.any = rooms.any || contact.grown_radius > contact.plain_radius;
    }
    return rooms;
}

GiveWay make_room(const World& world, const Rooms& rooms, std::uint32_t agent) {
    GiveWay out;
    AgentView& me = world.agents[agent];
    AgentMemory& memory = world.memory[agent];
    if (!me.guided || me.dock != npos || !has_goal(me)) {
        forget(memory);
        return out;
    }
    Seeker seeker(world, rooms, agent);
    me.rides = seeker.turns != npos && has_sockets(world, seeker.turns);
    if (!rooms.any) {
        forget(memory);
        return out;
    }
    BodyRef who{};
    const double lacks = seeker.missing({}, &who);
    // Out at last only when that is clear.
    if (!(lacks > (memory.room_owner != no_id ? -kept_slack : 0.0))) {
        forget(memory);
        return out;
    }
    const Id turns_with =
            seeker.turns != npos ? world.contacts[seeker.turns].in->id : no_id;
    Vec3 offset = seeker.remembered_offset(agent);
    const bool had = memory.room_owner != no_id && memory.room_turns == (turns_with != no_id) &&
                     (turns_with == no_id || memory.room_owner == turns_with) &&
                     !(seeker.missing_place(offset) > kept_slack);
    // What is missing at the station is the least it has to move: only if the place it has is
    // much further than that can another be better.
    const bool compare = had && length(offset) > lacks + worth_moving &&
                         (world.tick + me.in->id) % retry_ticks == 0;
    if (!had || compare) {
        Vec3 fresh{};
        const bool found = seeker.find_place(fresh);
        if (!had && !found) {
            forget(memory);
            return out;
        }
        if (!had || (found && length(fresh) < length(offset) - worth_moving)) {
            offset = fresh;
            memory.room_turns = turns_with != no_id;
            memory.room_owner = memory.room_turns ? turns_with : name_of(world, who).id;
            memory.room_offset =
                    memory.room_turns
                            ? rotate(conjugate(owner_state(world.contacts[seeker.turns])
                                                       .orientation),
                                     offset)
                            : offset;
        }
    }

    out.active = true;
    out.room = true;
    out.body = who;
    out.station = me.target.position;
    out.offset = offset;
    if (seeker.turns != npos) {
        const Vec3 w = world.contacts[seeker.turns].in->angular_velocity;
        out.velocity = cross(w, offset);
        out.acceleration = cross(w, out.velocity);
    }
    return out;
}

BodyRef who_stands_in(const World& world, const DockView& dock) {
    if (dock.contact == npos) {
        return {};
    }
    const RoomWay way = way_of(world, dock, world.agents[dock.agent].planning, true);
    const auto stands = [&](Vec3 position, double radius, BodyRef body) {
        return from_way(way.node, position - dock.owner.position) <
               way.radius + radius + required_gap(world, dock.agent, body);
    };
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const AgentView& other = world.agents[k];
        const BodyRef body{Entity::Agent, k};
        const bool docking = other.dock != npos && world.docks[other.dock].contact == dock.contact;
        if (k != dock.agent && other.body && !docking &&
            stands(other.position, other.radius, body)) {
            return body;
        }
    }
    for (std::uint32_t c = 0; c < world.contacts.size(); ++c) {
        const ContactView& contact = world.contacts[c];
        const BodyRef body{Entity::Contact, c};
        if (c != dock.contact && stands(contact.position, contact.radius, body)) {
            return body;
        }
    }
    return {};
}

BodyRef who_comes_through(const World& world, const DockView& dock, double seconds) {
    if (dock.contact == npos) {
        return {};
    }
    const RoomWay way = way_of(world, dock, world.agents[dock.agent].planning, true);
    const Vec3 w = dock.owner.angular_velocity;
    constexpr double look = 0.5;  // s
    for (double t = 0; t <= seconds; t += look) {
        const RigidState owner = advance_rigid({{}, {}, Quat{}, w}, t);
        const auto comes = [&](Vec3 position, Vec3 velocity, double radius, BodyRef body) {
            // Turned back with the owner, so that the way stays where it is.
            const Vec3 at = rotate(conjugate(owner.orientation),
                                   position - dock.owner.position +
                                           (velocity - dock.owner.velocity) * t);
            return from_way(way.node, at) <
                   way.radius + radius + required_gap(world, dock.agent, body);
        };
        for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
            const AgentView& other = world.agents[k];
            const BodyRef body{Entity::Agent, k};
            if (k != dock.agent && other.body && !other.guided &&
                comes(other.position, other.velocity, other.radius, body)) {
                return body;
            }
        }
        for (std::uint32_t c = 0; c < world.contacts.size(); ++c) {
            const ContactView& contact = world.contacts[c];
            const BodyRef body{Entity::Contact, c};
            if (c != dock.contact &&
                comes(contact.position, contact.velocity,
                      contact.radius + contact.age_growth + contact.growth * t +
                              0.5 * contact.growth2 * t * t,
                      body)) {
                return body;
            }
        }
    }
    return {};
}

}  // namespace flightweave::detail
