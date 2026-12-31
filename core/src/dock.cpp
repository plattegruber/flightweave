// Module "dock", release B: the life of a docking. Contracts are in dock.h.
#include "dock.h"

#include <cmath>

#include "approach.h"
#include "canonical.h"
#include "flightweave/pilot.h"
#include "membership.h"
#include "path.h"
#include "planning_limits.h"
#include "room.h"
#include "select.h"
#include "socket.h"
#include "sweep.h"

namespace flightweave::detail {
namespace {

constexpr double bias_share = 0.1;         // of what the last period showed, per tick
constexpr double progress_share = 0.1;     // of approach_speed * turn_time: the least progress
// Of each capture tolerance: ready is only claimed inside it. The shoe is seen once a tick, and not
// where it is but where it was measured: at the edge itself it may be out. A fifth of the usual
// 0.05 m and 0.05 m/s is one standard deviation of a sensor good to 0.01 m and 0.01 m/s.
constexpr double ready_share = 0.8;
// The position keeps less: what pushes a drone holds it off by centimetres for as long as it lasts,
// and one that is kept at 0.04 m of 0.05 m would never be ready.
constexpr double ready_position_share = 0.95;
constexpr double return_depth = 1.0;       // m: one that is leaving turns round no nearer than this
constexpr double same_station = 0.01;      // m: less than that is the same station
constexpr double centre_distance = 1.0;    // m: nearer to the centre there is no direction to take
constexpr double hold_time_rounding = 1e-9;  // s
constexpr double turns_alone = 3.0;        // turn_time for one that nobody waits for
constexpr double room_lead = 5.0;          // s, at its top speed: so far ahead room is made for it

double dock_seconds(const World& world, Tick since) {
    return static_cast<double>(world.tick - since) * world.dt;
}

// The gap of S: what release A keeps between an agent and a contact.
double gap_to(const World& world, std::uint32_t contact) {
    const Safety& safety = world.config->safety;
    return safety.min_surface_gap + safety.tracking_tolerance +
           (contact != npos ? world.contacts[contact].margin : 0.0);
}

bool track_is_fresh(const World& world, std::uint32_t contact) {
    return contact != npos &&
           world.contacts[contact].in->age <= world.config->routing.max_target_age;
}

void raise(double& value, double to) {
    value = to > value ? to : value;
}

// The largest reach of agent `k` over the sockets of `contact`, its own (`except`) left out.
double reach_elsewhere(const World& world, std::uint32_t contact, Id except, std::uint32_t k) {
    double out = 0;
    for (std::uint32_t s = 0; s < world.sockets.size(); ++s) {
        if (world.sockets[s].owner == contact && world.sockets[s].in->id != except) {
            raise(out, socket_reach(world, s, k));
        }
    }
    return out;
}

// The proxy, and everybody who counts at `contact` but `skip`.
double size_without(const World& world, std::span<const DockView> docks,
                    std::span<const DockMemory> memory, std::uint32_t contact,
                    std::uint32_t skip) {
    double out = world.contacts[contact].plain_radius;
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const std::uint32_t s = k == skip ? npos : counted_socket(world, docks, memory, k);
        if (s != npos && world.sockets[s].owner == contact) {
            raise(out, socket_reach(world, s, k));
        }
    }
    return out;
}

void set_size(ContactView& contact, double radius) {
    contact.radius = radius;
    contact.sphere_count = radius > contact.plain_radius ? 0 : contact.plain_spheres;
}

double staging_depth_at(const World& world, const Socket& socket, const SocketShape& shape,
                        Vec3 seat, double full_radius, double radius) {
    return socket.staging > 0 ? socket.staging
                              : depth_at_distance(shape, seat,
                                                  full_radius + radius +
                                                          world.config->docking.staging_gap);
}

Vec3 staging_place(const DockView& dock) {
    return dock.owner.position +
           rotate(dock.owner.orientation, dock.seat + dock.shape.axis * dock.staging_depth);
}

void remember_socket(DockMemory& memory, const Socket& socket, double pilot_share) {
    memory.owner = socket.owner;
    memory.corridor = socket.corridor;
    memory.position = socket.position;
    memory.axis = socket.axis;
    memory.orientation = socket.orientation;
    memory.funnel_radius = socket.funnel_radius;
    memory.funnel_slope = socket.funnel_slope;
    memory.funnel_depth = socket.capture.position;
    memory.uncertainty = socket.motion_uncertainty + pilot_share;
}

// It gives up its turn or its corridor, for turn_time at least, and joins the queue at the back.
void step_back(const World& world, DockMemory& memory, Reason why) {
    memory.stepped_back = why;
    memory.front = false;
    memory.cleared = false;
    memory.front_since = world.tick;
    memory.waiting_since = world.tick;
    memory.approach_speed = 0;
    memory.stage = DockStage::Transit;
}

bool still_rests(const World& world, const DockMemory& memory) {
    return memory.stepped_back != Reason::None &&
           dock_seconds(world, memory.front_since) < world.config->docking.turn_time;
}

// Reasons with which an agent may have the turn, or ask for it.
bool may_queue(Reason reason) {
    return reason == Reason::None || reason == Reason::OwnerManoeuvring;
}

bool share_a_corridor(const DockMemory& a, const DockMemory& b) {
    return a.socket == b.socket || (a.corridor != no_id && a.corridor == b.corridor);
}

// Does dock `i` go before dock `j`: priority, then the longer wait, then the lower id.
bool goes_before(const World& world, std::uint32_t i, std::uint32_t j) {
    const Agent& a = *world.agents[world.docks[i].agent].in;
    const Agent& b = *world.agents[world.docks[j].agent].in;
    if (a.priority != b.priority) {
        return a.priority > b.priority;
    }
    const DockMemory& mine = world.dock_memory[i];
    const DockMemory& theirs = world.dock_memory[j];
    if (mine.waiting_since != theirs.waiting_since) {
        return mine.waiting_since < theirs.waiting_since;
    }
    return a.id < b.id;
}

// An agent waits if it has a place to wait at and neither the turn nor the corridor.
bool is_waiting(const DockView& dock, const DockMemory& memory) {
    return !in_corridor(memory) && !memory.front && dock.reason != Reason::SocketMissing;
}

// The first reason of the list in dock.h that applies.
Reason why_not(const World& world, const DockView& dock, const DockMemory& memory) {
    const AgentView& me = world.agents[dock.agent];
    const Docking& say = me.in->docking;
    const DockingPolicy& policy = world.config->docking;
    const bool inside = in_corridor(memory);
    if (say.command != DockingCommand::Approach || say.socket != memory.socket) {
        return Reason::Withdrawing;
    }
    if (dock.socket == npos || !track_is_fresh(world, dock.contact)) {
        return Reason::SocketMissing;
    }
    const Socket& socket = *world.sockets[dock.socket].in;
    const Contact& owner = *world.contacts[dock.contact].in;
    if (socket.state != SocketState::Open || world.sockets[dock.socket].locked != npos) {
        return Reason::SocketTaken;
    }
    if (!(me.in->ability.turn_rate > 0) || !(me.in->ability.turn_acceleration > 0)) {
        return Reason::CannotDock;
    }
    if (!me.guided) {
        return Reason::ControlLost;
    }
    if (!inside && dot(dock.seat, dock.shape.axis) < 0) {
        return Reason::AxisInward;
    }
    const double spin = length(dock.owner.angular_velocity);
    if (spin > policy.turn_share * me.in->ability.turn_rate) {
        return Reason::SpinTooFast;
    }
    const double r = length(dock.seat + dock.shape.axis * dock.staging_depth);
    if (!inside && (spin * spin * r > policy.station_share * me.planning.acceleration ||
                    spin * r > policy.station_share * me.planning.speed_cap)) {
        return Reason::SpinTooFast;
    }
    if (length(owner.acceleration) + length(owner.angular_acceleration) * dock.keep_out >
        socket.motion_uncertainty) {
        return Reason::OwnerManoeuvring;
    }
    if (!inside && socket.staging > 0 &&
        r < dock.keep_out + world.config->selection.comfort_margin +
                    0.1 * spin * dock.keep_out) {
        return Reason::StagingTooClose;
    }
    return Reason::None;
}

// Inside to Leaving and back. `had`: it was in the corridor at the last tick already.
void corridor_stage(const World& world, DockView& dock, DockMemory& memory, bool had) {
    const DockingPolicy& policy = world.config->docking;
    const ShoeState& shoe = dock.shoe;
    const auto start_clock = [&] {
        memory.turn_tick = world.tick;
        memory.turn_best = shoe.depth;
    };
    if (had && memory.stage == DockStage::Inside && dock.wanted) {
        const double least = memory.approach_speed * policy.turn_time * progress_share;
        if (memory.ready) {
            memory.turn_tick = world.tick;
        } else if (shoe.depth < memory.turn_best - least) {
            start_clock();
        } else if (!memory.capturing && dock_seconds(world, memory.turn_tick) > policy.turn_time) {
            memory.stepped_back = Reason::Stalled;
        }
    }
    if (dock.wanted && memory.stepped_back != Reason::None) {
        dock.reason = memory.stepped_back;
        dock.wanted = false;
    }
    const double room = funnel_room(dock.shape, shoe.depth, shoe.side);
    const double centre = length(world.agents[dock.agent].position - dock.owner.position);
    if (dock.wanted &&
        (room < 0 || (centre < dock.keep_out &&
                      shoe.angle_error > attitude_envelope(dock.capture.angle, shoe.depth)))) {
        dock.reason = Reason::OffApproach;
        dock.wanted = false;
    }
    if (!dock.wanted) {
        memory.stage = DockStage::Leaving;
        return;
    }
    if (memory.stage != DockStage::Leaving) {
        return;
    }
    const double depth = shoe.depth > 0 ? shoe.depth : 0;
    const double allowed = dock.shape.funnel_radius + dock.shape.funnel_slope * depth;
    if (shoe.depth >= return_depth && shoe.side <= 0.5 * allowed &&
        shoe.angle_error <= policy.entry_angle) {
        memory.stage = DockStage::Inside;
        start_clock();
    } else {
        dock.reason = Reason::OffApproach;
        dock.wanted = false;
    }
}

// The acceleration nobody ordered, relative to the owner, from what the last period showed.
void learn_bias(const World& world, const DockView& dock, DockMemory& memory) {
    const AgentView& me = world.agents[dock.agent];
    const AgentMemory& plan = world.memory[dock.agent];
    if (!plan.has_plan || plan.order != OrderKind::Approach || plan.plan_tick + 1 != world.tick) {
        return;
    }
    const Vec3 seen = (me.velocity - plan.planned_velocity -
                       (dock.owner.velocity - memory.owner_velocity)) *
                      (1.0 / world.dt);
    memory.bias = memory.bias + (seen - memory.bias) * bias_share;
    const double size = length(memory.bias);
    if (size > dock.uncertainty) {
        memory.bias = memory.bias * (dock.uncertainty / size);
    }
}

// Is there a shoe in the funnel of the socket it names, nearer to the owner than an ordinary agent
// may be? The owner is as large here as those who are locked in it make it: nobody else is known
// yet.
bool stands_in_funnel(const World& world, const DockView& dock) {
    if (dock.socket == npos || !track_is_fresh(world, dock.contact) ||
        dot(dock.seat, dock.shape.axis) < 0) {
        return false;
    }
    const AgentView& me = world.agents[dock.agent];
    double full = world.contacts[dock.contact].in->proxy.radius;
    for (std::uint32_t j = 0; j < world.agents.size(); ++j) {
        if (world.agents[j].in->state == FlightState::Excluded) {
            const std::uint32_t socket =
                    counted_socket(world, world.docks, world.dock_memory, j);
            if (socket != npos && world.sockets[socket].owner == dock.contact) {
                raise(full, socket_reach(world, socket, j));
            }
        }
    }
    return length(me.position - dock.owner.position) <
                   full + me.radius + gap_to(world, dock.contact) &&
           funnel_room(dock.shape, dock.shoe.depth, dock.shoe.side) >= 0;
}

// First pass of resolve_docks() for one agent: has it a dock, about which socket, and where are
// socket, owner and shoe. False: it has none. `had` as above.
bool find_dock(const World& world, const Memory& previous, std::uint32_t k, DockView& dock,
               DockMemory& memory, bool& had) {
    const AgentView& me = world.agents[k];
    const Docking& say = me.in->docking;
    const std::uint32_t before = find_dock_memory(previous, me.in->id);
    had = before != npos && in_corridor(previous.docks[before]);
    if (me.in->state == FlightState::Excluded) {
        return false;
    }
    const bool approach = say.command == DockingCommand::Approach;
    if (!had && !approach && say.socket == no_id) {
        return false;
    }

    if (had || (before != npos && previous.docks[before].socket == say.socket)) {
        memory = previous.docks[before];
    } else {
        memory = DockMemory{};
        memory.agent = me.in->id;
        memory.socket = say.socket;
        memory.waiting_since = world.tick;
    }
    dock = DockView{};
    dock.agent = k;
    dock.socket = memory.socket != no_id ? find_socket(world.sockets, memory.socket) : npos;
    const Socket* socket = dock.socket != npos ? world.sockets[dock.socket].in : nullptr;
    if (had && socket != nullptr && has_moved(memory, *socket)) {
        socket = nullptr;
        dock.socket = npos;
    }
    if (had) {
        dock.contact = find_contact(world.contacts, memory.owner);
    } else if (socket != nullptr) {
        dock.contact = world.sockets[dock.socket].owner;
        remember_socket(memory, *socket,
                        world.config->docking.pilot_uncertainty * me.planning.contingency_brake);
    }
    dock.owner = dock.contact != npos
                         ? owner_state(world.contacts[dock.contact])
                         : advance_rigid({memory.owner_position, memory.owner_velocity,
                                          memory.owner_orientation, memory.owner_angular_velocity},
                                         static_cast<double>(world.elapsed_ticks) * world.dt);
    dock.shape = shape_of_memory(memory);
    dock.seat = seat_origin(dock.shape, me.in->control_point);
    dock.orientation = dock.owner.orientation * dock.shape.orientation;
    dock.shoe = shoe_state(me, dock.owner, dock.shape);
    if (socket != nullptr) {
        dock.capture = socket->capture;
    }
    if (had) {
        return true;
    }
    if (stands_in_funnel(world, dock)) {
        memory.stage = DockStage::Inside;
        memory.stepped_back = Reason::None;
        memory.front = false;
        memory.cleared = false;
        memory.approach_speed = socket->approach_speed;
        memory.turn_tick = world.tick;
        memory.turn_best = dock.shoe.depth;
        return true;
    }
    return approach;
}

// The other agent, guided and not in a corridor of that owner, whose way of stopping would come too
// near to owner `contact` if it were `radius` large; npos: nobody's.
std::uint32_t who_is_too_near(const World& world, std::uint32_t contact, double radius,
                              std::uint32_t not_agent) {
    const ContactView& owner = world.contacts[contact];
    const Safety& safety = world.config->safety;
    const Path track = constant_velocity_path(owner.position, owner.velocity,
                                              radius + owner.age_growth, owner.growth,
                                              owner.growth2);
    std::uint32_t docks_here = npos;  // named last: it goes in and is gone, the other one stays
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const AgentView& other = world.agents[k];
        if (k == not_agent || !other.guided) {
            continue;
        }
        double sees = owner.grown_radius;
        const bool here = other.dock != npos && world.docks[other.dock].contact == contact;
        if (here && docks_here != npos) {
            continue;
        }
        if (here) {
            if (in_corridor(world.dock_memory[other.dock])) {
                continue;
            }
            sees = world.docks[other.dock].seen_radius;
        }
        if (sees >= radius) {
            continue;
        }
        const Path& way = world.contingency[k];
        const double dwells = way.rest_time + safety.traffic_dwell;
        const bool stays = owner.obstacle && length(other.rest_velocity - owner.velocity) <=
                                                     world.config->routing.static_speed_tolerance;
        const double until = stays                         ? infinity
                             : dwells < safety.max_horizon ? dwells
                                                           : safety.max_horizon;
        const Clearance seen =
                sweep(way, track, 0, until,
                      required_gap(world, k, BodyRef{Entity::Contact, contact}),
                      safety.sweep_tolerance);
        if (!seen.clear && !here) {
            return k;
        }
        docks_here = seen.clear ? docks_here : k;
    }
    return docks_here;
}

// Reasons an agent had on station, which it takes along when it steps back.
bool kept_it_out(Reason reason) {
    return reason == Reason::Aligning || reason == Reason::CorridorTaken ||
           reason == Reason::OwnerCrowded || reason == Reason::NoWayOut ||
           reason == Reason::CorridorSwept || reason == Reason::OwnerManoeuvring;
}

}  // namespace

bool in_corridor(const DockMemory& memory) {
    return memory.stage == DockStage::Inside || memory.stage == DockStage::Leaving;
}

double socket_reach(const World& world, std::uint32_t socket, std::uint32_t agent) {
    const AgentView& view = world.agents[agent];
    return length(seat_origin(shape_of_socket(*world.sockets[socket].in),
                              view.in->control_point)) +
           view.radius;
}

std::uint32_t counted_socket(const World& world, std::span<const DockView> docks,
                             std::span<const DockMemory> memory, std::uint32_t agent) {
    const AgentView& view = world.agents[agent];
    if (view.in->state == FlightState::Excluded) {
        const Id socket = view.in->docking.socket;
        return socket != no_id ? find_socket(world.sockets, socket) : npos;
    }
    if (view.dock == npos) {
        return npos;
    }
    const DockMemory& mine = memory[view.dock];
    return in_corridor(mine) || (mine.front && mine.cleared) ? docks[view.dock].socket : npos;
}

void resolve_sockets(const Snapshot& snapshot, std::span<const std::uint32_t> order,
                     std::span<const AgentView> agents, std::span<const ContactView> contacts,
                     std::span<SocketView> out) {
    for (std::size_t k = 0; k < order.size(); ++k) {
        SocketView view;
        view.in = &snapshot.sockets[order[k]];
        view.owner = find_contact(contacts, view.in->owner);
        out[k] = view;
    }
    for (std::uint32_t k = 0; k < agents.size(); ++k) {
        const Agent& agent = *agents[k].in;
        if (agent.state != FlightState::Excluded || agent.docking.socket == no_id) {
            continue;
        }
        const std::uint32_t socket = find_socket(out, agent.docking.socket);
        if (socket != npos) {
            out[socket].locked = k;
        }
    }
}

std::uint32_t resolve_docks(const World& world, const Memory& previous,
                            std::span<AgentView> agents, std::span<ContactView> contacts,
                            std::span<DockView> docks, std::span<DockMemory> memory) {
    std::uint32_t count = 0;
    for (std::uint32_t k = 0; k < agents.size(); ++k) {
        agents[k].dock = npos;
        if (agents[k].in->docking.command != DockingCommand::Approach &&
            find_dock_memory(previous, agents[k].in->id) != npos) {
            begin_leg(world.memory[k]);
        }
        DockView dock;
        DockMemory mine;
        bool had = false;
        if (count < docks.size() && find_dock(world, previous, k, dock, mine, had)) {
            docks[count] = dock;
            memory[count] = mine;
            agents[k].dock = count;
            ++count;
        }
    }
    measure_owners(world, contacts, docks.first(count), memory.first(count));

    for (std::uint32_t i = 0; i < count; ++i) {
        DockView& dock = docks[i];
        DockMemory& mine = memory[i];
        dock.reason = why_not(world, dock, mine);
        dock.wanted = dock.reason == Reason::None;
        dock.approach_speed = mine.approach_speed;
        if (dock.reason == Reason::SocketTaken && world.sockets[dock.socket].locked != npos) {
            dock.blocker = BodyRef{Entity::Agent, world.sockets[dock.socket].locked};
        }
        if (in_corridor(mine)) {
            const std::uint32_t before = find_dock_memory(previous, mine.agent);
            const bool had = before != npos && in_corridor(previous.docks[before]);
            corridor_stage(world, dock, mine, had);
            if (had) {
                learn_bias(world, dock, mine);
            }
        }
    }
    return count;
}

namespace {

// m, waiting_radius of dock.h: where agent `agent` is out of the way of everybody who comes and
// goes at owner `contact`, which counts as `full` large.
double radius_to_wait_at(const World& world, std::uint32_t contact, std::uint32_t agent,
                         double full) {
    const double gap = gap_to(world, contact);
    double end = 0;
    double largest = world.agents[agent].radius;
    const auto way_out = [&](std::uint32_t socket, std::uint32_t k) {
        const AgentView& other = world.agents[k];
        const Socket& seat = *world.sockets[socket].in;
        const SocketShape shape = shape_of_socket(seat);
        const Vec3 s = seat_origin(shape, other.in->control_point);
        double depth = 2.0 * depth_at_distance(shape, s, full + other.radius + gap);
        raise(depth, staging_depth_at(world, seat, shape, s, full, other.radius));
        raise(end, length(s + shape.axis * depth));
        raise(largest, other.radius);
    };
    for (std::uint32_t s = 0; s < world.sockets.size(); ++s) {
        if (world.sockets[s].owner == contact) {
            way_out(s, agent);
        }
    }
    for (std::uint32_t k = 0; k < world.agents.size(); ++k) {
        const Id named = world.agents[k].in->docking.socket;
        const std::uint32_t s = named != no_id ? find_socket(world.sockets, named) : npos;
        if (k != agent && s != npos && world.sockets[s].owner == contact) {
            way_out(s, k);
        }
    }
    return end + world.agents[agent].radius + largest + world.config->safety.min_surface_gap +
           2.0 * world.config->safety.tracking_tolerance + world.config->docking.waiting_distance;
}

}  // namespace

void measure_owners(const World& world, std::span<ContactView> contacts,
                    std::span<DockView> docks, std::span<DockMemory> memory) {
    const DockingPolicy& policy = world.config->docking;
    for (ContactView& contact : contacts) {
        contact.plain_radius = contact.radius;
        contact.plain_spheres = contact.sphere_count;
    }
    for (std::uint32_t i = 0; i < docks.size(); ++i) {
        DockView& dock = docks[i];
        DockMemory& mine = memory[i];
        const AgentView& me = world.agents[dock.agent];
        const double gap = gap_to(world, dock.contact);
        dock.uncertainty = mine.uncertainty;
        double full = in_corridor(mine) ? mine.full_radius : 0.0;
        if (dock.contact != npos) {
            dock.seen_radius = size_without(world, docks, memory, dock.contact, dock.agent);
            raise(full, dock.seen_radius);
            // One that has just been let go needs its way out and no more of it than it was
            // granted; and nobody is let in while that would move the S of one in a corridor.
            if (!in_corridor(mine) ||
                (!(mine.full_radius > 0) && me.in->docking.command == DockingCommand::Approach)) {
                raise(full, reach_elsewhere(world, dock.contact, mine.socket, dock.agent));
            }
        } else {
            dock.seen_radius = full;
        }
        dock.full_radius = mine.full_radius = full;
        dock.keep_out = full + me.radius + gap;
        dock.staging_depth =
                dock.socket != npos
                        ? staging_depth_at(world, *world.sockets[dock.socket].in, dock.shape,
                                           dock.seat, full, me.radius)
                        : depth_at_distance(dock.shape, dock.seat,
                                            full + me.radius + policy.staging_gap);

        dock.waiting_radius = dock.contact != npos
                                      ? radius_to_wait_at(world, dock.contact, dock.agent, full)
                                      : 2.0 * me.radius +
                                                world.config->safety.min_surface_gap +
                                                2.0 * world.config->safety.tracking_tolerance +
                                                policy.waiting_distance;
    }
    for (std::uint32_t c = 0; c < contacts.size(); ++c) {
        contacts[c].grown_radius = size_without(world, docks, memory, c, npos);
    }
    for (ContactView& contact : contacts) {
        set_size(contact, contact.grown_radius);
    }
}

double size_of_others(const World& world, std::uint32_t contact, std::uint32_t agent) {
    return size_without(world, world.docks, world.dock_memory, contact, agent);
}

bool locked_dock(const World& world, std::uint32_t agent, DockView& dock, Planning& planning) {
    const AgentView& me = world.agents[agent];
    dock.agent = agent;
    dock.socket = find_socket(world.sockets, me.in->docking.socket);
    dock.contact = dock.socket != npos ? world.sockets[dock.socket].owner : npos;
    if (!track_is_fresh(world, dock.contact)) {
        return false;
    }
    dock.shape = shape_of_socket(*world.sockets[dock.socket].in);
    dock.seat = seat_origin(dock.shape, me.in->control_point);
    dock.owner = owner_state(world.contacts[dock.contact]);
    dock.full_radius = size_of_others(world, dock.contact, agent);
    dock.keep_out = dock.full_radius + me.radius + gap_to(world, dock.contact);
    const double age = world.snapshot != nullptr ? world.snapshot->clock.snapshot_age : 0.0;
    planning = planning_limits(*me.in, AgentMemory{}, *world.config, world.dt, age, {});
    return !(dot(dock.seat, dock.shape.axis) < 0);
}

void look_at_owner(std::span<ContactView> contacts, const DockView& dock) {
    if (dock.contact != npos) {
        set_size(contacts[dock.contact], dock.seen_radius);
    }
}

void look_away_from_owner(std::span<ContactView> contacts, const DockView& dock) {
    if (dock.contact != npos) {
        set_size(contacts[dock.contact], contacts[dock.contact].grown_radius);
    }
}

void grant_corridors(const World& world) {
    const DockingPolicy& policy = world.config->docking;
    const std::uint32_t count = static_cast<std::uint32_t>(world.docks.size());
    const auto holder = [&](std::uint32_t i, auto&& holds) {
        for (std::uint32_t j = 0; j < count; ++j) {  // ascending id
            if (j != i && share_a_corridor(world.dock_memory[i], world.dock_memory[j]) &&
                holds(j)) {
                return j;
            }
        }
        return npos;
    };
    const auto is_inside = [&](std::uint32_t j) { return in_corridor(world.dock_memory[j]); };
    const auto has_turn = [&](std::uint32_t j) { return world.dock_memory[j].front; };

    // 1. Who has the turn no longer.
    for (std::uint32_t i = 0; i < count; ++i) {
        const DockView& dock = world.docks[i];
        DockMemory& mine = world.dock_memory[i];
        const AgentView& me = world.agents[dock.agent];
        if (in_corridor(mine) || !me.guided || !may_queue(dock.reason) ||
            holder(i, is_inside) != npos) {
            mine.front = false;
        }
        if (!mine.front) {
            mine.cleared = false;
            mine.stage = in_corridor(mine) ? mine.stage : DockStage::Transit;
            continue;
        }
        if (mine.turn_best > 0) {
            const double left = length(me.position - staging_place(dock));
            if (left < mine.turn_best - world.config->progress.progress_epsilon) {
                mine.turn_best = left;
                mine.turn_tick = world.tick;
            }
        }
        const double idle = dock_seconds(world, mine.turn_tick);
        if (!(idle > policy.turn_time)) {
            continue;
        }
        bool others = false;
        for (std::uint32_t j = 0; j < count; ++j) {
            others = others ||
                     (j != i && world.dock_memory[j].owner == mine.owner &&
                      (is_inside(j) || (world.agents[world.docks[j].agent].guided &&
                                        may_queue(world.docks[j].reason))));
        }
        const bool arrived = mine.stage == DockStage::Staged;
        if (others || (!arrived && idle > turns_alone * policy.turn_time)) {
            const Reason last = world.memory[dock.agent].reason;
            step_back(world, mine,
                      last == Reason::OwnerCrowded || (arrived && kept_it_out(last))
                              ? last
                              : Reason::Stalled);
        }
    }

    // 2. Who gets it: of those who share a corridor nobody is in or has the turn for, the first.
    const auto is_eligible = [&](std::uint32_t j) {
        const DockMemory& mine = world.dock_memory[j];
        return !in_corridor(mine) && !mine.front && !still_rests(world, mine) &&
               world.agents[world.docks[j].agent].guided && may_queue(world.docks[j].reason);
    };
    for (std::uint32_t i = 0; i < count; ++i) {
        DockMemory& mine = world.dock_memory[i];
        if (!is_eligible(i) || holder(i, is_inside) != npos || holder(i, has_turn) != npos ||
            holder(i, [&](std::uint32_t j) {
                return is_eligible(j) && goes_before(world, j, i);
            }) != npos) {
            continue;
        }
        mine.front = true;
        mine.cleared = false;
        mine.stepped_back = Reason::None;
        mine.front_since = mine.turn_tick = world.tick;
        mine.approach_speed = 0;
        mine.turn_best = length(world.agents[world.docks[i].agent].position -
                                staging_place(world.docks[i]));
    }
    // 3. Could it come in at all? Asked in good time, because room is made for it from then on, and
    // nobody is moved for one that could not. It says so where it is; the turn is free again.
    for (std::uint32_t i = 0; i < count; ++i) {
        DockView& dock = world.docks[i];
        DockMemory& mine = world.dock_memory[i];
        const AgentView& me = world.agents[dock.agent];
        if (mine.front && dock.wanted && !(mine.approach_speed > 0) &&
            length(me.position - dock.owner.position) <
                    dock.waiting_radius + room_lead * me.planning.speed_cap &&
            !entry_test(world, dock, mine)) {
            step_back(world, mine, Reason::NoWayOut);
        }
    }
    // And who does not. Whoever was first has the turn now, so somebody holds the corridor.
    for (std::uint32_t i = 0; i < count; ++i) {
        DockView& dock = world.docks[i];
        DockMemory& mine = world.dock_memory[i];
        if (in_corridor(mine) || mine.front || !world.agents[dock.agent].guided ||
            !may_queue(dock.reason)) {
            continue;
        }
        dock.wanted = false;
        if (still_rests(world, mine)) {
            dock.reason = mine.stepped_back;
            continue;
        }
        mine.stepped_back = Reason::None;
        std::uint32_t who = holder(i, is_inside);
        who = who != npos ? who : holder(i, has_turn);
        if (who != npos && dock.reason == Reason::None) {
            dock.reason = world.dock_memory[who].socket == mine.socket ? Reason::SocketTaken
                                                                       : Reason::CorridorTaken;
            dock.blocker = BodyRef{Entity::Agent, world.docks[who].agent};
        }
    }
}

void dock_targets(const World& world, std::span<AgentView> agents) {
    const Config& config = *world.config;
    for (std::uint32_t i = 0; i < world.docks.size(); ++i) {
        const DockView& dock = world.docks[i];
        DockMemory& mine = world.dock_memory[i];
        AgentView& me = agents[dock.agent];
        const bool inside = in_corridor(mine);
        me.arm = {};
        me.point = me.position;
        me.point_velocity = me.velocity;
        me.group = npos;
        me.target = Target{};  // MissingTarget
        if (!inside && dock.reason == Reason::SocketMissing) {
            continue;
        }

        const RigidState& owner = dock.owner;
        Vec3 w = owner.angular_velocity;
        Vec3 r{};
        double station = 0;
        if (is_waiting(dock, mine)) {
            const Vec3 from = me.position - owner.position;
            const double distance = length(from);
            if (mine.waiting_direction == Vec3{}) {
                mine.waiting_direction = distance > centre_distance
                                                 ? from * (1.0 / distance)
                                                 : rotate(owner.orientation, dock.shape.axis);
            }
            double largest = me.radius;
            int rank = 0;
            for (std::uint32_t j = 0; j < world.docks.size(); ++j) {
                if (j != i && world.dock_memory[j].owner == mine.owner &&
                    agents[world.docks[j].agent].guided &&
                    is_waiting(world.docks[j], world.dock_memory[j])) {
                    raise(largest, agents[world.docks[j].agent].radius);
                    rank += goes_before(world, j, i) ? 1 : 0;
                }
            }
            const double berth = 2.0 * largest + config.safety.min_surface_gap +
                                 2.0 * config.safety.tracking_tolerance +
                                 config.selection.comfort_margin;
            station = dock.waiting_radius + rank * berth;
            r = mine.waiting_direction * station;
            w = {};
        } else {
            mine.waiting_direction = {};
            const Vec3 seat =
                    dock.seat + dock.shape.axis * (inside ? dock.shoe.depth : dock.staging_depth);
            station = length(seat);
            r = rotate(owner.orientation, seat);
        }
        if (!inside && std::fabs(mine.station - station) > same_station) {
            mine.station = station;
            begin_leg(world.memory[dock.agent]);
        }

        me.target.status = Status::Valid;
        me.target.has_goal = true;
        me.target.position = owner.position + r;
        me.target.velocity = owner.velocity + cross(w, r);
        me.target.acceleration = cross(w, cross(w, r));
        me.target.rest_velocity = owner.velocity;
        me.target.anchor_kind = Entity::Contact;
        me.target.anchor = mine.owner;
    }

    // Told to leave, out already, and nowhere else to go: it stays beside the owner, out of the way
    // of those who come and go there.
    for (std::uint32_t k = 0; k < agents.size(); ++k) {
        AgentView& me = agents[k];
        if (me.dock != npos || !me.guided || me.in->group != no_id || me.in->has_destination ||
            me.in->docking.command != DockingCommand::Withdraw ||
            me.in->docking.socket == no_id) {
            continue;
        }
        const std::uint32_t socket = find_socket(world.sockets, me.in->docking.socket);
        if (socket != npos && world.sockets[socket].owner != npos) {
            me.beside = world.sockets[socket].owner;
            const RigidState owner = owner_state(world.contacts[me.beside]);
            const Vec3 from = me.position - owner.position;
            const double distance = length(from);
            const double station = radius_to_wait_at(world, me.beside, k,
                                                     size_of_others(world, me.beside, k));
            const Vec3 out = distance > centre_distance
                                     ? from * (1.0 / distance)
                                     : rotate(owner.orientation, world.sockets[socket].in->axis);
            me.arm = {};
            me.point = me.position;
            me.point_velocity = me.velocity;
            me.target.has_goal = true;
            me.target.position =
                    owner.position + out * (distance > station ? distance : station);
            me.target.velocity = owner.velocity;
            me.target.rest_velocity = owner.velocity;
            me.target.anchor_kind = Entity::Contact;
            me.target.anchor = world.contacts[me.beside].in->id;
        }
    }
}

void ask_for_room(const World& world, std::span<ContactView> contacts) {
    for (std::uint32_t i = 0; i < world.docks.size(); ++i) {
        DockView& dock = world.docks[i];
        DockMemory& mine = world.dock_memory[i];
        const AgentView& me = world.agents[dock.agent];
        // It has stepped back because of somebody, and says who as long as it says why.
        const bool gave_up = !mine.front && dock.reason == Reason::OwnerCrowded;
        const bool enters = mine.front && dock.wanted && mine.approach_speed > 0;
        if (in_corridor(mine) ||
            (!gave_up && !(length(me.position - dock.owner.position) < dock.waiting_radius))) {
            continue;
        }
        if (enters || gave_up) {
            // Who is in the way is said from the moment it is near, and not only once it stands
            // on its station: somebody in front of that may be why it does not get there.
            dock.blocker = who_stands_in(world, dock);
        }
        if (!enters || mine.cleared) {
            if (gave_up && dock.blocker.kind == Entity::None) {
                const std::uint32_t near = who_is_too_near(
                        world, dock.contact, socket_reach(world, dock.socket, dock.agent),
                        dock.agent);
                dock.blocker = near != npos ? BodyRef{Entity::Agent, near} : BodyRef{};
            }
            continue;
        }

        const double size = socket_reach(world, dock.socket, dock.agent);
        std::uint32_t who = npos;
        for (std::uint32_t j = 0; j < world.docks.size() && who == npos; ++j) {
            if (j != i && world.docks[j].contact == dock.contact &&
                in_corridor(world.dock_memory[j]) && world.docks[j].full_radius < size) {
                who = world.docks[j].agent;
            }
        }
        if (who == npos) {
            who = who_is_too_near(world, dock.contact, size, dock.agent);
        }
        if (who != npos) {
            dock.blocker = BodyRef{Entity::Agent, who};
            continue;
        }

        mine.cleared = true;
        raise(contacts[dock.contact].grown_radius, size);
        for (std::uint32_t j = 0; j < world.docks.size(); ++j) {
            if (j != i && world.docks[j].contact == dock.contact) {
                raise(world.docks[j].seen_radius, size);
            }
        }
        look_away_from_owner(contacts, dock);
    }
}

void finish_docks(const World& world) {
    // Between two ticks this far apart nobody has seen where the shoe was, and the last order may
    // have begun to take it out.
    const bool gap = world.elapsed_ticks > 1 + world.config->safety.order_grace_ticks;
    for (std::uint32_t i = 0; i < world.docks.size(); ++i) {
        const DockView& dock = world.docks[i];
        DockMemory& mine = world.dock_memory[i];
        mine.owner_position = dock.owner.position;
        mine.owner_velocity = dock.owner.velocity;
        mine.owner_orientation = dock.owner.orientation;
        mine.owner_angular_velocity = dock.owner.angular_velocity;

        CaptureTolerance within = dock.capture;
        within.position *= ready_position_share;
        within.speed *= ready_share;
        within.angle *= ready_share;
        within.rate *= ready_share;
        const bool capturing = mine.stage == DockStage::Inside && dock.wanted &&
                               in_tolerance(dock.shoe, within);
        if (capturing && (!mine.capturing || gap)) {
            mine.capture_since = world.tick;
        }
        mine.capturing = capturing;
        // The first tick is on the edge of the tolerances, where what is measured may be inside and
        // what is true not yet: the time runs from the second one.
        const double hold = dock.capture.hold_time;
        mine.ready = capturing && (!(hold > 0) || dock_seconds(world, mine.capture_since) >=
                                                         hold + world.dt - hold_time_rounding);
    }
}

void dock_order(const World& world, const DockView& seen, const DockMemory& memory,
                Guidance& order) {
    DockView dock = seen;
    if (!in_corridor(memory) && memory.front && dock.reason == Reason::None &&
        dock.blocker.kind != Entity::None) {
        dock.reason = Reason::OwnerCrowded;  // on its way, and somebody is in it
    }
    if (dock.reason == Reason::CorridorSwept && !in_corridor(memory)) {
        const DockingPolicy& policy = world.config->docking;
        dock.blocker = who_comes_through(world, dock, policy.turn_time + policy.latch_time);
    }
    const bool inside = in_corridor(memory);
    const bool lost = dock.reason == Reason::SocketMissing;
    order.socket = memory.socket;
    if (inside || !lost) {
        const Vec3 w = dock.owner.angular_velocity;
        const double lead =
                static_cast<double>(world.agents[dock.agent].planning.latency_ticks) * world.dt;
        order.has_orientation = true;
        order.angular_velocity = w;
        order.orientation = turned(dock.orientation, w, lead);
    }
    if (!inside) {
        order.control_point = {};
    }

    const bool calm = order.status == Status::Valid || order.status == Status::Waiting;
    if (!inside && calm) {
        order.phase = memory.stage == DockStage::Staged ? Phase::Align : Phase::Staging;
    }
    if (dock.reason != Reason::None && (calm || (lost && order.status == Status::MissingTarget))) {
        order.reason = dock.reason;
        order.status = lost ? Status::MissingTarget
                       : dock.reason == Reason::Aligning || dock.reason == Reason::Withdrawing
                               ? Status::Valid
                               : Status::Waiting;
        const bool names = dock.reason == Reason::SocketTaken ||
                           dock.reason == Reason::CorridorTaken ||
                           dock.reason == Reason::CorridorSwept ||
                           dock.reason == Reason::OwnerCrowded;
        if (names && dock.blocker.kind != Entity::None) {
            const Named who = name_of(world, dock.blocker);
            order.limiting_kind = who.kind;
            order.limiting_id = who.id;
        }
    } else if (inside && calm) {
        order.status = Status::Valid;
        order.reason = Reason::None;
        if (dock.held_up.kind != Entity::None) {
            const Named who = name_of(world, dock.held_up);
            order.status = Status::Waiting;
            order.reason = Reason::OwnerCrowded;
            order.limiting_kind = who.kind;
            order.limiting_id = who.id;
        }
    } else if (!inside && dock.reason == Reason::OwnerCrowded && order.status == Status::Blocked &&
               dock.blocker.kind != Entity::None) {
        // It still needs help, and this is with what.
        const Named who = name_of(world, dock.blocker);
        order.reason = dock.reason;
        order.limiting_kind = who.kind;
        order.limiting_id = who.id;
    }
}

void start_over(const World& world, const Agent& agent, DockMemory& memory) {
    // One that fled (select_dock) has nothing to rest from: the way in is looked at again anyway.
    const Reason why = memory.stepped_back == Reason::CorridorSwept ? Reason::None
                                                                    : memory.stepped_back;
    memory = DockMemory{};
    memory.agent = agent.id;
    memory.socket = agent.docking.socket;
    memory.stepped_back = why;
    memory.waiting_since = world.tick;
    memory.front_since = world.tick;
}

std::uint32_t keep_docks(const World& world, std::span<DockMemory> memory) {
    std::uint32_t kept = 0;
    for (std::uint32_t i = 0; i < world.docks.size(); ++i) {
        const DockView& dock = world.docks[i];
        const AgentView& me = world.agents[dock.agent];
        DockMemory mine = memory[i];
        bool out = false;
        if (in_corridor(mine) && me.guided) {
            // The plain plan, outside from beginning to end. A margin is infinite only then, and a
            // `keep` whose retreat has just run out has none of its own.
            out = mine.stage == DockStage::Leaving && mine.retreat_time == 0 &&
                  dock.retreat_margin == infinity;
        } else if (in_corridor(mine)) {
            const Vec3 d = me.position - dock.owner.position;
            const Vec3 u = me.velocity - dock.owner.velocity;
            const double along = dot(d, u);
            const double speed2 = length_squared(u);
            const Vec3 nearest = along < 0 && speed2 > 0 ? d - u * (along / speed2) : d;
            out = length(d) >= dock.keep_out && length(nearest) >= dock.keep_out;
        }
        if (out) {
            if (me.in->docking.command != DockingCommand::Approach) {
                continue;
            }
            start_over(world, *me.in, mine);
        }
        memory[kept] = mine;
        ++kept;
    }
    return kept;
}

}  // namespace flightweave::detail
