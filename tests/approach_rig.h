// Test support for the approach module: a harbour. One owner that moves and turns, its sockets,
// and agents that want in, on top of the hand-built World of test_selection_scene.h. What the dock
// module does round select_dock() is done here in its plainest form (nobody waits), so that the
// approach can be flown and judged alone.
//
// The flight is not the core's idea of it: the body follows reference() of the orders as a pilot
// does, late if it has latency, pushed by what nobody ordered; and what is asked is where it is.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

#include "approach.h"
#include "flightweave/pilot.h"
#include "orders.h"
#include "planning_limits.h"
#include "retreat_truth.h"
#include "socket.h"
#include "test_selection_scene.h"

namespace approach_rig {

using namespace flightweave;
using namespace flightweave::detail;
using retreat_truth::Random;
using retreat_truth::rotation;
using retreat_truth::unit;

// What the pilot of one agent has: the order it flies, since when, and those still on their way.
struct Pilot {
    Guidance order{};
    double since = 0;  // s, since the order took effect
    std::deque<Guidance> coming;
    Vec3 owed{};       // m/s, of the change of velocity it was asked for and could not give yet
    Vec3 push{};       // m/s^2, that nobody ordered
    double share = 0;  // and this share more of whatever it does beyond `even`, the same way
    double even = 0;   // m/s^2
    double late = 0;   // s, by which the end of the coast of order `late_tick` slips
    Tick late_tick = 0;
};

struct Harbour : selection_test::Scene {
    std::vector<Socket> socket_inputs;
    std::vector<SocketView> sockets;
    std::vector<DockView> docks;
    std::vector<DockMemory> dock_memory;  // one per dock, in the order of `docks`
    std::vector<Pilot> pilots;            // one per agent
    std::vector<Quat> tilts;              // attitude error of each agent, body axes

    static constexpr Id owner_id = 100;

    // What step() plans with: boxes, authority and a brake that is not the thrust included.
    Planning planning_of(const Agent& a) const {
        return planning_limits(a, AgentMemory{}, config, dt, 0, {});
    }

    Contact& owner() { return contact_inputs[0]; }
    const Contact& owner() const { return contact_inputs[0]; }

    void add_owner(double radius, Vec3 velocity, Vec3 spin) {
        add_contact(owner_id, ContactKind::Traffic, {}, velocity, radius);
        contact_inputs.back().angular_velocity = spin;
    }

    // At `position` with its axis along `axis` (owner axes); a docked agent looks inward along
    // its own z axis.
    Socket& add_socket(Id id, Vec3 position, Vec3 axis) {
        Socket s;
        s.id = id;
        s.owner = owner_id;
        s.position = position;
        s.axis = axis;
        const Vec3 about = cross(Vec3{0, 0, 1}, -axis);
        const double sine = length(about);
        const double angle = std::atan2(sine, -axis.z);
        const Quat straight = axis.z < 0 ? Quat{} : rotation({3.14159265358979323846, 0, 0});
        s.orientation = sine > 1e-9 ? rotation(about * (angle / sine)) : straight;
        socket_inputs.push_back(s);
        return socket_inputs.back();
    }

    // An agent committed to `socket`, on station in front of it, that has the turn.
    std::uint32_t add_docker(Id id, Id socket, double max_acceleration = 2.0) {
        const std::uint32_t k = add_agent(id, {}, {}, {}, max_acceleration);
        Agent& a = agent_inputs[k];
        a.has_destination = false;
        a.control_point = {0, 0, 1.67};
        a.ability.turn_rate = 0.3;
        a.ability.turn_acceleration = 0.5;
        a.docking = {socket, DockingCommand::Approach};
        DockMemory m;
        m.agent = id;
        m.socket = socket;
        m.owner = owner_id;
        m.front = m.cleared = true;
        dock_memory.push_back(m);
        const DockView dock = view_of(k, dock_memory.back());
        put_at_depth(k, dock.staging_depth);
        memory[k].has_plan = true;
        memory[k].order = OrderKind::Velocity;
        memory[k].rest_velocity = owner().velocity;
        memory[k].fallback_brake = planning_of(a).contingency_brake;
        memory[k].brake_tick = tick + 3;
        return k;
    }

    const Socket& socket(Id id) const {
        return *std::find_if(socket_inputs.begin(), socket_inputs.end(),
                             [&](const Socket& s) { return s.id == id; });
    }

    RigidState owner_now() const {
        return {owner().position, owner().velocity, owner().orientation,
                owner().angular_velocity};
    }

    // On the axis of its socket with the shoe at `depth`, riding along, closing at `closing`.
    void put_at_depth(std::uint32_t k, double depth, double closing = 0, Vec3 aside = {}) {
        Agent& a = agent_inputs[k];
        const Socket& s = socket(a.docking.socket);
        const RigidState o = owner_now();
        const Vec3 seat = s.position - rotate(s.orientation, a.control_point);
        const Vec3 r = rotate(o.orientation, seat + s.axis * depth + aside);
        a.position = o.position + r;
        a.velocity = o.velocity + cross(o.angular_velocity, r) -
                     rotate(o.orientation, s.axis) * closing;
        turn_with_owner(k);
    }

    void turn_with_owner(std::uint32_t k) {
        Agent& a = agent_inputs[k];
        a.orientation = owner().orientation * socket(a.docking.socket).orientation *
                        (k < tilts.size() ? tilts[k] : Quat{});
        a.angular_velocity = owner().angular_velocity;
    }

    // Everything dock.h puts into the view of a dock that this module reads.
    DockView view_of(std::uint32_t k, const DockMemory& m) const {
        const Agent& a = agent_inputs[k];
        const Socket& s = socket(m.socket);
        const bool inside = m.stage == DockStage::Inside || m.stage == DockStage::Leaving;
        DockView d;
        d.agent = k;
        d.contact = 0;
        for (std::uint32_t j = 0; j < socket_inputs.size(); ++j) {
            d.socket = socket_inputs[j].id == m.socket ? j : d.socket;
        }
        d.owner = owner_now();
        d.shape = shape_of_socket(s);
        d.capture = s.capture;
        d.seat = seat_origin(d.shape, a.control_point);
        d.full_radius = owner().proxy.radius;
        for (const Socket& other : socket_inputs) {
            if (other.id != m.socket) {
                d.full_radius = std::max(
                        d.full_radius,
                        length(seat_origin(shape_of_socket(other), a.control_point)) +
                                a.proxy.radius);
            }
        }
        const Safety& safety = config.safety;
        d.seen_radius = d.full_radius;
        d.keep_out = d.full_radius + a.proxy.radius + safety.min_surface_gap +
                     safety.tracking_tolerance + owner().margin;
        d.staging_depth = depth_at_distance(
                d.shape, d.seat, d.full_radius + a.proxy.radius + config.docking.staging_gap);
        d.uncertainty = s.motion_uncertainty +
                        config.docking.pilot_uncertainty * planning_of(a).contingency_brake;
        d.approach_speed = m.approach_speed;
        d.orientation = d.owner.orientation * s.orientation;
        d.wanted = inside || a.docking.command == DockingCommand::Approach;
        AgentView view;
        view.in = &a;
        view.position = a.position;
        view.velocity = a.velocity;
        d.shoe = shoe_state(view, d.owner, d.shape);
        return d;
    }

    // The World at this tick, from what the agents and the owner are doing.
    void look() {
        resolve(false);
        docks.clear();
        sockets.clear();
        for (const Socket& s : socket_inputs) {
            sockets.push_back({&s, 0, npos});
        }
        pilots.resize(agent_inputs.size());
        std::uint32_t d = 0;
        for (std::uint32_t k = 0; k < agents.size(); ++k) {
            const Agent& a = agent_inputs[k];
            agents[k].dock = npos;
            agents[k].planning = planning_of(a);
            if (d >= dock_memory.size() || dock_memory[d].agent != a.id) {
                continue;
            }
            docks.push_back(view_of(k, dock_memory[d]));
            const DockView& dock = docks.back();
            AgentView& view = agents[k];
            view.dock = d;
            const Vec3 r = rotate(dock.owner.orientation,
                                  dock.seat + dock.shape.axis * dock.staging_depth);
            view.target.position = dock.owner.position + r;
            view.target.velocity =
                    dock.owner.velocity + cross(dock.owner.angular_velocity, r);
            view.target.rest_velocity = dock.owner.velocity;
            view.rest_velocity =
                    memory[k].has_plan ? memory[k].rest_velocity : dock.owner.velocity;
            // What nobody ordered, learnt as dock.h says; the owner keeps its velocity here.
            DockMemory& m = dock_memory[d];
            if (memory[k].has_plan && memory[k].order == OrderKind::Approach &&
                tick == memory[k].plan_tick + 1) {
                const Vec3 seen = (a.velocity - memory[k].planned_velocity) * (1 / dt);
                m.bias = m.bias + (seen - m.bias) * 0.1;
                const double size = length(m.bias);
                m.bias = size > dock.uncertainty ? m.bias * (dock.uncertainty / size) : m.bias;
            }
            ++d;
        }
        world.sockets = sockets;
        world.docks = docks;
        world.dock_memory = dock_memory;
        for (std::uint32_t k = 0; k < agents.size(); ++k) {
            const bool approaching = agents[k].dock != npos && memory[k].has_plan &&
                                     memory[k].order == OrderKind::Approach;
            contingency[k] = approaching ? approach_remainder(world, docks[agents[k].dock],
                                                              dock_memory[agents[k].dock],
                                                              memory[k])
                                                   .path
                                         : remainder_path(agents[k], memory[k], tick, dt, config);
            intent[k] = approaching ? approach_intent(world, docks[agents[k].dock])
                                    : remainder_intent(agents[k], memory[k], tick, dt, config);
            contingency_bounds[k] = path_bounds(contingency[k]);
            intent_bounds[k] = path_bounds(intent[k]);
        }
    }

    struct Choice {
        bool taken = false;  // select_dock() decided
        Decision decision{};
        Guidance order{};
    };

    // select_dock() for dock `d`; if it decides, the order, and the plan into the memory.
    Choice decide(std::uint32_t d) {
        Choice c;
        const std::uint32_t k = docks[d].agent;
        c.taken = select_dock(world, d, memory[k], scratch, c.decision);
        if (c.taken) {
            c.order = make_order(world, k, Preference{}, c.decision, memory[k], false);
            approach_order(world, docks[d], dock_memory[d], c.decision, c.order);
            commit_plan(world, k, c.decision, c.order, memory[k]);
            approach_schedule(world, docks[d], memory[k]);
        }
        return c;
    }

    // Sends an order; it takes effect after the latency.
    void send(std::uint32_t k, const Guidance& order) { pilots[k].coming.push_back(order); }
    void send_nothing(std::uint32_t k) { pilots[k].coming.push_back(Guidance{}); }

    // Which order it flies during the coming period.
    void take_orders(std::uint32_t k) {
        Pilot& p = pilots[k];
        while (p.coming.size() > agents[k].planning.latency_ticks) {
            if (p.coming.front().kind != OrderKind::None) {
                p.order = p.coming.front();
                p.since = 0;
            }
            p.coming.pop_front();
        }
    }

    // The velocity the order of agent k asks for `s` seconds after it took effect, by a pilot that
    // goes on coasting for `late` seconds before it begins the retreat and then brakes from the
    // velocity it has: the second path of retreat.h.
    Reference asked(std::uint32_t k, double s) const {
        const Pilot& p = pilots[k];
        const Guidance& order = p.order;
        const double coasting = std::min(order.commit_time, dt);
        // A keep that has no coast left is in its retreat, late or not.
        if (!(p.late > 0) || order.issued_tick != p.late_tick ||
            order.valid_until_tick <= order.issued_tick || s <= coasting) {
            return reference(order, dt, s);
        }
        const double extra = std::min(s - coasting, p.late);
        Guidance later = order;
        later.velocity = order.velocity + order.coast_acceleration * extra;
        return reference(later, dt, s - extra);
    }

    // The order of agent k has brought it to rest beside the owner.
    // (A microsecond on: an order that ends just at the end of a period has ended then.)
    bool at_rest(std::uint32_t k) const { return asked(k, pilots[k].since + 1e-6).at_rest; }

    // m/s^2, what the body of agent k has along unit `way`: its brake against the motion, else its
    // thrust, an ellipsoid between the two; and no more than the box in its own axes.
    double strength(std::uint32_t k, Vec3 way) const {
        const Agent& a = agent_inputs[k];
        const Ability& has = a.ability;
        const Vec3 motion = a.velocity - owner().velocity;
        const double speed = length(motion);
        double most = has.max_acceleration;
        const double c = speed > 1e-9 ? dot(way, motion) / speed : 0.0;
        if (c < 0) {
            const double along = c / has.max_braking;
            const double across = (1 - std::min(c * c, 1.0)) / (most * most);
            most = 1 / std::sqrt(along * along + across);
        }
        if (has.has_axis_limits) {
            const Vec3 b = rotate(conjugate(a.orientation), way);
            const Vec3& up = has.axis_positive;
            const Vec3& down = has.axis_negative;
            const double part[] = {b.x, -b.x, b.y, -b.y, b.z, -b.z};
            const double face[] = {up.x, down.x, up.y, down.y, up.z, down.z};
            for (int j = 0; j < 6; ++j) {
                most = part[j] * most > face[j] ? face[j] / part[j] : most;
            }
        }
        return most * has.authority;
    }

    // `h` seconds of flight of agent k.
    void fly(std::uint32_t k, double h) {
        Agent& a = agent_inputs[k];
        Pilot& p = pilots[k];
        Vec3 change{};
        if (p.order.kind != OrderKind::None) {
            change = asked(k, p.since + h).velocity - asked(k, p.since).velocity + p.owed;
        }
        // It gives what it has, and the rest as soon as it can.
        const double size = length(change);
        p.owed = {};
        if (size > 0) {
            const double most = strength(k, change * (1 / size)) * h;
            if (size > most) {
                p.owed = change * (1 - most / size);
                change = change * (most / size);
            }
        }
        p.since += h;
        const double beyond = length(change) / h - p.even;
        const double more = length(p.push) > 0 && beyond > 0
                                    ? 1 + p.share * beyond / length(p.push)
                                    : 1.0;
        const Vec3 before = a.velocity;
        a.velocity = a.velocity + change + p.push * (more * h);
        a.position = a.position + (before + a.velocity) * (0.5 * h);
    }

    void fly_owner(double h) {
        for (Contact& c : contact_inputs) {
            c.position = c.position + c.velocity * h;
            c.orientation = unit(rotation(c.angular_velocity * h) * c.orientation);
        }
    }

    // m, how far agent k is inside the better of its two regions (retreat.h) with `keep_out`.
    double room(std::uint32_t k, double keep_out) const {
        const Agent& a = agent_inputs[k];
        const RigidState o = owner_now();
        const Socket& s = socket(a.docking.socket);
        const Vec3 y = rotate(conjugate(o.orientation),
                              a.position + rotate(a.orientation, a.control_point) - o.position) -
                       s.position;
        const double depth = dot(y, s.axis);
        const double side = length(y - s.axis * depth);
        return std::max(length(a.position - o.position) - keep_out,
                        std::min(depth + s.capture.position,
                                 s.funnel_radius + s.funnel_slope * std::max(depth, 0.0) - side));
    }

    // One period, in steps of 10 ms or less; the least room of agent `watched` on the way.
    double fly_tick(std::uint32_t watched, double keep_out) {
        const int steps = static_cast<int>(std::ceil(dt / 0.01 - 1e-9));
        double least = room(watched, keep_out);
        for (std::uint32_t k = 0; k < agents.size(); ++k) {
            take_orders(k);
        }
        for (int j = 0; j < steps; ++j) {
            fly_owner(dt / steps);
            for (std::uint32_t k = 0; k < agents.size(); ++k) {
                fly(k, dt / steps);
                if (agents[k].dock != npos) {
                    turn_with_owner(k);
                }
            }
            least = std::min(least, room(watched, keep_out));
        }
        ++tick;
        return least;
    }
};

// A docker that flies in, and perhaps out again, with its orders cut at random moments.
struct Flight {
    bool entered = false;
    bool arrived = false;     // shoe within 3 cm, for two seconds
    bool left = false;        // outside again after Withdraw
    int ticks_inside = 0;
    int uncertified = 0;      // ticks in the corridor whose plan was not
    int cuts = 0;
    double least = infinity;      // m, least room on the way in and out
    double least_cut = infinity;  // m, of the flights after a cut
    int not_outside = 0;          // cut flights that did not end outside
    std::array<int, candidate::count> chosen{};
};

// Which bodies the harbour has.
enum class Bodies {
    Even,    // as strong forward as when braking
    Uneven,  // up to six times as strong when braking, some with a box in body axes, or worn
};

struct Trial {
    std::uint64_t seed = 0;
    double cut_share = 0.05;       // of the ticks in the corridor
    double lost_share = 0;         // ticks on which step() is not called: a gap in the ticks
    double exaggerate = 1;         // the pushes, against what is declared
    bool prompt_only = false;      // the pilot is as quick as it says, never slower
    double undeclared_delay = 0;   // s, on top of response_time
    Bodies bodies = Bodies::Even;
};

inline Harbour random_harbour(Random& random, Bodies bodies = Bodies::Even) {
    Harbour h;
    const double radius = random.in(4, 15);
    const Vec3 spin = random.chance(0.15) ? Vec3{} : random.direction() * random.in(0, 0.22);
    h.dt = random.chance(0.7) ? 0.05 : random.in(0.02, 0.1);
    h.add_owner(radius, random.direction() * random.in(0, 10), spin);
    h.owner().orientation = rotation(random.direction() * random.in(0, 3));
    const Vec3 out = random.direction();
    const Vec3 lean = out + random.direction() * random.in(0, 0.5);
    Socket& s = h.add_socket(1, out * (radius * random.in(0.5, 1)), lean * (1 / length(lean)));
    s.funnel_radius = random.in(0.1, 0.3);
    s.funnel_slope = random.in(0.1, 0.4);
    s.capture.position = random.in(0.05, 1) * s.funnel_radius;
    s.capture.position = std::max(s.capture.position, 0.05);
    s.approach_speed = random.in(0.2, 1);
    const double strength = random.in(1, 4);
    const std::uint32_t k = h.add_docker(1, 1, strength);
    Agent& a = h.agent_inputs[k];
    a.proxy.radius = random.in(1, 4);
    a.control_point = random.direction() * random.in(0.2, 0.9) * a.proxy.radius;
    a.ability.command_latency =
            random.chance(0.4) ? 0.0 : h.dt * std::floor(random.in(1, 4.99));
    a.ability.response_time = random.chance(0.4) ? 0.0 : random.in(0, 0.3);
    h.tilts.push_back(rotation(random.direction() * random.in(0, 0.4) * s.capture.angle));
    if (bodies == Bodies::Uneven) {
        const bool weak = random.chance(0.1);
        a.ability.max_braking = strength * (weak ? random.in(0.5, 1) : random.in(1, 6));
        if (random.chance(0.3)) {
            const auto face = [&] { return strength * random.in(0.6, 1.5); };
            const double x = face();
            const double y = face();
            const double z = face();
            a.ability.has_axis_limits = true;
            a.ability.axis_positive = {x, y, z};
            a.ability.axis_negative = {y, z, x};
        }
        a.ability.authority = random.chance(0.3) ? random.in(0.6, 1) : 1.0;
    }
    h.memory[k].fallback_brake = h.planning_of(a).contingency_brake;
    h.memory[k].brake_tick = h.tick + 3;
    // On station, as well as one has to be.
    h.put_at_depth(k, h.view_of(k, h.dock_memory[0]).staging_depth, 0,
                   random.direction() * random.in(0, 0.2));
    h.agent_inputs[k].velocity = h.agent_inputs[k].velocity + random.direction() * 0.05;
    return h;
}

// Orders stop now: where does the pilot, left alone, take it? Looked at for as long as something is
// claimed: until it has come to rest, and the dwell after it.
inline void cut(const Harbour& from, double keep_out, Vec3 push, double late, Flight& flight) {
    Harbour h = from;
    h.pilots[0].push = push;
    h.pilots[0].late = late;
    h.pilots[0].late_tick = h.tick;  // the last one; what flies before it is known to the plan
    ++flight.cuts;
    double end = infinity;
    for (double t = h.dt; t <= end && t < 60; t += h.dt) {
        flight.least_cut = std::min(flight.least_cut, h.fly_tick(0, keep_out));
        h.send_nothing(0);  // what is on its way still arrives
        if (end == infinity && t > (h.agents[0].planning.latency_ticks + 0.5) * h.dt &&
            h.at_rest(0)) {
            end = t - h.dt + h.config.safety.traffic_dwell;  // within the last period
        }
    }
    flight.not_outside += length(h.agent_inputs[0].position - h.owner().position) < keep_out;
}

inline Flight fly_trial(const Trial& trial) {
    Random random(trial.seed);
    Harbour h = random_harbour(random, trial.bodies);
    Flight flight;
    const Vec3 way = random.direction();
    int still = 0;
    const int most = static_cast<int>(120 / h.dt);
    double keep_out = 0;
    for (int n = 0; n < most; ++n) {
        if (flight.entered && random.chance(trial.lost_share)) {
            h.send_nothing(0);
            flight.least = std::min(flight.least, h.fly_tick(0, keep_out));
            continue;
        }
        h.look();
        keep_out = h.docks[0].keep_out;
        // The pilot's share is that of what it does: of what the body has in every direction, and
        // of its brake while it brakes harder than that.
        const double share = h.config.docking.pilot_uncertainty;
        const double brake = h.agents[0].planning.contingency_brake;
        const Ability& ability = h.agent_inputs[0].ability;
        const double thrust = h.config.safety.contingency_brake_fraction *
                              ability.max_acceleration * ability.authority;
        h.pilots[0].even = std::min(brake, thrust);
        h.pilots[0].share = share * trial.exaggerate;
        const double allowed = (h.docks[0].uncertainty - share * (brake - h.pilots[0].even)) *
                               trial.exaggerate;
        const Harbour::Choice choice = h.decide(0);
        if (!choice.taken) {
            if (!flight.entered) {
                return flight;  // it is not let in: nothing to judge
            }
            break;
        }
        flight.entered = true;
        ++flight.ticks_inside;
        ++flight.chosen[choice.decision.chosen.index];
        flight.uncertified += !(h.docks[0].retreat_margin >= 0);
        h.pilots[0].push = way * allowed;
        h.send(0, choice.order);
        // Nothing is claimed for a plan that says itself that it is not certified.
        if (random.chance(trial.cut_share) && h.docks[0].retreat_margin >= 0) {
            const double response = h.agent_inputs[0].ability.response_time;
            const double late = trial.undeclared_delay +
                                (trial.prompt_only      ? 0.0
                                 : random.chance(0.5) ? response
                                                      : random.unit() * response);
            const Vec3 axis =
                    rotate(h.owner().orientation, h.socket_inputs[0].axis);
            const Vec3 across = cross(axis, random.direction());
            cut(h, keep_out, axis * -allowed, late, flight);
            cut(h, keep_out, across * (allowed / std::max(length(across), 1e-9)), late, flight);
            cut(h, keep_out, random.direction() * allowed, 0, flight);
        }
        flight.least = std::min(flight.least, h.fly_tick(0, keep_out));

        still = h.docks[0].shoe.distance < 0.03 ? still + 1 : 0;
        if (still * h.dt > 2 && !flight.arrived) {
            flight.arrived = true;
            h.dock_memory[0].stage = DockStage::Leaving;
        }
        if (h.dock_memory[0].stage == DockStage::Leaving &&
            h.dock_memory[0].retreat_time == 0 &&
            length(h.agent_inputs[0].position - h.owner().position) >= keep_out) {
            flight.left = true;
            break;
        }
    }
    return flight;
}

}  // namespace approach_rig
