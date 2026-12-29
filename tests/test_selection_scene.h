// Test support for the selection module: a hand-built World, and the few things the tests
// need from modules that selection only talks to (a preference, a committed plan).
//
// Nothing here fakes a library symbol. The tests in test_selection.cpp marked [integration]
// call the real path, sweep, limits, detour and hashing modules and skip themselves while
// those are still stubs (see dependencies_ready()).
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "candidates.h"
#include "detour.h"
#include "hashing.h"
#include "planning_limits.h"
#include "model.h"
#include "path.h"
#include "select.h"
#include "sides.h"
#include "sweep.h"

namespace selection_test {

using namespace flightweave;
using namespace flightweave::detail;

// True once the modules selection depends on do real work.
inline bool dependencies_ready() {
    const Path line = constant_velocity_path(Vec3{0, 0, 0}, Vec3{1, 0, 0}, 1.0, 0.0, 0.0);
    const Path other = constant_velocity_path(Vec3{10, 0, 0}, Vec3{0, 0, 0}, 1.0, 0.0, 0.0);
    if (!(std::fabs(state_at(line, 2.0).position.x - 2.0) < 1e-12)) {
        return false;  // path
    }
    const Clearance c = sweep(line, other, 0.0, 5.0, 0.5, 0.005);
    if (!(std::fabs(c.gap - 3.0) < 0.02) || !c.clear) {
        return false;  // sweep
    }
    Agent agent;
    agent.ability.max_speed = 10;
    agent.ability.max_acceleration = 2;
    agent.ability.max_braking = 2;
    Planning planning;
    planning.scale = 1;
    planning.acceleration = 1.8;
    const Config config;
    if (!(std::fabs(clamp_acceleration(agent, planning, config, Vec3{10, 0, 0}, Vec3{}).x - 1.8) <
          1e-9)) {
        return false;  // limits
    }
    if (!(std::fabs(limit_speed(Vec3{1, 0, 0}, Vec3{}, Vec3{}, 10.0, 0.05).x - 1.0) < 1e-12)) {
        return false;  // limits
    }
    if (!(length(tangent_direction(Vec3{10, 0, 0}, 1.0, Vec3{0, 0, 1})) > 0.5)) {
        return false;  // detour
    }
    if (!(length(hashed_unit_vector(1, 2, 3, channel::pair_side)) > 0.5)) {
        return false;  // hashing
    }
    return true;
}

// A world built by hand. Agents and contacts must be added in ascending id.
struct Scene {
    Config config{};
    double dt = 0.05;
    Tick tick = 1;
    std::uint64_t seed = 7;

    std::vector<Agent> agent_inputs;
    std::vector<Contact> contact_inputs;
    std::vector<Group> group_inputs;
    std::vector<AgentView> agents;
    std::vector<ContactView> contacts;
    std::vector<GroupView> groups;
    std::vector<AgentMemory> memory;
    std::vector<Path> contingency;
    std::vector<Path> intent;
    std::vector<std::uint8_t> decided;
    std::vector<Vec3> destinations;
    std::vector<ActiveBody> scratch;
    World world{};

    std::uint32_t add_agent(Id id, Vec3 position, Vec3 velocity, Vec3 destination,
                            double max_acceleration = 2.0) {
        Agent a;
        a.id = id;
        a.position = position;
        a.velocity = velocity;
        a.proxy.radius = 3.3;
        a.ability.max_speed = 14.0;
        a.ability.max_acceleration = max_acceleration;
        a.ability.max_braking = max_acceleration;
        a.has_destination = true;
        a.destination = destination;
        agent_inputs.push_back(a);
        destinations.push_back(destination);
        AgentMemory m;
        m.id = id;
        // A fixed, id-dependent lateral axis so that nothing here needs the hashing module.
        m.lateral_axis = (id % 2 == 0) ? Vec3{0, 0, 1} : Vec3{1, 0, 0};
        memory.push_back(m);
        return static_cast<std::uint32_t>(agent_inputs.size() - 1);
    }

    std::uint32_t add_contact(Id id, ContactKind kind, Vec3 position, Vec3 velocity,
                              double radius, double uncertainty = 0.0) {
        Contact c;
        c.id = id;
        c.kind = kind;
        c.position = position;
        c.velocity = velocity;
        c.proxy.radius = radius;
        c.velocity_uncertainty = uncertainty;
        contact_inputs.push_back(c);
        return static_cast<std::uint32_t>(contact_inputs.size() - 1);
    }

    // One group holding every agent added so far, with its frame moving at `velocity`.
    void group_all(Id id, Vec3 velocity) {
        Group g;
        g.id = id;
        g.frame.velocity = velocity;
        group_inputs.clear();
        group_inputs.push_back(g);
        for (Agent& a : agent_inputs) {
            a.group = id;
            a.has_destination = false;
        }
    }

    // Planning limits as planning_limits.h defines them, for full authority and no latency.
    Planning planning_of(const Agent& a) const {
        Planning p;
        p.scale = a.ability.authority;
        p.speed_cap = config.safety.speed_fraction * a.ability.max_speed * p.scale;
        p.acceleration = config.safety.acceleration_fraction * a.ability.max_acceleration * p.scale;
        p.contingency_brake =
                config.safety.contingency_brake_fraction * a.ability.max_braking * p.scale;
        p.arrival_brake = config.safety.arrival_brake_fraction * a.ability.max_braking * p.scale;
        p.latency_ticks = 0;
        p.response_delay = a.ability.response_time;
        return p;
    }

    // Rebuilds the views from the inputs and the memory. `with_paths` also builds every
    // body's remaining plan and intent (needs the real path module).
    void resolve(bool with_paths) {
        const std::size_t n = agent_inputs.size();
        agents.assign(n, AgentView{});
        contacts.assign(contact_inputs.size(), ContactView{});
        groups.assign(group_inputs.size(), GroupView{});
        contingency.assign(n, Path{});
        intent.assign(n, Path{});
        decided.assign(n, 0);
        scratch.assign(n + contact_inputs.size(), ActiveBody{});

        for (std::size_t g = 0; g < group_inputs.size(); ++g) {
            groups[g].in = &group_inputs[g];
            groups[g].target_status = Status::Valid;
            groups[g].velocity = group_inputs[g].frame.velocity;
        }
        for (std::size_t k = 0; k < n; ++k) {
            const Agent& a = agent_inputs[k];
            AgentView& v = agents[k];
            v.in = &a;
            v.guided = a.state == FlightState::Active && a.ability.authority > 0;
            v.body = a.state != FlightState::Excluded;
            v.position = a.position;
            v.velocity = a.velocity;
            v.point = a.position;
            v.point_velocity = a.velocity;
            v.radius = a.proxy.radius;
            v.planning = planning_of(a);
            v.target.status = Status::Valid;
            v.target.has_goal = true;
            v.target.position = destinations[k];
            if (a.group != no_id && !groups.empty()) {
                v.group = 0;
                v.target.velocity = groups[0].velocity;
                v.target.rest_velocity = groups[0].velocity;
            }
            v.rest_velocity = memory[k].has_plan ? memory[k].rest_velocity : v.target.rest_velocity;
        }
        for (std::size_t g = 0; g < groups.size(); ++g) {
            Vec3 sum{};
            std::uint32_t members = 0;
            for (std::size_t k = 0; k < n; ++k) {
                if (agents[k].group == g && agents[k].body) {
                    sum = sum + agents[k].position;
                    ++members;
                }
            }
            groups[g].members = members;
            groups[g].centroid = members > 0 ? sum * (1.0 / members) : Vec3{};
        }
        for (std::size_t k = 0; k < contact_inputs.size(); ++k) {
            const Contact& c = contact_inputs[k];
            ContactView& v = contacts[k];
            v.in = &c;
            v.position = c.position;
            v.velocity = c.velocity;
            v.radius = c.proxy.radius;
            v.margin = c.margin;
            v.obstacle = c.kind == ContactKind::Obstacle;
            v.growth = v.obstacle ? 0.0 : c.velocity_uncertainty;
        }

        world.snapshot = nullptr;
        world.config = &config;
        world.tick = tick;
        world.dt = dt;
        world.seed = seed;
        world.agents = agents;
        world.contacts = contacts;
        world.groups = groups;
        world.memory = memory;
        world.contingency = contingency;
        world.intent = intent;
        world.decided = decided;

        if (with_paths) {
            for (std::size_t k = 0; k < n; ++k) {
                contingency[k] = remainder_path(agents[k], memory[k], tick, dt, config);
                intent[k] = remainder_intent(agents[k], memory[k], tick, dt, config);
            }
        }
    }

    // A plain preference: straight at the destination, slowing on a constant-deceleration
    // curve, closing the velocity error in one second.
    Preference preference_of(std::uint32_t k) const {
        const AgentView& a = agents[k];
        Preference p;
        p.cruise = a.planning.speed_cap;
        p.response_time = 1.0;
        const Vec3 to_go = a.target.position - a.point;
        p.distance = length(to_go);
        const double allowed = std::sqrt(2.0 * a.planning.arrival_brake * p.distance);
        const double speed = allowed < p.cruise ? allowed : p.cruise;
        p.velocity = a.target.velocity + normalized(to_go) * speed;
        p.goal_velocity = p.velocity;
        return p;
    }

    // What orders.cpp will do with a decision, reduced to what the next tick's selection
    // reads: the committed plan.
    void commit(std::uint32_t k, const Decision& d) {
        AgentMemory& m = memory[k];
        const Candidate& c = d.chosen;
        const bool was_stop = m.has_plan && (m.order == OrderKind::Stop || tick >= m.brake_tick);
        const bool keep = c.index == candidate::keep;
        if (c.index == candidate::hold) {
            m.order = OrderKind::Hold;
        } else if (c.index == candidate::brake || (keep && was_stop)) {
            m.order = OrderKind::Stop;
        } else if (c.acceleration == Vec3{}) {
            m.order = OrderKind::Coast;
        } else {
            m.order = OrderKind::Velocity;
        }
        if (!keep) {
            m.fallback_brake = agents[k].planning.contingency_brake;
            m.response_delay = agents[k].planning.response_delay;
        }
        m.has_plan = true;
        m.plan_tick = tick;
        m.brake_tick = c.brake_tick;
        m.schedule_count = 1;
        m.schedule[0] = c.acceleration;
        m.rest_velocity = c.rest_velocity;
        m.intent_velocity = c.intent_velocity;
        m.candidate_index = c.index;
        m.holding = c.index == candidate::hold;
        m.hold_allowance = m.holding ? config.safety.hold_allowance_factor * 0.5 : 0.0;
    }
};

// Smallest surface gap between agents i and j, both at their present positions.
inline double surface_gap(const Scene& s, std::size_t i, std::size_t j) {
    return length(s.agent_inputs[i].position - s.agent_inputs[j].position) -
           s.agent_inputs[i].proxy.radius - s.agent_inputs[j].proxy.radius;
}

}  // namespace selection_test
