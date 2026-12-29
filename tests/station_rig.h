// A small flight rig for the station tests: step() at 20 Hz, the reference pilot and the
// host's swept clearance at 60 Hz. Contacts fly their constant velocity, group frames given
// as tracks are advanced by the rig. Agents are kept in ascending id.
#pragma once

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/pilot.h"

namespace station_rig {

namespace fw = flightweave;

struct Rig {
    std::vector<fw::Agent> agents;
    std::vector<fw::Group> groups;
    std::vector<fw::Contact> contacts;
    fw::Config config{};
    std::uint64_t seed = 7;
    // Fly with the pilot of examples/01_minimal.cpp instead of the host's reference pilot:
    // steer the velocity (and, for a Hold, the position) to the reference at the end of each
    // physics step, inside the order's acceleration cap.
    bool minimal_pilot = false;

    std::vector<fw::Guidance> orders;
    fw::Tick tick = 0;
    double dt = 0.05;
    // m, swept surface gaps on the realised trajectories.
    double min_contact_gap = fw::infinity;
    double min_contact_gap_time = 0;
    double min_agent_gap = fw::infinity;
    // Per agent.
    std::vector<int> conflicts;          // orders with Status::UnavoidableConflict
    std::vector<int> assists;            // orders with host_assist
    std::vector<int> blocked;            // orders with Status::Blocked
    std::vector<double> first_moved;     // s, first order that is not a Hold after t = 0.5 s
    std::vector<double> first_conflict;  // s
    // Smallest Guidance::closest_gap on an order that claims Status::Valid.
    double worst_valid_gap = fw::infinity;

    double time() const { return static_cast<double>(tick) * dt; }

    // One coordination tick and three physics ticks.
    void step() {
        const std::size_t n = agents.size();
        if (!ws_.bound()) {
            const fw::Limits limits{16, 4, 16, 0};
            storage_.resize(fw::workspace_bytes(limits));
            REQUIRE(ws_.bind(storage_, limits));
            orders.resize(n);
            bodies_.resize(n);
            pilots_.resize(n);
            conflicts.assign(n, 0);
            assists.assign(n, 0);
            blocked.assign(n, 0);
            first_moved.assign(n, -1.0);
            first_conflict.assign(n, -1.0);
            for (std::size_t i = 0; i < n; ++i) {
                bodies_[i].position = agents[i].position;
                bodies_[i].velocity = agents[i].velocity;
            }
        }
        fw::Snapshot snap;
        snap.clock.tick = tick;
        snap.clock.dt = dt;
        snap.clock.seed = seed;
        snap.agents = agents;
        snap.groups = groups;
        snap.contacts = contacts;
        REQUIRE(fw::step(snap, config, *prev_, *next_, ws_, orders).committed);
        std::swap(prev_, next_);
        for (std::size_t i = 0; i < n; ++i) {
            const fw::Guidance& o = orders[i];
            if (o.status == fw::Status::UnavoidableConflict) {
                ++conflicts[i];
                if (first_conflict[i] < 0) {
                    first_conflict[i] = time();
                }
            }
            assists[i] += o.host_assist ? 1 : 0;
            blocked[i] += o.status == fw::Status::Blocked ? 1 : 0;
            if (o.kind != fw::OrderKind::Hold && time() > 0.5 && first_moved[i] < 0) {
                first_moved[i] = time();
            }
            if (o.status == fw::Status::Valid && o.closest_gap < worst_valid_gap) {
                worst_valid_gap = o.closest_gap;
            }
        }

        const double h = dt / 3;
        for (int k = 0; k < 3; ++k) {
            const std::vector<fwhost::BodyState> before = bodies_;
            for (std::size_t i = 0; i < n; ++i) {
                fwhost::PilotInput in;
                in.order = &orders[i];
                in.coordination_dt = dt;
                in.seconds = k * h;
                in.dt = h;
                in.ability = agents[i].ability;
                if (minimal_pilot) {
                    advance_minimal(orders[i], (k + 1) * h, h, bodies_[i]);
                } else {
                    pilots_[i].advance(in, bodies_[i]);
                }
            }
            for (std::size_t i = 0; i < n; ++i) {
                for (fw::Contact& c : contacts) {
                    const double gap =
                            fwhost::swept_min_distance(before[i].position - c.position,
                                                       before[i].velocity - c.velocity,
                                                       bodies_[i].position -
                                                               (c.position + c.velocity * h),
                                                       bodies_[i].velocity - c.velocity, h)
                                    .distance -
                            agents[i].proxy.radius - c.proxy.radius;
                    if (gap < min_contact_gap) {
                        min_contact_gap = gap;
                        min_contact_gap_time = time() + (k + 1) * h;
                    }
                }
                for (std::size_t j = i + 1; j < n; ++j) {
                    const double gap =
                            fwhost::swept_min_distance(
                                    before[i].position - before[j].position,
                                    before[i].velocity - before[j].velocity,
                                    bodies_[i].position - bodies_[j].position,
                                    bodies_[i].velocity - bodies_[j].velocity, h)
                                    .distance -
                            agents[i].proxy.radius - agents[j].proxy.radius;
                    if (gap < min_agent_gap) {
                        min_agent_gap = gap;
                    }
                }
            }
            for (fw::Contact& c : contacts) {
                c.position = c.position + c.velocity * h;
            }
            for (fw::Group& g : groups) {
                if (g.frame.anchor_kind == fw::Entity::None) {
                    g.frame.position = g.frame.position + g.frame.velocity * h;
                }
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            agents[i].position = bodies_[i].position;
            agents[i].velocity = bodies_[i].velocity;
        }
        ++tick;
    }

    // A disturbance: the body of agent `i` gains `dv` at once. After the first step.
    void push(std::size_t i, fw::Vec3 dv) {
        REQUIRE(i < bodies_.size());
        bodies_[i].velocity = bodies_[i].velocity + dv;
    }

    void run(double seconds) {
        const fw::Tick end = tick + static_cast<fw::Tick>(seconds / dt + 0.5);
        while (tick < end) {
            step();
        }
    }

private:
    void advance_minimal(const fw::Guidance& order, double seconds, double h,
                         fwhost::BodyState& body) const {
        const fw::Reference ref = fw::reference(order, dt, seconds);
        fw::Vec3 acceleration{};
        if (ref.thrust) {
            fw::Vec3 wanted = ref.velocity;
            if (ref.has_position) {
                wanted = wanted + (ref.position - body.position);
            }
            acceleration = (wanted - body.velocity) * (1.0 / h);
            const double size = fw::length(acceleration);
            if (size > order.acceleration_cap) {
                acceleration = acceleration * (order.acceleration_cap / size);
            }
        }
        body.position = body.position + body.velocity * h + acceleration * (h * h / 2);
        body.velocity = body.velocity + acceleration * h;
    }

    std::unique_ptr<fw::Memory> prev_ = std::make_unique<fw::Memory>();
    std::unique_ptr<fw::Memory> next_ = std::make_unique<fw::Memory>();
    std::vector<std::byte> storage_;
    fw::Workspace ws_;
    std::vector<fwhost::BodyState> bodies_;
    std::vector<fwhost::ReferencePilot> pilots_;
};

// A drone of radius 1 m; 14 m/s, and `acceleration` both ways.
inline fw::Agent drone(fw::Id id, fw::Vec3 position, double acceleration = 2.0) {
    fw::Agent a;
    a.id = id;
    a.position = position;
    a.proxy.radius = 1.0;
    a.ability.max_speed = 14;
    a.ability.max_acceleration = acceleration;
    a.ability.max_braking = acceleration;
    return a;
}

}  // namespace station_rig
