// Test support: a small host of its own for scenes the scenario files cannot describe
// (compound proxies, contacts of any shape, agents of any attitude).
//
// It is built from the reference host's parts and nothing of the library's internals:
// flightweave::step decides at the coordination rate, one fwhost::Pilot per agent (the
// reference pilot unless a test supplies another) integrates its body at the physics rate
// from the order in force, and clearance is measured afterwards on the REALISED states with
// fwhost::swept_min_distance, the host's chord check, which shares no code with the
// library's sweep. A compound proxy is checked sphere by sphere, each sphere riding its body
// at the attitude the body was given.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <span>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/pilot.h"

namespace mini {

using flightweave::Id;
using flightweave::Vec3;

struct Sample {
    Vec3 position{};
    Vec3 velocity{};
};

struct Gap {
    double gap = std::numeric_limits<double>::infinity();  // m, surface to surface
    double time = 0;                                        // s
    Id first = flightweave::no_id;   // an agent
    Id second = flightweave::no_id;  // an agent or a contact
    bool second_is_contact = false;
};

struct World {
    static constexpr int physics_hz = 60;
    static constexpr int coordination_hz = 20;
    static constexpr int ratio = physics_hz / coordination_hz;

    // The scene. Agent positions and velocities are the truth and are advanced by the pilots;
    // contacts move at their own constant velocity. Everything else is the host's to set.
    std::vector<flightweave::Agent> agents;
    std::vector<flightweave::Contact> contacts;
    std::vector<flightweave::Group> groups;
    std::vector<flightweave::ProxySphere> spheres;
    std::vector<flightweave::Waypoint> waypoints;
    flightweave::Config config{};
    std::uint64_t seed = 47031;
    // true: no further coordination tick. The pilots fly on under the orders they have (and
    // the orders still on their way), which then expire.
    bool silent = false;
    // A pilot for the agent with this index; empty: fwhost::ReferencePilot.
    std::function<std::unique_ptr<fwhost::Pilot>(std::size_t)> pilot_factory;

    // The record.
    std::vector<std::vector<Sample>> frames;          // [physics tick][agent]
    std::vector<std::vector<Vec3>> contact_frames;    // [physics tick][contact]
    std::vector<std::vector<flightweave::Guidance>> orders;  // [coordination tick][agent]
    std::vector<flightweave::Result> results;
    std::uint64_t rejected = 0;
    // Per agent: physics ticks on which its pilot reported saturation, the largest distance
    // its pilot reported between the body and the reference motion of a moving order, and the
    // lowest authority scale the library remembered for it.
    std::vector<std::uint64_t> saturated_ticks;
    std::vector<double> tracking_error;
    std::vector<double> lowest_scale;

    // --- Running ---------------------------------------------------------------------------

    void start() {
        flightweave::Limits limits;
        limits.agents = static_cast<std::uint32_t>(agents.size());
        limits.groups = static_cast<std::uint32_t>(groups.size());
        limits.contacts = static_cast<std::uint32_t>(contacts.size());
        limits.proxy_spheres = static_cast<std::uint32_t>(spheres.size());
        storage_.assign(flightweave::workspace_bytes(limits), std::byte{0});
        bound_ = workspace_.bind(storage_, limits);
        previous_ = std::make_unique<flightweave::Memory>();
        next_ = std::make_unique<flightweave::Memory>();
        output_.assign(agents.size(), flightweave::Guidance{});
        in_force_.assign(agents.size(), flightweave::Guidance{});
        has_order_.assign(agents.size(), 0);
        issued_.assign(agents.size(), 0);
        bodies_.clear();
        pilots_.clear();
        for (std::size_t i = 0; i < agents.size(); ++i) {
            fwhost::BodyState body;
            body.position = agents[i].position;
            body.velocity = agents[i].velocity;
            body.orientation = agents[i].orientation;
            body.angular_velocity = agents[i].angular_velocity;
            bodies_.push_back(body);
            pilots_.push_back(pilot_factory ? pilot_factory(i)
                                            : std::make_unique<fwhost::ReferencePilot>());
        }
        velocity_at_coordination_.assign(agents.size(), Vec3{});
        saturated_.assign(agents.size(), 0);
        saturated_ticks.assign(agents.size(), 0);
        tracking_error.assign(agents.size(), 0.0);
        lowest_scale.assign(agents.size(), 1.0);
        tick_ = 0;
        coordination_ = 0;
        record();
    }

    bool bound() const { return bound_; }
    double time() const { return static_cast<double>(tick_) / physics_hz; }
    const flightweave::Memory& memory() const { return *previous_; }
    // Group reports and AgentDebug records of the last coordination tick. A test that wants
    // debug records binds its sink after start().
    flightweave::Workspace& workspace() { return workspace_; }

    // Flies until `seconds` of simulated time.
    void run_until(double seconds) {
        const auto target = static_cast<std::uint64_t>(seconds * physics_hz + 0.5);
        while (tick_ < target) {
            step();
        }
    }

    void step() {
        const double h = 1.0 / physics_hz;
        const double dt = 1.0 / coordination_hz;
        if (tick_ % ratio == 0 && !silent) {
            coordinate(dt);
        }
        for (std::size_t i = 0; i < agents.size(); ++i) {
            if (agents[i].state != flightweave::FlightState::Active) {
                // Not ours to fly: it keeps its velocity.
                bodies_[i].position = bodies_[i].position + bodies_[i].velocity * h;
                continue;
            }
            fwhost::PilotInput input;
            input.order = has_order_[i] != 0 ? &in_force_[i] : nullptr;
            input.coordination_dt = dt;
            input.seconds = static_cast<double>(tick_ - issued_[i]) * h;
            input.dt = h;
            input.ability = agents[i].ability;
            const fwhost::PilotOutput out = pilots_[i]->advance(input, bodies_[i]);
            if (out.saturated) {
                saturated_[i] = 1;
                ++saturated_ticks[i];
            }
            if (has_order_[i] != 0 && in_force_[i].kind != flightweave::OrderKind::Hold) {
                tracking_error[i] = std::max(tracking_error[i], out.tracking_error);
            }
        }
        for (flightweave::Contact& contact : contacts) {
            contact.position = contact.position + contact.velocity * h;
        }
        ++tick_;
        record();
    }

    // --- Reading the record ----------------------------------------------------------------

    std::size_t index_of(Id id) const {
        for (std::size_t i = 0; i < agents.size(); ++i) {
            if (agents[i].id == id) {
                return i;
            }
        }
        return agents.size();
    }

    // Smallest swept surface gap of agent `i` to contact `c` over the whole record, with the
    // proxies as given (`compound` false: the bounding spheres).
    Gap gap_to_contact(std::size_t i, std::size_t c, bool compound = true) const {
        Gap best;
        best.first = agents[i].id;
        best.second = contacts[c].id;
        best.second_is_contact = true;
        const std::vector<Ball> mine = balls(agents[i].proxy, agents[i].orientation, compound);
        const std::vector<Ball> theirs =
                balls(contacts[c].proxy, contacts[c].orientation, compound);
        for (std::size_t f = 0; f + 1 < frames.size(); ++f) {
            const std::size_t g = f + 1;
            sweep_pair(frames[f][i].position, frames[f][i].velocity, frames[g][i].position,
                       frames[g][i].velocity, mine, contact_frames[f][c], contacts[c].velocity,
                       contact_frames[g][c], contacts[c].velocity, theirs, f, best);
        }
        return best;
    }

    Gap gap_between(std::size_t i, std::size_t j, bool compound = true) const {
        Gap best;
        best.first = agents[i].id;
        best.second = agents[j].id;
        const std::vector<Ball> mine = balls(agents[i].proxy, agents[i].orientation, compound);
        const std::vector<Ball> theirs = balls(agents[j].proxy, agents[j].orientation, compound);
        for (std::size_t f = 0; f + 1 < frames.size(); ++f) {
            const std::size_t g = f + 1;
            sweep_pair(frames[f][i].position, frames[f][i].velocity, frames[g][i].position,
                       frames[g][i].velocity, mine, frames[f][j].position, frames[f][j].velocity,
                       frames[g][j].position, frames[g][j].velocity, theirs, f, best);
        }
        return best;
    }

    // Smallest swept gap of any agent to anything.
    Gap smallest_gap(bool compound = true) const {
        Gap best;
        for (std::size_t i = 0; i < agents.size(); ++i) {
            for (std::size_t j = i + 1; j < agents.size(); ++j) {
                const Gap g = gap_between(i, j, compound);
                if (g.gap < best.gap) {
                    best = g;
                }
            }
            for (std::size_t c = 0; c < contacts.size(); ++c) {
                const Gap g = gap_to_contact(i, c, compound);
                if (g.gap < best.gap) {
                    best = g;
                }
            }
        }
        return best;
    }

    // Closest the centre of agent `i` came to `point` (sampled at the physics ticks).
    double closest_to(std::size_t i, Vec3 point) const {
        double least = std::numeric_limits<double>::infinity();
        for (const std::vector<Sample>& frame : frames) {
            least = std::min(least, flightweave::length(frame[i].position - point));
        }
        return least;
    }

    // Largest acceleration and speed of agent `i`, from consecutive realised velocities.
    double peak_acceleration(std::size_t i) const {
        double peak = 0;
        for (std::size_t f = 1; f < frames.size(); ++f) {
            peak = std::max(peak, flightweave::length(frames[f][i].velocity -
                                                      frames[f - 1][i].velocity) *
                                          physics_hz);
        }
        return peak;
    }
    double peak_speed(std::size_t i) const {
        double peak = 0;
        for (const std::vector<Sample>& frame : frames) {
            peak = std::max(peak, flightweave::length(frame[i].velocity));
        }
        return peak;
    }

    // Coordination ticks on which agent `i` was given an order with this status.
    std::uint64_t count_status(std::size_t i, flightweave::Status status) const {
        std::uint64_t count = 0;
        for (const std::vector<flightweave::Guidance>& tick : orders) {
            if (tick[i].status == status) {
                ++count;
            }
        }
        return count;
    }
    std::uint64_t count_status(flightweave::Status status) const {
        std::uint64_t count = 0;
        for (std::size_t i = 0; i < agents.size(); ++i) {
            count += count_status(i, status);
        }
        return count;
    }

    // The agent is within `position` of `where` and slower than `speed` on every physics
    // tick of the last `hold` seconds of the record.
    bool settled(std::size_t i, Vec3 where, double position = 1.0, double speed = 0.15,
                 double hold = 2.0) const {
        const auto needed = static_cast<std::size_t>(hold * physics_hz);
        if (frames.size() <= needed) {
            return false;
        }
        for (std::size_t f = frames.size() - 1 - needed; f < frames.size(); ++f) {
            if (flightweave::length(frames[f][i].position - where) > position ||
                !(flightweave::length(frames[f][i].velocity) < speed)) {
                return false;
            }
        }
        return true;
    }

private:
    struct Ball {
        Vec3 offset{};
        double radius = 0;
    };

    std::vector<Ball> balls(const flightweave::Proxy& proxy, const flightweave::Quat& q,
                            bool compound) const {
        std::vector<Ball> out;
        if (compound) {
            for (std::uint32_t k = 0; k < proxy.sphere_count; ++k) {
                const flightweave::ProxySphere& s = spheres[proxy.first_sphere + k];
                out.push_back({flightweave::rotate(q, s.center), s.radius});
            }
        }
        if (out.empty()) {
            out.push_back({Vec3{}, proxy.radius});
        }
        return out;
    }

    void sweep_pair(Vec3 p0, Vec3 v0, Vec3 p1, Vec3 v1, const std::vector<Ball>& mine, Vec3 q0,
                    Vec3 w0, Vec3 q1, Vec3 w1, const std::vector<Ball>& theirs, std::size_t frame,
                    Gap& best) const {
        const double h = 1.0 / physics_hz;
        for (const Ball& a : mine) {
            for (const Ball& b : theirs) {
                const Vec3 shift = a.offset - b.offset;
                const fwhost::SweptDistance d = fwhost::swept_min_distance(
                        p0 - q0 + shift, v0 - w0, p1 - q1 + shift, v1 - w1, h);
                const double gap = d.distance - a.radius - b.radius;
                if (gap < best.gap) {
                    best.gap = gap;
                    best.time = (static_cast<double>(frame) + d.fraction) * h;
                }
            }
        }
    }

    void coordinate(double dt) {
        std::vector<flightweave::Agent> seen = agents;
        for (std::size_t i = 0; i < seen.size(); ++i) {
            seen[i].position = bodies_[i].position;
            seen[i].velocity = bodies_[i].velocity;
            if (coordination_ > 0 && has_order_[i] != 0 &&
                seen[i].state == flightweave::FlightState::Active) {
                seen[i].feedback.has_achieved_acceleration = true;
                seen[i].feedback.achieved_acceleration =
                        (bodies_[i].velocity - velocity_at_coordination_[i]) *
                        static_cast<double>(coordination_hz);
                seen[i].feedback.status = saturated_[i] != 0 ? flightweave::PilotStatus::Saturated
                                                             : flightweave::PilotStatus::Tracking;
            }
        }
        flightweave::Snapshot snapshot;
        snapshot.clock.tick = coordination_;
        snapshot.clock.dt = dt;
        snapshot.clock.seed = seed;
        snapshot.agents = seen;
        snapshot.groups = groups;
        snapshot.contacts = contacts;
        snapshot.proxy_spheres = spheres;
        snapshot.waypoints = waypoints;
        const flightweave::Result result =
                flightweave::step(snapshot, config, *previous_, *next_, workspace_, output_);
        results.push_back(result);
        if (result.committed) {
            std::swap(previous_, next_);
            for (std::size_t i = 0; i < agents.size(); ++i) {
                for (std::uint32_t k = 0; k < previous_->agent_count; ++k) {
                    if (previous_->agents[k].id == agents[i].id) {
                        lowest_scale[i] =
                                std::min(lowest_scale[i], previous_->agents[k].authority_scale);
                    }
                }
                for (const flightweave::Guidance& order : output_) {
                    if (order.id == agents[i].id) {
                        in_force_[i] = order;
                        has_order_[i] = 1;
                        issued_[i] = tick_;
                    }
                }
            }
        } else {
            ++rejected;
        }
        orders.push_back(in_force_);
        for (std::size_t i = 0; i < agents.size(); ++i) {
            velocity_at_coordination_[i] = bodies_[i].velocity;
            saturated_[i] = 0;
        }
        ++coordination_;
    }

    void record() {
        std::vector<Sample> frame(agents.size());
        for (std::size_t i = 0; i < agents.size(); ++i) {
            frame[i] = {bodies_[i].position, bodies_[i].velocity};
            agents[i].position = bodies_[i].position;
            agents[i].velocity = bodies_[i].velocity;
        }
        frames.push_back(std::move(frame));
        std::vector<Vec3> where(contacts.size());
        for (std::size_t c = 0; c < contacts.size(); ++c) {
            where[c] = contacts[c].position;
        }
        contact_frames.push_back(std::move(where));
    }

    std::vector<std::byte> storage_;
    flightweave::Workspace workspace_;
    bool bound_ = false;
    std::unique_ptr<flightweave::Memory> previous_;
    std::unique_ptr<flightweave::Memory> next_;
    std::vector<flightweave::Guidance> output_;
    std::vector<flightweave::Guidance> in_force_;
    std::vector<char> has_order_;
    std::vector<std::uint64_t> issued_;
    std::vector<fwhost::BodyState> bodies_;
    std::vector<std::unique_ptr<fwhost::Pilot>> pilots_;
    std::vector<Vec3> velocity_at_coordination_;
    std::vector<char> saturated_;
    std::uint64_t tick_ = 0;
    std::uint64_t coordination_ = 0;
};

// An Active agent with the school's limits, bound for a fixed destination.
inline flightweave::Agent drone(Id id, Vec3 position, Vec3 destination, double radius = 3.3) {
    flightweave::Agent a;
    a.id = id;
    a.position = position;
    a.proxy.radius = radius;
    a.ability.max_speed = 14.0;
    a.ability.max_acceleration = 2.0;
    a.ability.max_braking = 2.0;
    a.has_destination = true;
    a.destination = destination;
    return a;
}

}  // namespace mini
