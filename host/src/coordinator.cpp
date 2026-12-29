#include "flightweave_host/coordinator.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <utility>

namespace fwhost {

using flightweave::Agent;
using flightweave::Contact;
using flightweave::Group;
using flightweave::Guidance;
using flightweave::length;

namespace {

std::uint64_t splitmix(std::uint64_t& state) {
    state += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = state;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

template <typename T>
void shuffle(std::vector<T>& items, std::uint64_t& state) {
    for (std::size_t i = items.size(); i > 1; --i) {
        const std::size_t j = static_cast<std::size_t>(splitmix(state) % i);
        std::swap(items[i - 1], items[j]);
    }
}

}  // namespace

void build_snapshot(const Scenario& scenario, const WorldState& state, flightweave::Tick tick,
                    double dt, const SnapshotOptions& options, SnapshotBuffers& buffers) {
    buffers.agents.clear();
    buffers.groups.clear();
    buffers.contacts.clear();

    for (std::size_t i = 0; i < scenario.agents.size(); ++i) {
        const AgentSpec& spec = scenario.agents[i];
        Agent agent;
        agent.id = spec.id;
        agent.state = spec.controlled ? flightweave::FlightState::Active
                                      : flightweave::FlightState::Uncontrolled;
        if (i < state.bodies.size()) {
            agent.position = state.bodies[i].position;
            agent.velocity = state.bodies[i].velocity;
            agent.orientation = state.bodies[i].orientation;
            agent.angular_velocity = state.bodies[i].angular_velocity;
        }
        agent.proxy.radius = spec.radius;
        agent.ability = spec.ability;
        if (spec.controlled) {
            if (spec.grouped && scenario.has_group) {
                agent.group = scenario.group;
                agent.has_slot = true;
                agent.slot = spec.finish - scenario.group_origin;
            } else {
                agent.has_destination = true;
                agent.destination = spec.finish;
            }
        }
        if (i < state.feedback.size()) agent.feedback = state.feedback[i];
        buffers.agents.push_back(agent);
    }

    if (scenario.has_group) {
        Group group;
        group.id = scenario.group;
        group.mode = flightweave::GroupMode::School;
        group.frame.valid = true;
        group.frame.position = scenario.group_origin;
        buffers.groups.push_back(group);
    }

    for (const ObstacleSpec& spec : scenario.obstacles) {
        Contact contact;
        contact.id = spec.id;
        contact.kind = flightweave::ContactKind::Obstacle;
        contact.position = spec.center;
        contact.proxy.radius = spec.radius;
        contact.margin = options.contact_margin;
        buffers.contacts.push_back(contact);
    }
    const IntruderState intruder = intruder_at(scenario, state.time);
    if (intruder.present) {
        Contact contact;
        contact.id = scenario.intruder.id;
        contact.kind = flightweave::ContactKind::Traffic;
        contact.position = intruder.position;
        contact.velocity = intruder.velocity;
        contact.proxy.radius = intruder.radius;
        contact.margin = options.contact_margin;
        contact.age = 0.0;
        contact.velocity_uncertainty = options.intruder_velocity_uncertainty;
        contact.acceleration_bound = options.intruder_acceleration_bound;
        buffers.contacts.push_back(contact);
    }

    if (options.shuffle_seed != 0) {
        std::uint64_t rng = options.shuffle_seed ^ (tick * 0xD1B54A32D192ED03ULL);
        shuffle(buffers.agents, rng);
        shuffle(buffers.groups, rng);
        shuffle(buffers.contacts, rng);
    }

    flightweave::Snapshot& snapshot = buffers.snapshot;
    snapshot = {};
    snapshot.clock.tick = tick;
    snapshot.clock.dt = dt;
    snapshot.clock.seed = scenario.seed;
    snapshot.clock.frame_revision = state.frame_revision;
    snapshot.clock.snapshot_age = 0.0;
    snapshot.agents = buffers.agents;
    snapshot.groups = buffers.groups;
    snapshot.contacts = buffers.contacts;
}

flightweave::Limits scenario_limits(const Scenario& scenario) {
    flightweave::Limits limits;
    limits.agents = static_cast<std::uint32_t>(scenario.agents.size());
    limits.groups = scenario.has_group ? 1u : 0u;
    limits.contacts =
        static_cast<std::uint32_t>(scenario.obstacles.size()) + (scenario.has_intruder ? 1u : 0u);
    limits.proxy_spheres = 0;
    return limits;
}

flightweave::Config scenario_config(const Scenario& scenario) {
    flightweave::Config config;
    config.safety.min_surface_gap = scenario.min_surface_gap;
    return config;
}

// --- CoreCoordinator -------------------------------------------------------------------

CoreCoordinator::CoreCoordinator(const flightweave::Config& config,
                                 const flightweave::Limits& limits)
    : config_(config),
      storage_(flightweave::workspace_bytes(limits)),
      previous_(std::make_unique<flightweave::Memory>()),
      next_(std::make_unique<flightweave::Memory>()),
      output_(limits.agents) {
    // A failed bind leaves the workspace unbound; step() then rejects every tick and says
    // why, which is how the caller hears about it.
    static_cast<void>(workspace_.bind(storage_, limits));
}

TickOutput CoreCoordinator::step(const flightweave::Snapshot& world) {
    if (output_.size() < world.agents.size()) output_.resize(world.agents.size());
    TickOutput out;
    const auto started = std::chrono::steady_clock::now();
    out.result = flightweave::step(world, config_, *previous_, *next_, workspace_, output_);
    step_seconds_.push_back(
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
    out.committed = out.result.committed;
    if (out.committed) {
        const std::span<const flightweave::AgentDebug> records = workspace_.debug();
        debug_log_.insert(debug_log_.end(), records.begin(), records.end());
        std::swap(previous_, next_);
        const std::size_t count =
            std::min<std::size_t>(out.result.guidance_count, output_.size());
        out.orders = std::span<const Guidance>(output_.data(), count);
    }
    return out;
}

void CoreCoordinator::enable_debug(Id only) {
    debug_sink_.assign(std::max<std::size_t>(workspace_.limits().agents, 1), {});
    workspace_.set_debug_sink(debug_sink_, only);
}

std::vector<std::byte> CoreCoordinator::save() const {
    std::vector<std::byte> bytes(sizeof(flightweave::Memory));
    std::memcpy(bytes.data(), previous_.get(), sizeof(flightweave::Memory));
    return bytes;
}

bool CoreCoordinator::restore(std::span<const std::byte> state) {
    if (state.size() != sizeof(flightweave::Memory)) return false;
    std::memcpy(previous_.get(), state.data(), sizeof(flightweave::Memory));
    return true;
}

bool CoreCoordinator::rebase(Vec3 translation, std::uint32_t revision) {
    flightweave::FrameShift shift;
    shift.translation = translation;
    shift.new_revision = revision;
    flightweave::rebase(*previous_, shift);
    return true;
}

std::uint64_t CoreCoordinator::state_hash() const { return flightweave::hash(*previous_); }

// --- StandinCoordinator ----------------------------------------------------------------

StandinCoordinator::StandinCoordinator(StandinOptions options) : options_(options) {}

TickOutput StandinCoordinator::step(const flightweave::Snapshot& world) {
    output_.clear();
    const double dt = world.clock.dt;
    for (const Agent& agent : world.agents) {
        Guidance g;
        g.id = agent.id;
        g.issued_tick = world.clock.tick;
        g.valid_until_tick = world.clock.tick + 1 + options_.grace_ticks;
        g.control_point = agent.control_point;
        if (agent.state != flightweave::FlightState::Active || agent.ability.authority <= 0.0) {
            g.kind = flightweave::OrderKind::None;
            g.status = flightweave::Status::NoControl;
            g.reason = agent.state != flightweave::FlightState::Active
                           ? flightweave::Reason::NotGuided
                           : flightweave::Reason::ControlLost;
            output_.push_back(g);
            continue;
        }
        const double authority = std::min(agent.ability.authority, 1.0);
        const double cruise = options_.speed_fraction * agent.ability.max_speed * authority;
        const double a_plan =
            options_.acceleration_fraction * agent.ability.max_acceleration * authority;
        const double b_arr =
            options_.arrival_brake_fraction * agent.ability.max_braking * authority;
        g.status = flightweave::Status::Valid;
        g.velocity = agent.velocity;
        g.speed_cap = cruise;
        g.acceleration_cap = std::max(a_plan, options_.brake_fraction *
                                                  agent.ability.max_braking * authority);
        g.fallback_brake = options_.brake_fraction * agent.ability.max_braking * authority;

        bool has_target = false;
        Vec3 target{};
        flightweave::ArrivalPolicy arrival;
        arrival.position_tolerance = options_.hold_position;
        arrival.speed_tolerance = options_.hold_speed;
        if (agent.group != flightweave::no_id) {
            for (const Group& group : world.groups) {
                if (group.id != agent.group || !group.frame.valid || !agent.has_slot) continue;
                has_target = true;
                target = flightweave::point_position(group.frame.position,
                                                     group.frame.orientation, agent.slot);
                g.group = group.id;
                g.target_offset = agent.slot;
            }
        } else if (agent.has_destination) {
            has_target = true;
            target = agent.destination;
        }
        if (!has_target) {
            g.kind = flightweave::OrderKind::Coast;
            g.reason = agent.group != flightweave::no_id ? flightweave::Reason::TargetMissing
                                                         : flightweave::Reason::NoGoal;
            if (agent.group != flightweave::no_id) g.status = flightweave::Status::MissingTarget;
            g.phase = flightweave::Phase::Transit;
            output_.push_back(g);
            continue;
        }

        const Vec3 to_target = target - agent.position;
        const double distance = length(to_target);
        const double speed = length(agent.velocity);
        if (distance <= arrival.position_tolerance && speed <= arrival.speed_tolerance) {
            g.kind = flightweave::OrderKind::Hold;
            g.phase = flightweave::Phase::Hold;
            g.velocity = {};
            g.target_position = target;
            g.position_tolerance = arrival.position_tolerance;
            g.velocity_tolerance = arrival.speed_tolerance;
            output_.push_back(g);
            continue;
        }

        // The arrival curve of the design record, section 4.3: constant deceleration far
        // out, an exponential settle near the berth.
        const Vec3 e = distance > 0.0 ? to_target * (1.0 / distance) : Vec3{};
        const double bt = b_arr * options_.settle_time;
        const double curve = std::sqrt(2.0 * b_arr * distance + bt * bt) - bt;
        const bool braking = curve < cruise;
        const Vec3 desired = e * std::min(cruise, curve);
        Vec3 acceleration = (desired - agent.velocity) * (1.0 / options_.response_time);
        if (braking && curve + bt > 0.0) {
            acceleration = acceleration - e * (curve * b_arr / (curve + bt));
        }
        const double magnitude = length(acceleration);
        if (magnitude > a_plan) acceleration = acceleration * (a_plan / magnitude);
        const Vec3 reached = agent.velocity + acceleration * dt;
        const double reached_speed = length(reached);
        if (reached_speed > cruise && dt > 0.0) {
            acceleration = (reached * (cruise / reached_speed) - agent.velocity) * (1.0 / dt);
        }
        g.kind = flightweave::OrderKind::Velocity;
        g.phase = braking ? flightweave::Phase::Approach : flightweave::Phase::Transit;
        g.reason = braking ? flightweave::Reason::ArrivalBraking : flightweave::Reason::None;
        g.acceleration = acceleration;
        g.commit_time = dt;
        output_.push_back(g);
    }
    std::sort(output_.begin(), output_.end(),
              [](const Guidance& a, const Guidance& b) { return a.id < b.id; });

    TickOutput out;
    out.committed = true;
    out.result.status = flightweave::TickStatus::Ok;
    out.result.committed = true;
    out.result.tick = world.clock.tick;
    out.result.guidance_count = static_cast<std::uint32_t>(output_.size());
    out.orders = output_;
    return out;
}

}  // namespace fwhost
