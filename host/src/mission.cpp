#include "flightweave_host/mission.h"

#include "flightweave_host/simulator.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <utility>

namespace fwhost {

using flightweave::Agent;
using flightweave::Contact;
using flightweave::Entity;
using flightweave::Event;
using flightweave::EventKind;
using flightweave::Group;
using flightweave::Guidance;
using flightweave::length;
using flightweave::OrderKind;
using flightweave::Status;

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

std::string num(double value, int digits = 3) {
    if (std::isnan(value)) return "nan";
    if (std::isinf(value)) return value > 0 ? "inf" : "-inf";
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.*f", digits, value);
    return buffer;
}

std::string id_text(Id id) { return id == no_id ? "-" : std::to_string(id); }

std::string hex(std::uint64_t value) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(value));
    return buffer;
}

const MissionGroup* find_group(const Mission& mission, Id id) {
    for (const MissionGroup& group : mission.groups) {
        if (group.id == id) return &group;
    }
    return nullptr;
}

std::size_t find_agent(const Mission& mission, Id id) {
    for (std::size_t i = 0; i < mission.agents.size(); ++i) {
        if (mission.agents[i].id == id) return i;
    }
    return mission.agents.size();
}

const Guidance* find_order(const MissionTick& tick, Id id) {
    for (const Guidance& g : tick.output) {
        if (g.id == id) return &g;
    }
    return nullptr;
}

// The coordination tick in force during the physics step that begins at `physics_tick`.
const MissionTick* tick_at(const MissionRecording& recording, std::uint64_t physics_tick) {
    const MissionTick* found = nullptr;
    for (const MissionTick& tick : recording.ticks) {
        if (tick.physics_tick > physics_tick) break;
        found = &tick;
    }
    return found;
}

void consider(GapRecord& record, double gap, Id first, BodyKind kind, Id other,
              std::uint64_t tick, double time) {
    if (gap < record.gap) {
        record.gap = gap;
        record.first = first;
        record.other_kind = kind;
        record.other = other;
        record.tick = tick;
        record.time = time;
    }
}

std::string gap_text(const GapRecord& g, const char* other_name = nullptr) {
    if (!std::isfinite(g.gap)) return "none";
    return num(g.gap) + " m (agent " + id_text(g.first) + " vs " +
           (other_name != nullptr ? other_name : describe(g.other_kind)) + " " + id_text(g.other) +
           ", t=" + num(g.time) + " s, tick " + std::to_string(g.tick) + ")";
}

const char* event_name(EventKind kind) { return flightweave::describe(kind); }

// Where an agent's station is at a frame, if its assignment names a group of the mission.
// `velocity` is the frame's velocity over the step that FOLLOWS `frame`; a check of the state
// reached at a frame passes the frame before it as `moving`, whose velocity is the one the
// track had over the step that ended there.
bool station_of(const Mission& mission, const MissionFrame& frame, const Assignment& assignment,
                Vec3& position, Vec3& velocity, const MissionGroup** group_out = nullptr,
                const MissionFrame* moving = nullptr) {
    const MissionGroup* group = find_group(mission, assignment.group);
    if (group == nullptr) return false;
    if (group_out != nullptr) *group_out = group;
    if (group->on_track) {
        if (group->track >= frame.track_position.size()) return false;
        position = frame.track_position[group->track] + assignment.slot;
        velocity = (moving != nullptr ? *moving : frame).track_velocity[group->track];
    } else {
        position = group->origin + assignment.slot;
        velocity = {};
    }
    return true;
}

}  // namespace

std::vector<TrackState> track_states(const TrackSpec& track, int physics_hz,
                                     std::uint64_t ticks) {
    std::vector<TrackState> states(static_cast<std::size_t>(ticks) + 1);
    const double h = 1.0 / static_cast<double>(physics_hz > 0 ? physics_hz : 1);
    Vec3 position = track.start;
    for (std::uint64_t k = 0; k <= ticks; ++k) {
        const double time = static_cast<double>(k) * h;
        Vec3 velocity{};
        for (const TrackLeg& leg : track.legs) {
            if (leg.from <= time + 1e-9) velocity = leg.velocity;
        }
        states[static_cast<std::size_t>(k)] = {position, velocity};
        position = position + velocity * h;
    }
    return states;
}

const Assignment* assignment_at(const MissionAgent& agent, double time) {
    const Assignment* found = nullptr;
    for (const Assignment& assignment : agent.plan) {
        if (assignment.from <= time + 1e-9) found = &assignment;
    }
    return found;
}

MissionRecording fly_mission(const Mission& mission, const MissionOptions& options) {
    MissionRecording recording;
    recording.physics_hz = mission.physics_hz;
    recording.coordination_hz = mission.coordination_hz;
    if (mission.physics_hz <= 0 || mission.coordination_hz <= 0 ||
        mission.physics_hz % mission.coordination_hz != 0) {
        return recording;
    }
    const std::size_t n = mission.agents.size();
    const std::uint64_t ratio =
        static_cast<std::uint64_t>(mission.physics_hz / mission.coordination_hz);
    const std::uint64_t end_tick = static_cast<std::uint64_t>(
        std::llround(mission.duration * static_cast<double>(mission.physics_hz)));
    const double h = 1.0 / static_cast<double>(mission.physics_hz);
    const double cdt = 1.0 / static_cast<double>(mission.coordination_hz);

    std::vector<std::vector<TrackState>> tracks;
    for (const TrackSpec& track : mission.tracks) {
        tracks.push_back(track_states(track, mission.physics_hz, end_tick));
    }

    flightweave::Limits limits;
    limits.agents = static_cast<std::uint32_t>(n);
    limits.groups = static_cast<std::uint32_t>(mission.groups.size());
    for (const TrackSpec& track : mission.tracks) {
        if (track.radius > 0) ++limits.contacts;
    }
    flightweave::Config config;
    config.safety.min_surface_gap = mission.min_surface_gap;
    std::vector<std::byte> storage(flightweave::workspace_bytes(limits));
    flightweave::Workspace workspace;
    static_cast<void>(workspace.bind(storage, limits));
    auto previous = std::make_unique<flightweave::Memory>();
    auto next = std::make_unique<flightweave::Memory>();
    std::vector<Guidance> output(n);

    std::vector<BodyState> bodies(n);
    std::vector<std::unique_ptr<Pilot>> pilots;
    std::vector<Guidance> orders(n);
    std::vector<char> has_order(n, 0);
    std::vector<std::uint64_t> issue_tick(n, 0);
    std::vector<Vec3> velocity_at_coordination(n);
    std::vector<char> saturated_since(n, 0);
    for (std::size_t i = 0; i < n; ++i) {
        bodies[i].position = mission.agents[i].start;
        bodies[i].velocity = mission.agents[i].start_velocity;
        velocity_at_coordination[i] = mission.agents[i].start_velocity;
        pilots.push_back(std::make_unique<ReferencePilot>());
    }

    const auto push_frame = [&](std::uint64_t tick, const std::vector<char>* saturated) {
        MissionFrame frame;
        frame.tick = tick;
        frame.time = static_cast<double>(tick) * h;
        frame.position.resize(n);
        frame.velocity.resize(n);
        frame.saturated.assign(n, 0);
        for (std::size_t i = 0; i < n; ++i) {
            frame.position[i] = bodies[i].position;
            frame.velocity[i] = bodies[i].velocity;
            if (saturated != nullptr) frame.saturated[i] = (*saturated)[i];
        }
        for (const std::vector<TrackState>& states : tracks) {
            const TrackState& state = states[static_cast<std::size_t>(tick)];
            frame.track_position.push_back(state.position);
            frame.track_velocity.push_back(state.velocity);
        }
        recording.frames.push_back(std::move(frame));
    };

    std::vector<Agent> agents;
    std::vector<Group> groups;
    std::vector<Contact> contacts;
    std::uint64_t coordination_count = 0;

    const auto coordinate = [&](std::uint64_t tick) {
        const double time = static_cast<double>(tick) * h;
        agents.clear();
        groups.clear();
        contacts.clear();
        MissionTick record;
        record.physics_tick = tick;
        record.tick = static_cast<flightweave::Tick>(coordination_count);
        record.group.assign(n, no_id);
        record.slot.assign(n, Vec3{});

        for (std::size_t t = 0; t < mission.tracks.size(); ++t) {
            const TrackSpec& track = mission.tracks[t];
            if (!(track.radius > 0)) continue;
            const TrackState& state = tracks[t][static_cast<std::size_t>(tick)];
            Contact contact;
            contact.id = track.contact;
            contact.kind = flightweave::ContactKind::Obstacle;
            contact.position = state.position;
            contact.velocity = state.velocity;
            contact.proxy.radius = track.radius;
            contacts.push_back(contact);
        }
        for (const MissionGroup& spec : mission.groups) {
            Group group;
            group.id = spec.id;
            group.mode = spec.mode;
            group.standoff = spec.standoff;
            group.style = spec.style;
            group.frame.valid = true;
            if (!spec.on_track) {
                group.frame.position = spec.origin;
            } else if (spec.track < mission.tracks.size()) {
                const TrackSpec& track = mission.tracks[spec.track];
                const TrackState& state = tracks[spec.track][static_cast<std::size_t>(tick)];
                if (track.radius > 0) {
                    group.frame.anchor_kind = Entity::Contact;
                    group.frame.anchor = track.contact;
                } else {
                    group.frame.position = state.position;
                    group.frame.velocity = state.velocity;
                }
            }
            groups.push_back(group);
        }
        for (std::size_t i = 0; i < n; ++i) {
            const MissionAgent& spec = mission.agents[i];
            Agent agent;
            agent.id = spec.id;
            agent.state = flightweave::FlightState::Active;
            agent.position = bodies[i].position;
            agent.velocity = bodies[i].velocity;
            agent.orientation = bodies[i].orientation;
            agent.angular_velocity = bodies[i].angular_velocity;
            agent.proxy.radius = spec.radius;
            agent.ability = spec.ability;
            if (const Assignment* assignment = assignment_at(spec, time)) {
                agent.group = assignment->group;
                if (assignment->group != no_id) {
                    agent.has_slot = true;
                    agent.slot = assignment->slot;
                }
                record.group[i] = assignment->group;
                record.slot[i] = assignment->slot;
            }
            if (coordination_count > 0 && has_order[i] != 0) {
                flightweave::Feedback& fb = agent.feedback;
                fb.has_achieved_acceleration = true;
                fb.achieved_acceleration = (bodies[i].velocity - velocity_at_coordination[i]) *
                                           static_cast<double>(mission.coordination_hz);
                if (saturated_since[i] != 0) {
                    fb.status = flightweave::PilotStatus::Saturated;
                } else if (orders[i].kind == OrderKind::Hold) {
                    // Where the point to keep is now, from the order alone.
                    const double age = static_cast<double>(tick - issue_tick[i]) * h;
                    const Vec3 point = orders[i].target_position + orders[i].target_velocity * age +
                                       orders[i].target_acceleration * (age * age / 2.0);
                    const Vec3 held = flightweave::point_position(
                        bodies[i].position, bodies[i].orientation, orders[i].control_point);
                    fb.status = length(point - held) <= orders[i].position_tolerance
                                    ? flightweave::PilotStatus::Arrived
                                    : flightweave::PilotStatus::Tracking;
                } else {
                    fb.status = flightweave::PilotStatus::Tracking;
                }
            }
            agents.push_back(agent);
        }
        if (options.shuffle_seed != 0) {
            std::uint64_t rng = options.shuffle_seed ^ (coordination_count * 0xD1B54A32D192ED03ULL);
            shuffle(agents, rng);
            shuffle(groups, rng);
            shuffle(contacts, rng);
        }

        flightweave::Snapshot snapshot;
        snapshot.clock.tick = record.tick;
        snapshot.clock.dt = cdt;
        snapshot.clock.seed = mission.seed;
        snapshot.agents = agents;
        snapshot.groups = groups;
        snapshot.contacts = contacts;

        const auto started = std::chrono::steady_clock::now();
        record.result = flightweave::step(snapshot, config, *previous, *next, workspace, output);
        recording.step_seconds.push_back(
            std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
        record.committed = record.result.committed;
        if (record.committed) {
            std::swap(previous, next);
            const std::size_t count =
                std::min<std::size_t>(record.result.guidance_count, output.size());
            record.output.assign(output.begin(), output.begin() + static_cast<std::ptrdiff_t>(count));
            record.command_hash = flightweave::hash(
                std::span<const Guidance>(record.output.data(), record.output.size()));
            const auto events = workspace.events();
            record.events.assign(events.begin(), events.end());
            const auto reports = workspace.group_reports();
            record.reports.assign(reports.begin(), reports.end());
            for (std::size_t i = 0; i < n; ++i) {
                if (const Guidance* g = find_order(record, mission.agents[i].id)) {
                    orders[i] = *g;
                    has_order[i] = 1;
                    issue_tick[i] = tick;
                }
            }
        }
        record.memory_hash = flightweave::hash(*previous);
        recording.ticks.push_back(std::move(record));
        for (std::size_t i = 0; i < n; ++i) {
            velocity_at_coordination[i] = bodies[i].velocity;
            saturated_since[i] = 0;
        }
        ++coordination_count;
    };

    push_frame(0, nullptr);
    std::vector<char> saturated(n, 0);
    for (std::uint64_t tick = 0; tick < end_tick; ++tick) {
        if (tick % ratio == 0) coordinate(tick);
        for (std::size_t i = 0; i < n; ++i) {
            PilotInput input;
            input.order = has_order[i] != 0 ? &orders[i] : nullptr;
            input.coordination_dt = cdt;
            input.seconds = static_cast<double>(tick - issue_tick[i]) * h;
            input.dt = h;
            input.ability = mission.agents[i].ability;
            const PilotOutput out = pilots[i]->advance(input, bodies[i]);
            saturated[i] = out.saturated ? 1 : 0;
            if (out.saturated) saturated_since[i] = 1;
        }
        push_frame(tick + 1, &saturated);
    }
    return recording;
}

MissionSummary evaluate_mission(const Mission& mission, const MissionRecording& recording) {
    MissionSummary s;
    s.mission = mission.name;
    s.seed = mission.seed;
    s.physics_hz = recording.physics_hz;
    s.coordination_hz = recording.coordination_hz;
    s.required_gap = mission.min_surface_gap;
    const auto fail = [&s](const char* check, const std::string& detail) {
        if (s.failures.size() < 100) s.failures.push_back({check, detail});
    };
    const std::size_t n = mission.agents.size();
    if (recording.frames.empty() || recording.physics_hz <= 0) {
        fail("continuity", "the recording is empty");
        return s;
    }
    const double hz = static_cast<double>(recording.physics_hz);
    const double h = 1.0 / hz;
    const double cdt = 1.0 / static_cast<double>(recording.coordination_hz);
    s.run_time = recording.frames.back().time;
    s.physics_ticks = recording.frames.back().tick - recording.frames.front().tick;

    // --- continuity and limits
    std::vector<char> jump_reported(n, 0);
    std::vector<char> limit_reported(n, 0);
    for (std::size_t f = 0; f < recording.frames.size(); ++f) {
        const MissionFrame& frame = recording.frames[f];
        if (frame.position.size() != n || frame.velocity.size() != n) {
            fail("continuity", "tick " + std::to_string(frame.tick) + " does not hold every agent");
            return s;
        }
        if (f > 0 && frame.tick != recording.frames[f - 1].tick + 1) {
            fail("continuity", "tick " + std::to_string(frame.tick) + " does not follow tick " +
                                   std::to_string(recording.frames[f - 1].tick));
            return s;
        }
        for (std::size_t i = 0; i < n; ++i) {
            const Id id = mission.agents[i].id;
            if (!flightweave::is_finite(frame.position[i]) ||
                !flightweave::is_finite(frame.velocity[i])) {
                if (jump_reported[i] == 0) {
                    fail("continuity", "agent " + id_text(id) + " has a non-finite state at tick " +
                                           std::to_string(frame.tick));
                    jump_reported[i] = 1;
                }
                continue;
            }
            const double speed = length(frame.velocity[i]);
            if (speed > s.peak_speed) {
                s.peak_speed = speed;
                s.peak_speed_id = id;
            }
            if (frame.saturated[i] != 0) ++s.saturation_ticks;
            if (f == 0) continue;
            const MissionFrame& before = recording.frames[f - 1];
            const double moved = length(frame.position[i] - before.position[i]);
            const double acceleration = length(frame.velocity[i] - before.velocity[i]) * hz;
            s.largest_step = std::max(s.largest_step, moved);
            if (acceleration > s.peak_acceleration) {
                s.peak_acceleration = acceleration;
                s.peak_acceleration_id = id;
                s.peak_acceleration_time = frame.time;
            }
            const double fastest = std::max(speed, length(before.velocity[i]));
            if (jump_reported[i] == 0 && moved > fastest * h * (1.0 + 1e-6) + 1e-9) {
                fail("continuity", "agent " + id_text(id) + " moved " + num(moved, 6) +
                                       " m in one step at tick " + std::to_string(frame.tick) +
                                       ", more than its speed allows (pose jump)");
                jump_reported[i] = 1;
            }
            const flightweave::Ability& ability = mission.agents[i].ability;
            // Speed in its own frame: against the velocity its group's frame had over the
            // step that ended here.
            Vec3 rest{};
            if (const Assignment* assignment = assignment_at(mission.agents[i], before.time)) {
                Vec3 unused{};
                station_of(mission, frame, *assignment, unused, rest, nullptr, &before);
            }
            const double frame_speed = length(frame.velocity[i] - rest);
            if (frame_speed > s.peak_frame_speed) {
                s.peak_frame_speed = frame_speed;
                s.peak_frame_speed_id = id;
            }
            if (limit_reported[i] == 0 && frame_speed > ability.max_speed * (1.0 + 1e-6) + 1e-9) {
                fail("limits", "agent " + id_text(id) + " flew at " + num(frame_speed, 4) +
                                   " m/s relative to its group's frame at t=" + num(frame.time) +
                                   " s (limit " + num(ability.max_speed, 4) + ")");
                limit_reported[i] = 1;
            }
            const double own = std::min(mission.acceleration_limit,
                                        std::max(ability.max_acceleration, ability.max_braking));
            if (limit_reported[i] == 0 && acceleration > own * (1.0 + 1e-6) + 1e-9) {
                fail("limits", "agent " + id_text(id) + " accelerated at " + num(acceleration, 4) +
                                   " m/s^2 at t=" + num(frame.time) + " s (limit " + num(own, 4) +
                                   ")");
                limit_reported[i] = 1;
            }
        }
    }

    // --- clearance, swept over every substep
    for (std::size_t f = 0; f < recording.frames.size(); ++f) {
        const MissionFrame& end = recording.frames[f];
        const MissionFrame& begin = recording.frames[f == 0 ? 0 : f - 1];
        const double step = f == 0 ? 0.0 : end.time - begin.time;
        for (std::size_t i = 0; i < n; ++i) {
            const Assignment* own = assignment_at(mission.agents[i], begin.time);
            for (std::size_t j = i + 1; j < n; ++j) {
                const SweptDistance swept = swept_min_distance(
                    begin.position[i] - begin.position[j], begin.velocity[i] - begin.velocity[j],
                    end.position[i] - end.position[j], end.velocity[i] - end.velocity[j], step);
                const double gap =
                    swept.distance - mission.agents[i].radius - mission.agents[j].radius;
                const double time = begin.time + swept.fraction * step;
                const Assignment* other = assignment_at(mission.agents[j], begin.time);
                const bool same = own != nullptr && other != nullptr && own->group == other->group;
                consider(s.min_gap, gap, mission.agents[i].id, BodyKind::Agent,
                         mission.agents[j].id, end.tick, time);
                consider(same ? s.min_gap_same : s.min_gap_cross, gap, mission.agents[i].id,
                         BodyKind::Agent, mission.agents[j].id, end.tick, time);
            }
            for (std::size_t t = 0; t < mission.tracks.size(); ++t) {
                const TrackSpec& track = mission.tracks[t];
                if (!(track.radius > 0)) continue;
                // The vessel keeps the velocity of the begin frame over the substep.
                const Vec3 v = begin.track_velocity[t];
                const SweptDistance swept = swept_min_distance(
                    begin.position[i] - begin.track_position[t], begin.velocity[i] - v,
                    end.position[i] - end.track_position[t], end.velocity[i] - v, step);
                const double gap = swept.distance - mission.agents[i].radius - track.radius;
                const double time = begin.time + swept.fraction * step;
                consider(s.min_gap, gap, mission.agents[i].id, BodyKind::Obstacle, track.contact,
                         end.tick, time);
                consider(s.min_gap_vessel, gap, mission.agents[i].id, BodyKind::Obstacle,
                         track.contact, end.tick, time);
            }
        }
    }
    const std::pair<const GapRecord*, const char*> kinds[3] = {
        {&s.min_gap_same, "within a group"},
        {&s.min_gap_cross, "between groups"},
        {&s.min_gap_vessel, "to a vessel"}};
    for (const auto& [record, name] : kinds) {
        if (record->gap < mission.min_surface_gap) {
            fail("clearance", std::string("swept gap ") + name + " " +
                                  gap_text(*record, record == &s.min_gap_vessel ? "vessel" : nullptr) +
                                  " is below the required " + num(mission.min_surface_gap) + " m");
        }
    }

    // --- orders, ids and membership
    bool order_failure = false;
    const auto order_fail = [&](const std::string& detail) {
        if (!order_failure) fail("orders", detail);
        order_failure = true;
    };
    std::uint64_t commands = 0xCBF29CE484222325ULL;
    std::vector<Id> last_group(n, no_id);
    std::vector<Vec3> last_slot(n);
    for (std::size_t k = 0; k < recording.ticks.size(); ++k) {
        const MissionTick& tick = recording.ticks[k];
        const double time = static_cast<double>(tick.physics_tick) * h;
        ++s.coordination_ticks;
        commands = (commands ^ tick.command_hash) * 0x100000001B3ULL;
        if (!tick.committed) {
            ++s.rejected_ticks;
            order_fail("coordination tick " + std::to_string(tick.tick) + " was rejected: " +
                       flightweave::describe(tick.result.status) + ", " +
                       flightweave::describe(tick.result.problem));
            continue;
        }
        s.orders_expected += n;
        if (tick.output.size() != n) {
            order_fail("coordination tick " + std::to_string(tick.tick) + " returned " +
                       std::to_string(tick.output.size()) + " orders for " + std::to_string(n) +
                       " agents");
        }
        for (std::size_t o = 1; o < tick.output.size(); ++o) {
            if (!(tick.output[o - 1].id < tick.output[o].id)) {
                order_fail("coordination tick " + std::to_string(tick.tick) +
                           ": the orders are not in ascending id, or an id is there twice");
                break;
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            const MissionAgent& spec = mission.agents[i];
            std::uint32_t count = 0;
            const Guidance* g = nullptr;
            for (const Guidance& candidate : tick.output) {
                if (candidate.id == spec.id) {
                    ++count;
                    g = &candidate;
                }
            }
            s.orders_received += count;
            if (count != 1) {
                order_fail("coordination tick " + std::to_string(tick.tick) + " gave agent " +
                           id_text(spec.id) + " " + std::to_string(count) + " orders");
                continue;
            }
            const std::size_t status = static_cast<std::size_t>(g->status);
            if (status < status_count) ++s.status_counts[status];
            if (g->host_assist) ++s.host_assist_ticks;
            if (g->status == Status::Blocked) s.blocked_time += cdt;
            if (g->status == Status::Waiting) s.waiting_time += cdt;
            if (g->kind == OrderKind::None) {
                order_fail("coordination tick " + std::to_string(tick.tick) + ": active agent " +
                           id_text(spec.id) + " received OrderKind::None");
            }
            if (g->group != tick.group[i]) {
                order_fail("coordination tick " + std::to_string(tick.tick) + ": the order of agent " +
                           id_text(spec.id) + " names group " + id_text(g->group) +
                           ", the snapshot gave it group " + id_text(tick.group[i]));
            }
            const double cap_limit = std::max(spec.ability.max_acceleration, spec.ability.max_braking);
            if (!order_is_finite(*g) || length(g->acceleration) > g->acceleration_cap * (1.0 + 1e-9) ||
                g->acceleration_cap > cap_limit * (1.0 + 1e-9)) {
                order_fail("coordination tick " + std::to_string(tick.tick) + ": the order of agent " +
                           id_text(spec.id) + " is not finite and within its caps");
            }
            if (g->limiting_kind == Entity::Agent) {
                const std::size_t other = find_agent(mission, g->limiting_id);
                if (other != n && tick.group[other] != tick.group[i]) {
                    ++s.cross_group_limited;
                    if (std::find(s.cross_group_limiters.begin(), s.cross_group_limiters.end(),
                                  g->limiting_id) == s.cross_group_limiters.end()) {
                        s.cross_group_limiters.push_back(g->limiting_id);
                    }
                }
            }
        }

        // Membership: what the host's plan changed at this tick, in ascending id, against
        // what the library reported.
        std::vector<Event> expected;
        std::vector<std::size_t> by_id(n);
        for (std::size_t i = 0; i < n; ++i) by_id[i] = i;
        std::sort(by_id.begin(), by_id.end(), [&](std::size_t a, std::size_t b) {
            return mission.agents[a].id < mission.agents[b].id;
        });
        std::vector<Id> gained;
        std::vector<Id> lost;
        for (const std::size_t i : by_id) {
            const Id id = mission.agents[i].id;
            const Id now = tick.group[i];
            if (k == 0) {
                expected.push_back({EventKind::Appeared, id, no_id, no_id});
                if (now != no_id) expected.push_back({EventKind::Joined, id, no_id, now});
                continue;
            }
            const Id before = last_group[i];
            if (before != now) {
                const EventKind kind = before == no_id ? EventKind::Joined
                                       : now == no_id  ? EventKind::Left
                                                       : EventKind::Moved;
                expected.push_back({kind, id, before, now});
                s.changes.push_back({tick.tick, time, id, before, now});
                if (now != no_id) gained.push_back(now);
                if (before != no_id) lost.push_back(before);
            }
            if (before != now || !(last_slot[i] == tick.slot[i])) ++s.slot_changes;
        }
        for (const Id group : gained) {
            if (std::find(lost.begin(), lost.end(), group) != lost.end()) {
                ++s.same_tick_swaps;
                break;
            }
        }
        std::vector<Event> reported;
        for (const Event& event : tick.events) {
            if (event.kind != EventKind::Retargeted) reported.push_back(event);
        }
        if (!(reported == expected)) {
            std::string text = "coordination tick " + std::to_string(tick.tick) + " (t=" + num(time) +
                               " s): the plan changed";
            for (const Event& e : expected) {
                text += std::string(" [") + event_name(e.kind) + " " + id_text(e.agent) + " " +
                        id_text(e.from_group) + "->" + id_text(e.to_group) + "]";
            }
            text += ", the library reported";
            for (const Event& e : reported) {
                text += std::string(" [") + event_name(e.kind) + " " + id_text(e.agent) + " " +
                        id_text(e.from_group) + "->" + id_text(e.to_group) + "]";
            }
            fail("membership", text);
        }
        // An agent the change did not touch keeps the Hold it had.
        if (k > 0 && !expected.empty() && recording.ticks[k - 1].committed) {
            for (std::size_t i = 0; i < n; ++i) {
                if (last_group[i] != tick.group[i] || !(last_slot[i] == tick.slot[i])) continue;
                const Guidance* before = find_order(recording.ticks[k - 1], mission.agents[i].id);
                const Guidance* now = find_order(tick, mission.agents[i].id);
                if (before == nullptr || now == nullptr || before->kind != OrderKind::Hold) continue;
                if (now->kind != OrderKind::Hold || !(now->target_offset == before->target_offset) ||
                    now->group != before->group) {
                    fail("membership",
                         "agent " + id_text(mission.agents[i].id) + " was holding its station and " +
                             "was not part of the change at t=" + num(time) + " s, but its order became " +
                             flightweave::describe(now->kind));
                }
            }
        }
        last_group = tick.group;
        last_slot = tick.slot;
    }
    s.commands_hash = commands;
    if (!recording.ticks.empty()) s.final_memory_hash = recording.ticks.back().memory_hash;
    if (s.orders_received != s.orders_expected) {
        order_fail(std::to_string(s.orders_received) + " orders for " +
                   std::to_string(s.orders_expected) + " agent-ticks");
    }

    // --- stations
    for (const StationCheck& check : mission.checks) {
        StationOutcome outcome;
        outcome.check = check;
        const std::size_t i = find_agent(mission, check.agent);
        if (i == n) continue;
        const std::size_t f = std::min<std::size_t>(
            recording.frames.size() - 1,
            static_cast<std::size_t>(std::llround(std::max(check.time, 0.0) * hz)));
        // The assignment in force over the step that ends at the check time.
        const double before_check = std::max(0.0, recording.frames[f].time - h / 2.0);
        const Assignment* assignment = assignment_at(mission.agents[i], before_check);
        Vec3 station{};
        Vec3 station_velocity{};
        const MissionGroup* group = nullptr;
        const auto before = [&recording](std::size_t index) {
            return &recording.frames[index == 0 ? 0 : index - 1];
        };
        if (assignment == nullptr || !station_of(mission, recording.frames[f], *assignment, station,
                                                 station_velocity, &group, before(f))) {
            fail("stations", check.label + ": agent " + id_text(check.agent) + " has no station");
            s.stations.push_back(outcome);
            continue;
        }
        outcome.group = assignment->group;
        outcome.position_error = length(recording.frames[f].position[i] - station);
        outcome.relative_speed = length(recording.frames[f].velocity[i] - station_velocity);
        outcome.absolute_speed = length(recording.frames[f].velocity[i]);
        std::size_t back = f;
        while (true) {
            const MissionFrame& frame = recording.frames[back];
            const Assignment* then =
                assignment_at(mission.agents[i], std::max(0.0, frame.time - h / 2.0));
            Vec3 p{};
            Vec3 v{};
            if (then == nullptr || then->group != assignment->group || !(then->slot == assignment->slot) ||
                !station_of(mission, frame, *then, p, v, nullptr, before(back)) ||
                length(frame.position[i] - p) > mission.station.position_tolerance ||
                !(length(frame.velocity[i] - v) < mission.station.speed_tolerance)) {
                break;
            }
            outcome.held_for = recording.frames[f].time - frame.time;
            if (back == 0) break;
            --back;
        }
        const bool inside = outcome.position_error <= mission.station.position_tolerance &&
                            outcome.relative_speed < mission.station.speed_tolerance;
        // A station the mission starts on has only been held since t = 0.
        const double needed = std::min(mission.station.hold, recording.frames[f].time);
        outcome.on_station = inside && outcome.held_for >= needed - 1e-9;
        if (const MissionTick* tick = f > 0 ? tick_at(recording, recording.frames[f - 1].tick) : nullptr) {
            if (const Guidance* g = find_order(*tick, check.agent)) {
                // The track's velocity when that order was issued.
                Vec3 p{};
                Vec3 v{};
                const std::size_t issued =
                    static_cast<std::size_t>(tick->physics_tick - recording.frames.front().tick);
                if (issued < recording.frames.size()) {
                    station_of(mission, recording.frames[issued], *assignment, p, v);
                }
                outcome.order = g->kind;
                outcome.anchor_kind = g->anchor_kind;
                outcome.anchor = g->anchor;
                outcome.order_velocity_error = length(g->target_velocity - v);
                outcome.rest_velocity_error = length(g->rest_velocity - v);
            }
        }
        const std::string who = check.label + ": agent " + id_text(check.agent);
        if (!outcome.on_station) {
            fail("stations", who + " is " + num(outcome.position_error) + " m from its station at " +
                                 num(outcome.relative_speed) + " m/s relative to it (held for " +
                                 num(outcome.held_for) + " s)");
        } else {
            if (outcome.order != OrderKind::Hold) {
                fail("stations", who + " is on station but its order is " +
                                     flightweave::describe(outcome.order) + ", not a Hold");
            }
            if (group != nullptr && group->on_track && group->track < mission.tracks.size() &&
                mission.tracks[group->track].radius > 0 &&
                (outcome.anchor_kind != Entity::Contact ||
                 outcome.anchor != mission.tracks[group->track].contact)) {
                fail("stations", who + ": its order is not anchored to vessel " +
                                     id_text(mission.tracks[group->track].contact));
            }
            if (outcome.order_velocity_error > 1e-9 || outcome.rest_velocity_error > 1e-9) {
                fail("stations", who + ": its order holds at a velocity " +
                                     num(outcome.order_velocity_error, 6) + " m/s from its frame's, rest velocity " +
                                     num(outcome.rest_velocity_error, 6) + " m/s from it");
            }
        }
        s.stations.push_back(outcome);
    }

    // --- what a change of a track's velocity did to the stations on it
    for (std::size_t t = 0; t < mission.tracks.size(); ++t) {
        const TrackSpec& track = mission.tracks[t];
        for (std::size_t leg = 1; leg < track.legs.size(); ++leg) {
            // The first frame whose following step has the new velocity.
            std::size_t at = recording.frames.size();
            for (std::size_t f = 1; f < recording.frames.size(); ++f) {
                if (recording.frames[f].time + 1e-9 >= track.legs[leg].from) {
                    at = f;
                    break;
                }
            }
            if (at >= recording.frames.size()) continue;
            TrackChangeOutcome outcome;
            outcome.track = track.name;
            outcome.time = recording.frames[at].time;
            outcome.step = length(track.legs[leg].velocity - track.legs[leg - 1].velocity);
            outcome.regained = true;
            for (std::size_t i = 0; i < n; ++i) {
                const Assignment* assignment = assignment_at(mission.agents[i], outcome.time - h / 2.0);
                const MissionGroup* group =
                    assignment != nullptr ? find_group(mission, assignment->group) : nullptr;
                if (group == nullptr || !group->on_track || group->track != t) continue;
                const auto error_at = [&](std::size_t f, double& speed) {
                    Vec3 p{};
                    Vec3 v{};
                    station_of(mission, recording.frames[f], *assignment, p, v, nullptr,
                               &recording.frames[f - 1]);
                    speed = length(recording.frames[f].velocity[i] - v);
                    return length(recording.frames[f].position[i] - p);
                };
                double speed = 0;
                if (error_at(at, speed) > mission.station.position_tolerance ||
                    !(speed < mission.station.speed_tolerance)) {
                    continue;  // it was not on station when the track changed
                }
                ++outcome.agents;
                bool back = false;
                std::size_t last_outside = at;
                for (std::size_t f = at + 1; f < recording.frames.size(); ++f) {
                    const Assignment* then =
                        assignment_at(mission.agents[i], recording.frames[f].time - h / 2.0);
                    if (then != assignment) break;
                    const double error = error_at(f, speed);
                    if (error > outcome.largest_error) {
                        outcome.largest_error = error;
                        outcome.largest_error_id = mission.agents[i].id;
                    }
                    back = error <= mission.station.position_tolerance &&
                           speed < mission.station.speed_tolerance;
                    if (!back) last_outside = f;
                }
                outcome.regained_after = std::max(
                    outcome.regained_after, recording.frames[last_outside].time - outcome.time);
                if (!back) {
                    outcome.regained = false;
                    fail("stations", "agent " + id_text(mission.agents[i].id) +
                                         " did not regain its station after " + track.name +
                                         " changed its velocity at t=" + num(outcome.time) + " s");
                }
            }
            s.track_changes.push_back(outcome);
        }
    }

    if (s.status_counts[static_cast<std::size_t>(Status::UnavoidableConflict)] > 0) {
        s.notes.push_back(
            std::to_string(s.status_counts[static_cast<std::size_t>(Status::UnavoidableConflict)]) +
            " agent-ticks reported UnavoidableConflict");
    }
    return s;
}

std::string format_mission_summary(const MissionSummary& s) {
    std::ostringstream out;
    out << "mission         " << s.mission << "\n";
    out << "seed            " << s.seed << "    physics " << s.physics_hz << " Hz, coordination "
        << s.coordination_hz << " Hz\n";
    out << "run time        " << num(s.run_time) << " s simulated (" << s.physics_ticks
        << " physics ticks, " << s.coordination_ticks << " coordination ticks, " << s.rejected_ticks
        << " rejected)\n";
    out << "min swept gap   " << gap_text(s.min_gap, s.min_gap.other_kind == BodyKind::Obstacle ? "vessel" : nullptr)
        << "; required " << num(s.required_gap) << " m\n";
    out << "  same group    " << gap_text(s.min_gap_same) << "\n";
    out << "  cross group   " << gap_text(s.min_gap_cross) << "\n";
    out << "  vessel        " << gap_text(s.min_gap_vessel, "vessel") << "\n";
    out << "orders          " << s.orders_received << " for " << s.orders_expected
        << " agent-ticks (one per active agent per committed tick)\n";
    out << "cross-group     an agent of another group named as the limiter on "
        << s.cross_group_limited << " agent-ticks (";
    for (std::size_t i = 0; i < s.cross_group_limiters.size(); ++i) {
        out << (i == 0 ? "" : ", ") << s.cross_group_limiters[i];
    }
    out << ")\n";
    out << "membership      " << s.changes.size() << " changes, all reported as planned; "
        << s.same_tick_swaps << " tick(s) with a join and a leave of one group\n";
    for (const MembershipChange& change : s.changes) {
        out << "  t=" << num(change.time, 2) << " s  tick " << change.tick << "  agent " << change.agent
            << "  group " << id_text(change.from) << " -> " << id_text(change.to) << "\n";
    }
    out << "stations        label / agent / group / position error m / speed relative to the frame "
           "m/s / speed in the reference frame m/s / held s / order\n";
    for (const StationOutcome& o : s.stations) {
        char line[240];
        std::snprintf(line, sizeof(line), "  %-28s %-4s %-3s %7.4f  %7.4f  %7.4f  %6.2f  %s%s\n",
                      o.check.label.c_str(), id_text(o.check.agent).c_str(), id_text(o.group).c_str(),
                      o.position_error, o.relative_speed, o.absolute_speed, o.held_for,
                      flightweave::describe(o.order), o.on_station ? "" : "  NOT ON STATION");
        out << line;
    }
    {
        // Arrival, as the school summaries give it: of the agents with a station check, how
        // many are on the last station checked for them, and when the last of them got there.
        std::vector<const StationOutcome*> last;
        for (const StationOutcome& o : s.stations) {
            bool known = false;
            for (const StationOutcome*& kept : last) {
                if (kept->check.agent == o.check.agent) {
                    known = true;
                    if (o.check.time >= kept->check.time) kept = &o;
                }
            }
            if (!known) last.push_back(&o);
        }
        std::size_t on_station = 0;
        double latest = 0;
        for (const StationOutcome* o : last) {
            if (!o->on_station) continue;
            ++on_station;
            latest = std::max(latest, o->check.time - o->held_for);
        }
        out << "arrived         " << on_station << " of " << last.size()
            << " on their final stations";
        if (on_station > 0) out << ", last at " << num(latest) << " s";
        out << "\n";
    }
    for (const TrackChangeOutcome& c : s.track_changes) {
        out << "track change    " << c.track << " changed its velocity by " << num(c.step) << " m/s at t="
            << num(c.time) << " s with " << c.agents << " agents on station: furthest off "
            << num(c.largest_error) << " m (agent " << id_text(c.largest_error_id) << "), "
            << (c.regained ? "all back on station after " : "NOT all back; last outside after ")
            << num(c.regained_after) << " s\n";
    }
    out << "peak speed      " << num(s.peak_speed, 4) << " m/s in the reference frame (agent "
        << id_text(s.peak_speed_id) << "); " << num(s.peak_frame_speed, 4)
        << " m/s relative to its own group's frame (agent " << id_text(s.peak_frame_speed_id) << ")\n";
    out << "peak accel      " << num(s.peak_acceleration, 4) << " m/s^2 (agent "
        << id_text(s.peak_acceleration_id) << ", t=" << num(s.peak_acceleration_time) << " s)\n";
    out << "largest step    " << num(s.largest_step, 4) << " m in one physics step\n";
    out << "saturation      " << s.saturation_ticks << " agent physics ticks\n";
    out << "blocked time    " << num(s.blocked_time) << " agent-s; waiting " << num(s.waiting_time)
        << " agent-s; host assist asked on " << s.host_assist_ticks << " agent-ticks\n";
    out << "slot changes    " << s.slot_changes << " (stations reassigned by the host's plan)\n";
    out << "status counts  ";
    for (std::size_t i = 0; i < status_count; ++i) {
        if (s.status_counts[i] == 0) continue;
        out << " " << flightweave::describe(static_cast<Status>(i)) << "=" << s.status_counts[i];
    }
    out << "\n";
    out << "state hash      " << hex(s.final_memory_hash) << " (Memory), commands "
        << hex(s.commands_hash) << "\n";
    for (const std::string& note : s.notes) out << "note            " << note << "\n";
    for (const Failure& failure : s.failures) {
        out << "FAILED          [" << failure.check << "] " << failure.detail << "\n";
    }
    out << "result          " << (s.passed() ? "PASS" : "FAIL") << "\n";
    return out.str();
}

MissionDivergence first_divergence(const MissionRecording& a, const MissionRecording& b) {
    MissionDivergence result;
    const std::size_t count = std::min(a.ticks.size(), b.ticks.size());
    for (std::size_t k = 0; k < count; ++k) {
        ++result.compared;
        if (a.ticks[k].command_hash != b.ticks[k].command_hash ||
            a.ticks[k].memory_hash != b.ticks[k].memory_hash ||
            a.ticks[k].committed != b.ticks[k].committed) {
            result.diverged = true;
            result.tick = a.ticks[k].tick;
            return result;
        }
    }
    if (a.ticks.size() != b.ticks.size()) {
        result.diverged = true;
        result.tick = static_cast<flightweave::Tick>(count);
    }
    return result;
}

GapRecord cross_sweep(const Mission& mission_a, const MissionRecording& a,
                      const Mission& mission_b, const MissionRecording& b) {
    GapRecord record;
    const std::size_t frames = std::min(a.frames.size(), b.frames.size());
    for (std::size_t f = 1; f < frames; ++f) {
        const double step = a.frames[f].time - a.frames[f - 1].time;
        for (std::size_t i = 0; i < mission_a.agents.size(); ++i) {
            for (std::size_t j = 0; j < mission_b.agents.size(); ++j) {
                const SweptDistance swept = swept_min_distance(
                    a.frames[f - 1].position[i] - b.frames[f - 1].position[j],
                    a.frames[f - 1].velocity[i] - b.frames[f - 1].velocity[j],
                    a.frames[f].position[i] - b.frames[f].position[j],
                    a.frames[f].velocity[i] - b.frames[f].velocity[j], step);
                consider(record,
                         swept.distance - mission_a.agents[i].radius - mission_b.agents[j].radius,
                         mission_a.agents[i].id, BodyKind::Agent, mission_b.agents[j].id,
                         a.frames[f].tick, a.frames[f - 1].time + swept.fraction * step);
            }
        }
    }
    return record;
}

GapRecord min_gap_between(const Mission& mission, const MissionRecording& recording,
                          bool (*a)(Id), bool (*b)(Id)) {
    GapRecord record;
    for (std::size_t f = 1; f < recording.frames.size(); ++f) {
        const MissionFrame& begin = recording.frames[f - 1];
        const MissionFrame& end = recording.frames[f];
        const double step = end.time - begin.time;
        for (std::size_t i = 0; i < mission.agents.size(); ++i) {
            if (!a(mission.agents[i].id)) continue;
            for (std::size_t j = 0; j < mission.agents.size(); ++j) {
                if (j == i || !b(mission.agents[j].id)) continue;
                const SweptDistance swept = swept_min_distance(
                    begin.position[i] - begin.position[j], begin.velocity[i] - begin.velocity[j],
                    end.position[i] - end.position[j], end.velocity[i] - end.velocity[j], step);
                consider(record,
                         swept.distance - mission.agents[i].radius - mission.agents[j].radius,
                         mission.agents[i].id, BodyKind::Agent, mission.agents[j].id, end.tick,
                         begin.time + swept.fraction * step);
            }
        }
    }
    return record;
}

Mission mission_subset(const Mission& mission, bool (*keep)(Id)) {
    Mission subset = mission;
    subset.agents.clear();
    subset.checks.clear();
    for (const MissionAgent& agent : mission.agents) {
        if (keep(agent.id)) subset.agents.push_back(agent);
    }
    for (const StationCheck& check : mission.checks) {
        if (keep(check.agent)) subset.checks.push_back(check);
    }
    return subset;
}

bool write_mission_trace(const std::string& path, const Mission& mission,
                         const MissionRecording& recording, std::uint32_t every,
                         std::size_t relative_to) {
    std::ofstream out(path);
    if (!out) return false;
    out << "tick,time,kind,id,group,phase,x,y,z,vx,vy,vz,order,ref_vx,ref_vy,ref_vz,ax,ay,az,"
           "status,reason,limit_kind,limit_id,closest_gap,closest_kind,closest_id,saturated,"
           "radius,finish_x,finish_y,finish_z\n";
    const std::size_t n = mission.agents.size();
    const bool relative = relative_to < mission.tracks.size();
    const double hz = static_cast<double>(recording.physics_hz);
    if (every == 0) every = 1;
    char buffer[512];
    for (std::size_t f = 0; f < recording.frames.size(); ++f) {
        const MissionFrame& frame = recording.frames[f];
        if (frame.tick % every != 0 && f + 1 != recording.frames.size()) continue;
        const Vec3 origin = relative ? frame.track_position[relative_to] : Vec3{};
        const Vec3 drift = relative ? frame.track_velocity[relative_to] : Vec3{};
        for (std::size_t t = 0; t < mission.tracks.size(); ++t) {
            const Vec3 p = frame.track_position[t] - origin;
            const Vec3 v = frame.track_velocity[t] - drift;
            std::snprintf(buffer, sizeof(buffer),
                          "%llu,%.6f,vessel,%llu,,,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,,,,,,,,,,,,,,,,%.6f,,,\n",
                          static_cast<unsigned long long>(frame.tick), frame.time,
                          static_cast<unsigned long long>(mission.tracks[t].contact), p.x, p.y, p.z,
                          v.x, v.y, v.z, mission.tracks[t].radius);
            out << buffer;
        }
        const MissionTick* tick = tick_at(recording, f > 0 ? recording.frames[f - 1].tick : 0);
        const MissionFrame& begin = recording.frames[f == 0 ? 0 : f - 1];
        const double step = f == 0 ? 0.0 : frame.time - begin.time;
        for (std::size_t i = 0; i < n; ++i) {
            const MissionAgent& spec = mission.agents[i];
            const Vec3 p = frame.position[i] - origin;
            const Vec3 v = frame.velocity[i] - drift;
            const Vec3 a = f == 0 ? Vec3{} : (frame.velocity[i] - begin.velocity[i]) * hz;
            // Nearest body over the substep, by the same sweep the evaluation uses.
            double nearest = flightweave::infinity;
            std::string nearest_kind;
            Id nearest_id = no_id;
            for (std::size_t j = 0; j < n; ++j) {
                if (j == i) continue;
                const SweptDistance swept = swept_min_distance(
                    begin.position[i] - begin.position[j], begin.velocity[i] - begin.velocity[j],
                    frame.position[i] - frame.position[j], frame.velocity[i] - frame.velocity[j], step);
                const double gap = swept.distance - spec.radius - mission.agents[j].radius;
                if (gap < nearest) {
                    nearest = gap;
                    nearest_kind = "agent";
                    nearest_id = mission.agents[j].id;
                }
            }
            for (std::size_t t = 0; t < mission.tracks.size(); ++t) {
                if (!(mission.tracks[t].radius > 0)) continue;
                const Vec3 tv = begin.track_velocity[t];
                const SweptDistance swept = swept_min_distance(
                    begin.position[i] - begin.track_position[t], begin.velocity[i] - tv,
                    frame.position[i] - frame.track_position[t], frame.velocity[i] - tv, step);
                const double gap = swept.distance - spec.radius - mission.tracks[t].radius;
                if (gap < nearest) {
                    nearest = gap;
                    nearest_kind = "vessel";
                    nearest_id = mission.tracks[t].contact;
                }
            }
            const Assignment* assignment =
                assignment_at(spec, std::max(0.0, frame.time - 0.5 / hz));
            Vec3 station{};
            Vec3 station_velocity{};
            const bool has_station = assignment != nullptr &&
                                     station_of(mission, frame, *assignment, station, station_velocity);
            const Guidance* g = tick != nullptr ? find_order(*tick, spec.id) : nullptr;
            const auto entity = [](Entity kind) {
                return kind == Entity::Agent ? "agent" : kind == Entity::Contact ? "contact" : "";
            };
            std::snprintf(buffer, sizeof(buffer),
                          "%llu,%.6f,agent,%llu,%s,%s,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s,,,,%.6f,%.6f,%.6f,"
                          "%s,%s,%s,%s,%.6f,%s,%s,%d,%.6f,",
                          static_cast<unsigned long long>(frame.tick), frame.time,
                          static_cast<unsigned long long>(spec.id),
                          assignment != nullptr ? id_text(assignment->group).c_str() : "",
                          g != nullptr ? flightweave::describe(g->phase) : "", p.x, p.y, p.z, v.x, v.y,
                          v.z, g != nullptr ? flightweave::describe(g->kind) : "", a.x, a.y, a.z,
                          g != nullptr ? flightweave::describe(g->status) : "",
                          g != nullptr ? flightweave::describe(g->reason) : "",
                          g != nullptr ? entity(g->limiting_kind) : "",
                          g != nullptr && g->limiting_id != no_id ? id_text(g->limiting_id).c_str() : "",
                          nearest, nearest_kind.c_str(), id_text(nearest_id).c_str(),
                          frame.saturated[i] != 0 ? 1 : 0, spec.radius);
            out << buffer;
            if (has_station) {
                const Vec3 s = station - origin;
                std::snprintf(buffer, sizeof(buffer), "%.6f,%.6f,%.6f\n", s.x, s.y, s.z);
                out << buffer;
            } else {
                out << ",,\n";
            }
        }
    }
    out.flush();
    return static_cast<bool>(out);
}

// --- A04 ---------------------------------------------------------------------------------

bool a04_is_escort(Id id) { return id >= 201 && id <= 206; }
bool a04_is_second_swarm(Id id) { return id >= 301 && id <= 306; }

Mission a04_mission() {
    Mission m;
    m.name = "A04 membership and moving home";
    m.seed = 47031;
    m.duration = 120.0;

    // The leader keeps its velocity throughout: its "current track" at the recall is 390 m
    // from where the escorts left it.
    TrackSpec leader;
    leader.name = "leader";
    leader.contact = 900;
    leader.radius = 8.0;
    leader.start = {0, 0, 0};
    leader.legs = {{0.0, {6, 0, 0}}};
    // The target is under way elsewhere and changes its velocity at 45 s.
    TrackSpec target;
    target.name = "target";
    target.contact = 901;
    target.radius = 6.0;
    target.start = {160, 140, 40};
    target.legs = {{0.0, {5, 1, 0}}, {45.0, {7.5, -1, 0.8}}};
    m.tracks = {leader, target};

    const Id on_leader = 10;
    const Id on_target = 20;
    const Id second = 30;
    MissionGroup escort;
    escort.id = on_leader;
    escort.mode = flightweave::GroupMode::Escort;
    escort.track = 0;
    escort.standoff = 30.0;
    MissionGroup detached = escort;
    detached.id = on_target;
    detached.track = 1;
    detached.standoff = 28.0;
    MissionGroup swarm;
    swarm.id = second;
    swarm.mode = flightweave::GroupMode::School;
    swarm.on_track = false;
    swarm.origin = {-80, 18, 6};
    m.groups = {escort, detached, swarm};

    flightweave::Ability ability;
    ability.max_speed = 14.0;
    ability.max_acceleration = 2.0;
    ability.max_braking = 2.0;

    const double split = 5.0;
    const double swap = 20.0;
    const double recall = 65.0;
    const Vec3 home[6] = {{0, 30, 0}, {0, -30, 0}, {30, 0, 0}, {-30, 0, 0}, {0, 0, 30}, {0, 0, -30}};
    const Vec3 away[6] = {{}, {}, {28, 0, 0}, {-28, 0, 0}, {0, 0, 28}, {0, 0, -28}};
    for (int k = 0; k < 6; ++k) {
        MissionAgent agent;
        agent.id = static_cast<Id>(201 + k);
        agent.start = leader.start + home[k];
        agent.start_velocity = leader.legs[0].velocity;
        agent.radius = 3.3;
        agent.ability = ability;
        agent.plan.push_back({0.0, on_leader, home[k]});
        if (k >= 2) agent.plan.push_back({split, on_target, away[k]});
        m.agents.push_back(agent);
    }
    // 202 and 203 change places in one tick: 202 leaves the leader's group for the target's,
    // 203 the reverse, each to the station the other had.
    m.agents[1].plan.push_back({swap, on_target, away[2]});
    m.agents[2].plan.push_back({swap, on_leader, home[1]});
    // The recall: whoever is with the target returns to the leader. 202 takes the home 203
    // gave up.
    m.agents[1].plan.push_back({recall, on_leader, home[2]});
    for (int k = 3; k < 6; ++k) m.agents[static_cast<std::size_t>(k)].plan.push_back({recall, on_leader, home[k]});

    // The second swarm: a block of 3 x 2 at 12 m, from rest, 600 m along -X on a line that
    // runs through the leader's formation.
    int index = 0;
    for (int row = 0; row < 3; ++row) {
        for (int layer = 0; layer < 2; ++layer) {
            MissionAgent agent;
            agent.id = static_cast<Id>(301 + index++);
            const Vec3 offset{0, 12.0 * (row - 1), 12.0 * layer - 6.0};
            agent.start = Vec3{520, 18, 6} + offset;
            agent.radius = 3.3;
            agent.ability = ability;
            agent.plan.push_back({0.0, second, offset});
            m.agents.push_back(agent);
        }
    }

    const auto check = [&m](const char* label, double time, Id agent) {
        m.checks.push_back({label, time, agent});
    };
    for (Id id = 201; id <= 206; ++id) check("before the split", split, id);
    check("stayed through the split", swap, 201);
    check("stayed through the split", swap, 202);
    check("before the target turns", 45.0, 201);
    for (Id id = 204; id <= 206; ++id) check("before the target turns", 45.0, id);
    check("before the recall", recall, 201);
    check("before the recall", recall, 203);
    check("before the recall", recall, 202);
    for (Id id = 204; id <= 206; ++id) check("before the recall", recall, id);
    for (Id id = 201; id <= 206; ++id) check("home, at the end", m.duration, id);
    for (Id id = 301; id <= 306; ++id) check("second swarm berthed", m.duration, id);
    return m;
}

}  // namespace fwhost
