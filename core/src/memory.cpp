// Module "memory": the functions of flightweave/memory.h: equality, rebase and the canonical
// state hash.
#include "flightweave/memory.h"

#include <cstddef>

#include "hashing.h"

namespace flightweave {

bool operator==(const Memory& a, const Memory& b) {
    if (a.version != b.version || a.started != b.started || a.tick != b.tick || a.dt != b.dt ||
        a.seed != b.seed || a.frame_revision != b.frame_revision ||
        a.agent_count != b.agent_count || a.group_count != b.group_count ||
        a.dock_count != b.dock_count) {
        return false;
    }
    if (a.agent_count > max_agents || a.group_count > max_groups || a.dock_count > max_agents) {
        return false;  // not a state this library wrote
    }
    for (std::size_t i = 0; i < a.agent_count; ++i) {
        if (!(a.agents[i] == b.agents[i])) return false;
    }
    for (std::size_t i = 0; i < a.group_count; ++i) {
        if (!(a.groups[i] == b.groups[i])) return false;
    }
    for (std::size_t i = 0; i < a.dock_count; ++i) {
        if (!(a.docks[i] == b.docks[i])) return false;
    }
    return true;
}

// Subtracts shift.translation from every planned_position and shift.velocity from every
// rest_velocity, planned_velocity and intent_velocity of the agents in use, then sets
// frame_revision = shift.new_revision. The same for the remembered pose of a socket's owner
// (owner_position, owner_velocity) of the docks in use. Nothing else in Memory depends on the frame:
// accelerations, the lateral axis, the detour normal and passing sides are directions,
// which a translating (non-rotating) frame change leaves alone, and the virtual slot is in
// frame axes.
void rebase(Memory& memory, const FrameShift& shift) {
    const std::size_t count = memory.agent_count < max_agents ? memory.agent_count : max_agents;
    for (std::size_t i = 0; i < count; ++i) {
        AgentMemory& agent = memory.agents[i];
        agent.planned_position = agent.planned_position - shift.translation;
        agent.rest_velocity = agent.rest_velocity - shift.velocity;
        agent.planned_velocity = agent.planned_velocity - shift.velocity;
        agent.intent_velocity = agent.intent_velocity - shift.velocity;
    }
    const std::size_t docks = memory.dock_count < max_agents ? memory.dock_count : max_agents;
    for (std::size_t i = 0; i < docks; ++i) {
        DockMemory& dock = memory.docks[i];
        dock.owner_position = dock.owner_position - shift.translation;
        dock.owner_velocity = dock.owner_velocity - shift.velocity;
    }
    memory.frame_revision = shift.new_revision;
}

namespace {

// Integers, booleans and enumerations all enter the hash as one 64-bit word each, so the
// stream has the same shape whatever the field widths are.
template <typename T>
void add_word(detail::Hasher& hasher, T value) {
    hasher.add(static_cast<std::uint64_t>(value));
}

// Every field of AgentMemory, in declaration order. A field added to memory.h belongs here,
// in operator== and in the one-field-at-a-time list of tests/test_foundation.cpp ("hash(Memory)
// is stable, sensitive, and agrees with operator=="), which is what notices a field that is
// compared but not hashed.
void add_agent(detail::Hasher& h, const AgentMemory& a) {
    add_word(h, a.id);
    add_word(h, a.group);
    add_word(h, a.group_revision);
    add_word(h, a.guided);

    add_word(h, a.has_plan);
    add_word(h, a.order);
    add_word(h, a.plan_tick);
    add_word(h, a.brake_tick);
    add_word(h, a.schedule_count);
    // The whole schedule, as operator== compares it, not just the entries in use.
    for (const Vec3& acceleration : a.schedule) h.add(acceleration);
    h.add(a.rest_velocity);
    h.add(a.fallback_brake);
    h.add(a.response_delay);
    h.add(a.hold_allowance);
    h.add(a.planned_position);
    h.add(a.planned_velocity);
    h.add(a.intent_velocity);
    add_word(h, a.candidate_index);
    add_word(h, a.coasting);

    h.add(a.lateral_axis);

    add_word(h, a.has_virtual_slot);
    add_word(h, a.berth_blocked);
    add_word(h, a.berth_direction);
    h.add(a.virtual_slot);
    add_word(h, a.waypoint_index);
    h.add(static_cast<double>(a.berth_extra));
    h.add(a.leg_length);
    add_word(h, a.detour_obstacle);
    h.add(a.detour_normal);

    h.add(a.best_remaining);
    add_word(h, a.progress_tick);
    add_word(h, a.stall_stage);
    add_word(h, a.has_flipped);
    h.add(static_cast<double>(a.last_remaining));
    add_word(h, a.flip_tick);
    add_word(h, a.stand_off_id);
    add_word(h, a.stand_off_tick);
    for (const float part : a.last_to_target) h.add(static_cast<double>(part));
    add_word(h, a.limiter_kind);
    add_word(h, a.limiter_id);
    add_word(h, a.room_owner);
    add_word(h, a.room_turns);
    h.add(a.room_offset);

    add_word(h, a.holding);
    add_word(h, a.inside);
    add_word(h, a.arrived);
    add_word(h, a.hold_since);

    h.add(a.authority_scale);
    h.add(a.tracking_error);
    add_word(h, a.derated);
    add_word(h, a.derated_tick);
    add_word(h, a.settling);
    h.add(a.settled_order);
    add_word(h, a.settled_tick);

    add_word(h, a.phase);
    add_word(h, a.status);
    add_word(h, a.reason);

    add_word(h, a.side_count);
    for (const PassingSide& side : a.sides) {
        add_word(h, side.kind);
        add_word(h, side.other);
        h.add(side.side);
        add_word(h, side.last_needed);
        add_word(h, side.flipped);
    }
}

void add_group(detail::Hasher& h, const GroupMemory& g) {
    add_word(h, g.id);
    add_word(h, g.revision);
    add_word(h, g.ready);
    add_word(h, g.needs_new_route);
    add_word(h, g.blocked_since);
    add_word(h, g.has_blocked);
}

// Every field of DockMemory, in declaration order; the rule for a new field is that of add_agent.
void add_dock(detail::Hasher& h, const DockMemory& d) {
    add_word(h, d.agent);
    add_word(h, d.socket);
    add_word(h, d.owner);
    add_word(h, d.corridor);
    add_word(h, d.stage);
    add_word(h, d.front);
    add_word(h, d.cleared);
    add_word(h, d.stepped_back);
    add_word(h, d.waiting_since);
    add_word(h, d.front_since);
    add_word(h, d.turn_tick);
    h.add(d.turn_best);
    h.add(d.station);
    h.add(d.waiting_direction);

    h.add(d.position);
    h.add(d.axis);
    h.add(d.orientation);
    h.add(d.funnel_radius);
    h.add(d.funnel_slope);
    h.add(d.funnel_depth);
    h.add(d.uncertainty);
    h.add(d.approach_speed);
    h.add(d.full_radius);

    h.add(d.owner_position);
    h.add(d.owner_velocity);
    h.add(d.owner_orientation);
    h.add(d.owner_angular_velocity);

    h.add(d.coast_acceleration);
    h.add(d.retreat_acceleration);
    h.add(d.retreat_time);

    h.add(d.bias);
    add_word(h, d.capturing);
    add_word(h, d.ready);
    add_word(h, d.capture_since);
}

}  // namespace

// detail::Hasher over the header fields and every field of the entries in use, in
// declaration order. Entries beyond the counts are ignored, as by operator==.
std::uint64_t hash(const Memory& memory) {
    detail::Hasher h;
    add_word(h, memory.version);
    add_word(h, memory.started);
    add_word(h, memory.tick);
    h.add(memory.dt);
    add_word(h, memory.seed);
    add_word(h, memory.frame_revision);
    add_word(h, memory.agent_count);
    add_word(h, memory.group_count);
    add_word(h, memory.dock_count);
    const std::size_t agents = memory.agent_count < max_agents ? memory.agent_count : max_agents;
    const std::size_t groups = memory.group_count < max_groups ? memory.group_count : max_groups;
    for (std::size_t i = 0; i < agents; ++i) add_agent(h, memory.agents[i]);
    for (std::size_t i = 0; i < groups; ++i) add_group(h, memory.groups[i]);
    const std::size_t docks = memory.dock_count < max_agents ? memory.dock_count : max_agents;
    for (std::size_t i = 0; i < docks; ++i) add_dock(h, memory.docks[i]);
    return h.state;
}

}  // namespace flightweave
