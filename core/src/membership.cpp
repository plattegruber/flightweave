// Module "membership": memory carried by id across the tick boundary. See membership.h.
//
// Both inputs are in ascending id, so everything is a merge-join: no search, no dependence
// on input order, and an agent whose group and revision did not change is copied bit for bit.
#include "membership.h"

#include "hashing.h"

namespace flightweave::detail {

namespace {

// Appends one event if there is room. The arena sizes the array for the worst case, so the
// check only keeps a wrongly sized span from being overrun.
void push(std::span<Event> events, std::uint32_t& count, EventKind kind, Id agent, Id from,
          Id to) {
    if (count < events.size()) {
        Event& event = events[count];
        event.kind = kind;
        event.agent = agent;
        event.from_group = from;
        event.to_group = to;
        ++count;
    }
}

// Group::revision of the group with this id, by binary search over the id-sorted views.
bool find_revision(std::span<const GroupView> groups, Id id, std::uint32_t& revision) {
    std::size_t low = 0;
    std::size_t high = groups.size();
    while (low < high) {
        const std::size_t middle = low + (high - low) / 2;
        if (groups[middle].in->id < id) {
            low = middle + 1;
        } else {
            high = middle;
        }
    }
    if (low < groups.size() && groups[low].in->id == id) {
        revision = groups[low].in->revision;
        return true;
    }
    return false;
}

std::size_t remembered_agents(const Memory& memory) {
    const std::size_t count = memory.agent_count;
    return count < memory.agents.size() ? count : memory.agents.size();
}

std::size_t remembered_groups(const Memory& memory) {
    const std::size_t count = memory.group_count;
    return count < memory.groups.size() ? count : memory.groups.size();
}

}  // namespace

AgentMemory fresh_agent_memory(Id id, std::uint64_t seed) {
    AgentMemory memory{};
    memory.id = id;
    memory.lateral_axis = hashed_unit_vector(seed, id, no_id, channel::lateral_axis);
    return memory;
}

void begin_leg(AgentMemory& memory) {
    // Target and route.
    memory.has_virtual_slot = false;
    memory.virtual_slot = {};
    memory.waypoint_index = 0;
    memory.berth_blocked = false;
    memory.berth_direction = 0;
    memory.berth_extra = 0;
    memory.leg_length = 0;
    memory.detour_obstacle = no_id;
    memory.detour_normal = {};
    // Progress and the stall ladder. best_remaining = infinity makes the first distance seen
    // on the new leg count as progress, which also restarts progress_tick.
    memory.best_remaining = infinity;
    memory.last_remaining = AgentMemory{}.last_remaining;
    memory.last_to_target = AgentMemory{}.last_to_target;
    memory.progress_tick = 0;
    memory.stall_stage = 0;
    memory.has_flipped = false;
    memory.flip_tick = 0;
    memory.limiter_kind = Entity::None;
    memory.limiter_id = no_id;
    // A stand-off was about the way to the old target.
    memory.stand_off_id = no_id;
    memory.stand_off_tick = 0;
    // Arrival.
    memory.holding = false;
    memory.hold_since = 0;
    memory.inside = false;
    memory.arrived = false;
    // Kept on purpose: the committed plan (schedule, rest velocity, brake, planned state),
    // the intent, the authority scale, the lateral axis and the passing sides.
}

std::uint32_t reconcile_agents(const Memory& previous, std::span<const AgentView> agents,
                               std::span<const GroupView> groups, std::uint64_t seed,
                               std::span<AgentMemory> out, std::span<Event> events) {
    const std::size_t old_count = remembered_agents(previous);
    const std::size_t new_count = agents.size() < out.size() ? agents.size() : out.size();
    std::uint32_t event_count = 0;

    // Pass 1: remembered ids that are gone, in ascending id. They come first in the list.
    {
        std::size_t k = 0;
        for (std::size_t j = 0; j < old_count; ++j) {
            const AgentMemory& old = previous.agents[j];
            while (k < new_count && agents[k].in->id < old.id) {
                ++k;
            }
            if (k == new_count || agents[k].in->id != old.id) {
                push(events, event_count, EventKind::Disappeared, old.id, old.group, no_id);
            }
        }
    }

    // Pass 2: one memory per present agent, in ascending id.
    std::size_t j = 0;
    for (std::size_t k = 0; k < new_count; ++k) {
        const Agent& in = *agents[k].in;
        while (j < old_count && previous.agents[j].id < in.id) {
            ++j;
        }
        std::uint32_t revision = 0;
        const bool group_known = in.group != no_id && find_revision(groups, in.group, revision);
        AgentMemory& memory = out[k];

        if (j == old_count || previous.agents[j].id != in.id) {
            memory = fresh_agent_memory(in.id, seed);
            memory.group = in.group;
            memory.group_revision = revision;
            push(events, event_count, EventKind::Appeared, in.id, no_id, no_id);
            if (in.group != no_id) {
                push(events, event_count, EventKind::Joined, in.id, no_id, in.group);
            }
            continue;
        }

        memory = previous.agents[j];
        if (memory.group != in.group) {
            const Id from = memory.group;
            begin_leg(memory);
            memory.group = in.group;
            memory.group_revision = revision;  // 0 without a group or with an unknown one
            const EventKind kind = from == no_id       ? EventKind::Joined
                                   : in.group == no_id ? EventKind::Left
                                                       : EventKind::Moved;
            push(events, event_count, kind, in.id, from, in.group);
        } else if (group_known && memory.group_revision != revision) {
            // Same group, new destination or leader: a new leg, and nothing to announce per
            // agent (the group gets one Retargeted event).
            begin_leg(memory);
            memory.group_revision = revision;
        }
        // Otherwise untouched, byte for byte. That includes a group that is missing from
        // this snapshot: the revision last seen is kept, so its return with the same
        // revision does not restart the leg.
    }
    return event_count;
}

std::uint32_t reconcile_groups(const Memory& previous, std::span<const GroupView> groups,
                               std::span<GroupMemory> out, std::span<Event> events,
                               std::uint32_t event_count) {
    const std::size_t old_count = remembered_groups(previous);
    const std::size_t new_count = groups.size() < out.size() ? groups.size() : out.size();
    std::size_t j = 0;
    for (std::size_t k = 0; k < new_count; ++k) {
        const Group& in = *groups[k].in;
        while (j < old_count && previous.groups[j].id < in.id) {
            ++j;
        }
        GroupMemory& memory = out[k];
        if (j < old_count && previous.groups[j].id == in.id &&
            previous.groups[j].revision == in.revision) {
            memory = previous.groups[j];
            continue;
        }
        const bool retargeted = j < old_count && previous.groups[j].id == in.id;
        memory = GroupMemory{};
        memory.id = in.id;
        memory.revision = in.revision;
        if (retargeted) {
            push(events, event_count, EventKind::Retargeted, no_id, no_id, in.id);
        }
    }
    return event_count;
}

}  // namespace flightweave::detail
