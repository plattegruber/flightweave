// Module "memory": the functions of flightweave/memory.h. operator== is complete; rebase and
// hash are STUBS (bodies marked FLIGHTWEAVE_STUB) with final signatures.
#include "flightweave/memory.h"

#include <cstddef>

#include "hashing.h"

namespace flightweave {

bool operator==(const Memory& a, const Memory& b) {
    if (a.version != b.version || a.started != b.started || a.tick != b.tick || a.dt != b.dt ||
        a.seed != b.seed || a.frame_revision != b.frame_revision ||
        a.agent_count != b.agent_count || a.group_count != b.group_count) {
        return false;
    }
    if (a.agent_count > max_agents || a.group_count > max_groups) {
        return false;  // not a state this library wrote
    }
    for (std::size_t i = 0; i < a.agent_count; ++i) {
        if (!(a.agents[i] == b.agents[i])) return false;
    }
    for (std::size_t i = 0; i < a.group_count; ++i) {
        if (!(a.groups[i] == b.groups[i])) return false;
    }
    return true;
}

// Subtracts shift.translation from every planned_position and shift.velocity from every
// rest_velocity, planned_velocity and intent_velocity of the agents in use, then sets
// frame_revision = shift.new_revision. Nothing else in Memory depends on the frame.
void rebase(Memory& memory, const FrameShift& shift) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
    static_cast<void>(shift);
}

// detail::Hasher over the header fields and every field of the entries in use, in
// declaration order.
std::uint64_t hash(const Memory& memory) {
    // FLIGHTWEAVE_STUB: not implemented yet.
    static_cast<void>(memory);
    return 0;
}

}  // namespace flightweave
