// Internal. Stable passing preferences.
//
// A passing side is a unit vector: "at closest approach I want to be displaced from the other
// body along +side". It is computed once per encounter by a pure function of the pair, in
// canonical (lower id, higher id) orientation, so both agents get exact mirror images
// whatever order they are processed in. It is then latched in each agent's Memory and only
// ever changes through the stall ladder. Sides are a preference: they order candidates of
// equal tier and never override a safety check.
#pragma once

#include <cstdint>

#include "flightweave/memory.h"
#include "model.h"

namespace flightweave::detail {

// One party of an encounter, at the decision instant.
struct SideParty {
    Id id = no_id;
    Vec3 position{};       // m
    Vec3 velocity{};       // m/s
    Vec3 lateral_axis{};   // AgentMemory::lateral_axis; zero for a contact
    double acceleration = 0;  // m/s^2 planning acceleration; 0 for anything that cannot dodge
    bool holding = false;     // on station: it will not move aside
    bool has_group_offset = false;  // both parties are in the same group
    Vec3 group_offset{};      // m, position - that group's centroid
};

// The side for `lo` against `hi` (lo.id < hi.id for two agents; for an agent and a contact the
// agent is `lo`). `hi` uses the exact negation. With v = lo.velocity - hi.velocity and all
// vectors taken perpendicular to v (to the line between them if v is zero):
//   1. the miss vector at the linear closest approach, lo relative to hi, if longer than
//      min_miss: keep passing the way they already would;
//   2. same group: the difference of the group offsets if longer than min_miss (the one
//      further out stays out); else the common offset, signed so that the outward pass goes
//      to the party that is not holding, else to the one with more acceleration, else to lo;
//   3. lo's lateral axis;
//   4. hashed_perpendicular(seed, lo.id, hi.id, channel::pair_side).
// The first rule that yields a direction wins. Never zero.
Vec3 pair_side(const SideParty& lo, const SideParty& hi, std::uint64_t seed, double min_miss);

// The latched entry for (kind, other), or nullptr.
const PassingSide* find_side(const AgentMemory& memory, Entity kind, Id other);

// Returns the latched side for (kind, other), marking it needed at `tick`. If there is none,
// latches `fresh_side` and returns it. When the table is full the entry with the oldest
// last_needed (ties: larger (kind, other)) is replaced and `evicted` is set.
// Entries stay sorted by (kind, other).
Vec3 latch_side(AgentMemory& memory, Entity kind, Id other, Vec3 fresh_side, Tick tick,
                bool& evicted);

// Drops entries not needed for more than `release_ticks`.
void release_sides(AgentMemory& memory, Tick tick, std::uint64_t release_ticks);

// Reverses the side latched against (kind, other) and marks it flipped. Returns false if
// there is no such entry. Called by the stall ladder only.
bool flip_side(AgentMemory& memory, Entity kind, Id other);

}  // namespace flightweave::detail
