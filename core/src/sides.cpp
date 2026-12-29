// Module "sides": the passing-side rule and the latch table. See sides.h.
#include "sides.h"

#include "hashing.h"

namespace flightweave::detail {

namespace {

// Relative speeds below this (m/s) have no usable direction; the line between the bodies is
// used instead.
constexpr double no_motion_squared = 1e-18;
// A lateral axis whose part perpendicular to the encounter is shorter than this (it is a unit
// vector) is parallel to it for our purposes.
constexpr double degenerate_lateral = 1e-6;

// The part of `x` perpendicular to `axis`; `x` itself if the axis has no direction.
Vec3 rejection(Vec3 x, Vec3 axis, double axis_squared) {
    if (!(axis_squared > 0)) {
        return x;
    }
    return x - axis * (dot(x, axis) / axis_squared);
}

// Order of the table: by kind, then by id.
bool key_less(Entity kind_a, Id a, Entity kind_b, Id b) {
    if (kind_a != kind_b) {
        return static_cast<std::uint8_t>(kind_a) < static_cast<std::uint8_t>(kind_b);
    }
    return a < b;
}

}  // namespace

Vec3 pair_side(const SideParty& lo, const SideParty& hi, std::uint64_t seed, double min_miss) {
    const Vec3 r = lo.position - hi.position;  // lo relative to hi
    const Vec3 v = lo.velocity - hi.velocity;
    const double v_squared = length_squared(v);
    const bool moving = v_squared > no_motion_squared;

    // Everything is taken perpendicular to the relative motion, or to the line between the
    // bodies when there is none.
    const Vec3 axis = moving ? v : r;
    const double axis_squared = moving ? v_squared : length_squared(r);

    // 1. The miss vector of the straight-line encounter: r - v (r.v)/(v.v). It is the same
    //    vector whether the closest approach lies ahead or behind, so it does not jump when
    //    the bodies pass each other.
    if (moving) {
        const Vec3 miss = rejection(r, v, v_squared);
        if (length(miss) > min_miss) {
            return normalized(miss);
        }
    }

    // 2. Members of one group: the one further out stays out.
    if (lo.has_group_offset && hi.has_group_offset) {
        const Vec3 apart = rejection(lo.group_offset - hi.group_offset, axis, axis_squared);
        if (length(apart) > min_miss) {
            return normalized(apart);
        }
        // Same lane. One of them takes the outward pass: the one that is not holding, else
        // the more able, else the lower id. The other gets the exact negation.
        const Vec3 common =
                rejection((lo.group_offset + hi.group_offset) * 0.5, axis, axis_squared);
        if (length(common) > min_miss) {
            const Vec3 outward = normalized(common);
            bool lo_goes_out = true;
            if (lo.holding != hi.holding) {
                lo_goes_out = hi.holding;
            } else if (lo.acceleration != hi.acceleration) {
                lo_goes_out = lo.acceleration > hi.acceleration;
            }
            return lo_goes_out ? outward : -outward;
        }
    }

    // 3. The lower id's persistent lateral axis.
    const Vec3 lateral = rejection(lo.lateral_axis, axis, axis_squared);
    if (length(lateral) > degenerate_lateral) {
        return normalized(lateral);
    }

    // 4. A hashed direction, the same for both parties because the ids are in pair order.
    if (axis_squared > 0) {
        return hashed_perpendicular(axis, seed, lo.id, hi.id, channel::pair_side);
    }
    return hashed_unit_vector(seed, lo.id, hi.id, channel::pair_side);
}

const PassingSide* find_side(const AgentMemory& memory, Entity kind, Id other) {
    const std::size_t count =
            memory.side_count < max_side_entries ? memory.side_count : max_side_entries;
    for (std::size_t k = 0; k < count; ++k) {
        const PassingSide& entry = memory.sides[k];
        if (entry.kind == kind && entry.other == other) {
            return &entry;
        }
    }
    return nullptr;
}

Vec3 latch_side(AgentMemory& memory, Entity kind, Id other, Vec3 fresh_side, Tick tick,
                bool& evicted) {
    std::size_t count =
            memory.side_count < max_side_entries ? memory.side_count : max_side_entries;
    for (std::size_t k = 0; k < count; ++k) {
        PassingSide& entry = memory.sides[k];
        if (entry.kind == kind && entry.other == other) {
            entry.last_needed = tick;
            return entry.side;
        }
    }

    if (count == max_side_entries) {
        // Full: the entry needed least recently goes; among equals the larger key.
        std::size_t victim = 0;
        for (std::size_t k = 1; k < count; ++k) {
            // The table is ascending, so "<=" leaves the larger key among equals.
            if (memory.sides[k].last_needed <= memory.sides[victim].last_needed) {
                victim = k;
            }
        }
        for (std::size_t k = victim; k + 1 < count; ++k) {
            memory.sides[k] = memory.sides[k + 1];
        }
        --count;
        memory.sides[count] = PassingSide{};
        evicted = true;
    }

    // Insert in order.
    std::size_t at = count;
    while (at > 0 && key_less(kind, other, memory.sides[at - 1].kind, memory.sides[at - 1].other)) {
        memory.sides[at] = memory.sides[at - 1];
        --at;
    }
    PassingSide& entry = memory.sides[at];
    entry = PassingSide{};
    entry.kind = kind;
    entry.other = other;
    entry.side = fresh_side;
    entry.last_needed = tick;
    memory.side_count = static_cast<std::uint8_t>(count + 1);
    return fresh_side;
}

void release_sides(AgentMemory& memory, Tick tick, std::uint64_t release_ticks) {
    const std::size_t count =
            memory.side_count < max_side_entries ? memory.side_count : max_side_entries;
    std::size_t kept = 0;
    for (std::size_t k = 0; k < count; ++k) {
        const PassingSide entry = memory.sides[k];
        const bool stale = tick > entry.last_needed && tick - entry.last_needed > release_ticks;
        if (!stale) {
            memory.sides[kept] = entry;
            ++kept;
        }
    }
    // Unused entries are reset so that equal tables compare and hash equal.
    for (std::size_t k = kept; k < max_side_entries; ++k) {
        memory.sides[k] = PassingSide{};
    }
    memory.side_count = static_cast<std::uint8_t>(kept);
}

bool flip_side(AgentMemory& memory, Entity kind, Id other) {
    const std::size_t count =
            memory.side_count < max_side_entries ? memory.side_count : max_side_entries;
    for (std::size_t k = 0; k < count; ++k) {
        PassingSide& entry = memory.sides[k];
        if (entry.kind == kind && entry.other == other) {
            entry.side = -entry.side;
            entry.flipped = true;
            return true;
        }
    }
    return false;
}

}  // namespace flightweave::detail
