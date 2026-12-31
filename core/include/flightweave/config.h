// Compile-time configuration.
#pragma once

#include <cstddef>
#include <cstdint>

// Agent and group capacity of Memory. Fixed at compile time so that Memory is a plain value
// and nothing allocates. Every translation unit in a program must agree on these values; the
// CMake target passes them as PUBLIC definitions (cache variables FLIGHTWEAVE_MAX_AGENTS and
// FLIGHTWEAVE_MAX_GROUPS).
#ifndef FLIGHTWEAVE_MAX_AGENTS
#define FLIGHTWEAVE_MAX_AGENTS 256
#endif
#ifndef FLIGHTWEAVE_MAX_GROUPS
#define FLIGHTWEAVE_MAX_GROUPS 32
#endif

// Symbol visibility. Empty by default; a host build system may define it.
#ifndef FLIGHTWEAVE_API
#define FLIGHTWEAVE_API
#endif

namespace flightweave {

inline constexpr int version_major = 0;
inline constexpr int version_minor = 1;
inline constexpr int version_patch = 0;

// Most agents (of every flight state) one snapshot may hold, and most groups.
inline constexpr std::size_t max_agents = FLIGHTWEAVE_MAX_AGENTS;
inline constexpr std::size_t max_groups = FLIGHTWEAVE_MAX_GROUPS;
static_assert(max_agents > 0 && max_groups > 0);

// Passing sides one agent remembers at a time. A side is a preference, never a safety input.
// When the table is full the entry needed least recently is replaced, and that is counted in
// Result::side_evictions.
inline constexpr std::size_t max_side_entries = 8;

// Longest order delay that is planned for, in coordination ticks: Ability::command_latency
// plus Clock::snapshot_age, rounded up. A snapshot that needs more is rejected
// (Problem::LatencyTooLong).
inline constexpr std::size_t max_latency_ticks = 4;

// Problems that validate() lists; it counts all of them.
inline constexpr std::size_t max_problems = 32;

// Layout and meaning of Memory. A Memory with another version is rejected, never reinterpreted.
// 2: AgentMemory gained the run of steady orders (settling, settled_order, settled_tick).
// 3: AgentMemory gained last_remaining (in what was padding: the size is unchanged).
// 4: AgentMemory gained berth_blocked, berth_direction and berth_extra, the route round
//    taken berths (in what was padding: the size is unchanged).
// 5: AgentMemory gained stand_off_id and stand_off_tick, the last stand-off it backed out of
//    (16 bytes more per agent).
// 6: AgentMemory gained last_to_target, by which a target that was moved is noticed; hold_since
//    now follows the three flags of the arrival (the size is unchanged).
// 7: Memory gained dock_count and docks, what release B carries of a docking.
// 8: DockMemory gained cleared, turn_tick and turn_best, and stepped_back became the reason for it
//    (16 bytes more per agent).
// 9: AgentMemory gained room_owner, room_turns and room_offset, the place beside a docking it is led
//    to (48 bytes more per agent).
inline constexpr std::uint32_t memory_version = 9;

}  // namespace flightweave
