// The benchmark scenes. Plain Scenarios for the reference host, built from the agent count
// alone: no file, no random numbers, the same scene on every machine.
//
// Every body is the school.json drone (radius 3.3 m, 14 m/s, 2 m/s^2 for acceleration and
// braking), starts at rest, 60 Hz physics, 20 Hz coordination, 1 m required surface gap.
//
// SPARSE(n). Transit in flights. ceil(n / 6) flights of six (the last one takes what is
// left), each a 3 x 2 lattice (X x Z) at 14 m pitch, the flights themselves on a grid of
// 80 m (X) by 60 m (Z) with ceil(sqrt(flights)) columns. Every agent flies 500 m along +Y
// to its own berth; all are members of one School group, as in A01. No obstacle, no
// traffic. Nearest bodies of different flights start 52 m (X) and 46 m (Z) apart, outside
// Style::neighbor_range: an agent only ever interacts with the five others of its flight.
// The run ends at 90 s at the latest.
//
// CROWDED(n). Two teams fly through one another inside a gate of four obstacles.
// Team A (the first ceil(n / 2) agents, ids 1001.., one School group) flies along +Y; team B
// (the rest, ids 2001.., ungrouped with fixed destinations) flies along +X. Each team is a
// column at 12 m pitch, two layers in Z (z = -6 and +6), `columns` wide (3 up to 128 agents,
// 4 above) and as many ranks long as it takes, centred 200 m short of the origin and bound
// for the mirror image 200 m beyond it (400 m of travel). Both columns reach the origin at
// the same time and in the same two layers, so each has to thread the other. Four obstacle
// spheres of radius 14 m stand at (+-30, +-30, 0): the lanes between them are 32 m wide
// between surfaces, a 3-wide column is 30.6 m across, a 4-wide one 42.6 m. The run ends at
// 180 s at the latest.
//
// `shift` moves the start of both columns back by that many metres and their berths out by as
// many (each flies 400 m + 2 shift). It is there because the crossing is chaotic: a millimetre
// changes who is delayed in it and by how much, so one flight per agent count says little
// about whether a school of that size arrives. Several shifts say more (docs/benchmark.md).
#pragma once

#include <cstdint>

#include "flightweave_host/scenario.h"

namespace fwbench {

inline constexpr std::uint64_t scene_seed = 20260;

fwhost::Scenario sparse_scene(std::uint32_t agents);
fwhost::Scenario crowded_scene(std::uint32_t agents, double shift = 0.0);

}  // namespace fwbench
