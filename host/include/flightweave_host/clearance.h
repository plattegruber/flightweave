// The independent swept clearance checker (Acceptance A01).
//
// It works on REALISED trajectories only: the positions and velocities recorded at every
// physics tick, and the scenario's geometry. It shares no code with the library's own sweep.
//
// For every physics substep and every pair, with r0 and r1 the relative positions of the two
// centres at the ends of the substep, the centre distance over the substep is bounded from
// below by
//
//     min over t in [0,1] of | r0 + t (r1 - r0) |   -   curvature bound
//
// The first term is the brief's chord formula. The relative path is only a straight chord
// when neither body accelerates; with relative acceleration a over a step h the path bows
// away from its chord by at most |a| h^2 / 8. The relative path is therefore rebuilt as the
// cubic through both end positions and velocities (exact for constant acceleration, which is
// what a host that integrates forces once per tick produces), cut into equal pieces until
// that bow is below `tolerance`, each piece is checked by its chord, and the remaining bow is
// subtracted. The reported gap is that distance minus both radii: it can only understate
// the true clearance, by less than `tolerance`.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

namespace fwhost {

// Smallest distance from the origin to the segment r0 -> r1; `t`, if given, receives where.
double chord_min_distance(Vec3 r0, Vec3 r1, double* t = nullptr);

struct SweptDistance {
    double distance = 0;       // m, lower bound of the centre distance over the substep
    double fraction = 0;       // 0..1, where along the substep
    double bound = 0;          // m, curvature allowance that was subtracted
    std::uint32_t pieces = 1;  // chords used
};
// Relative motion from (r0, v0) to (r1, v1) over `h` seconds.
SweptDistance swept_min_distance(Vec3 r0, Vec3 v0, Vec3 r1, Vec3 v1, double h,
                                 double tolerance = 1e-4);

enum class BodyKind : std::uint8_t { None, Agent, Obstacle, Intruder };
const char* describe(BodyKind kind);

struct GapRecord {
    double gap = flightweave::infinity;  // m, surface to surface
    Id first = no_id;                    // always an agent
    BodyKind other_kind = BodyKind::None;
    Id other = no_id;
    std::uint64_t tick = 0;  // physics tick at the END of the substep
    double time = 0;         // s, of the closest approach inside it
};

// Closest body to one agent during one substep.
struct Nearest {
    double gap = flightweave::infinity;
    BodyKind kind = BodyKind::None;
    Id id = no_id;
};

struct ClearanceOptions {
    double tolerance = 1e-4;       // m, largest curvature allowance per chord
    bool keep_per_agent = true;    // fill ClearanceReport::nearest (for traces)
};

struct ClearanceReport {
    GapRecord overall;
    GapRecord agent_agent;
    GapRecord agent_obstacle;
    GapRecord agent_intruder;
    std::vector<GapRecord> per_agent;  // parallel to Recording::ids: each agent's own minimum
    // nearest[f][i]: closest body to agent i over the substep ending at frame f (at frame 0,
    // at the initial instant).
    std::vector<std::vector<Nearest>> nearest;
    double largest_bound = 0;       // m, largest curvature allowance subtracted anywhere
    std::uint64_t substeps = 0;     // substeps checked
    std::uint64_t pair_checks = 0;  // pair-substeps checked
};

// Sweeps every agent against every other agent, every obstacle and (while it exists) the
// intruder, over every recorded substep, the final hold included.
ClearanceReport check_clearance(const Scenario& scenario, const Recording& recording,
                                const ClearanceOptions& options = {});

}  // namespace fwhost
