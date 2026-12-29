// Internal. Reynolds-style terms: what makes a group look like a group. They only shape the
// preferred velocity; they are bounded, faded near a berth, and outranked by everything else.
#pragma once

#include <cstdint>

#include "flightweave/style.h"
#include "model.h"

namespace flightweave::detail {

struct FlockTerms {
    Vec3 cohesion{};    // m/s
    Vec3 alignment{};
    Vec3 separation{};
    Vec3 total{};       // their sum, at most 0.25 * cruise long
};

// The flock terms of agent `agent` from the snapshot states of its neighbours: body members
// of the same group within Style::neighbor_range of it, visited in ascending id. With
// w = (1 - rigidity) * fade and c = 0.25 * cruise:
//   cohesion    w * cohesion * c * clamp((centroid of neighbours - position) / spacing, 1)
//   alignment   w * alignment * (mean neighbour velocity - velocity), at most c long
//   separation  w * separation * c * sum over neighbours nearer than the agent's spacing s of
//               unit(position - neighbour) * (1 - distance / s), at most c long;
//               a coincident neighbour pushes along hashed_unit_vector(seed, lower id,
//               higher id, channel::separation), negated for the higher id
// where the agent's spacing is its own preferred spacing times Traits::spacing_factor.
// In Formation mode, and in School mode near the berth, cohesion takes positions relative to
// the slots (position - slot offset) so that members are not pulled off their stations; in a
// school the reduction is blended in by (1 - fade), so there is no step on the way in.
// Separation always uses the real distances between bodies.
// No neighbours: all zero.
FlockTerms flock_terms(const World& world, std::uint32_t agent, const Style& style,
                       const Traits& traits, double cruise, double fade);

}  // namespace flightweave::detail
