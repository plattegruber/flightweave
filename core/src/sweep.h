// Internal. Closest approach in 3D: the primitives every safety statement rests on.
//
// All results are conservative: a reported gap is a lower bound on the true gap, so a sweep
// can call a clear pair a conflict but never the reverse. The acceptance tests use their own
// independent swept check on realised trajectories (tools/), not this code.
#pragma once

#include <span>

#include "model.h"

namespace flightweave::detail {

// Closest point to the origin on the chord r0 + s (r1 - r0), s in [0, 1].
struct ChordClosest {
    double distance = 0;   // m
    double parameter = 0;  // s
};
ChordClosest chord_closest(Vec3 r0, Vec3 r1);

// Closest approach of two bodies in uniform relative motion over [t_begin, t_end];
// t_end may be infinity.
struct LinearApproach {
    double time = 0;      // s
    double distance = 0;  // m, between centres
};
LinearApproach linear_approach(Vec3 relative_position, Vec3 relative_velocity, double t_begin,
                               double t_end);

// Result of sweeping two paths against each other.
struct Clearance {
    // Lower bound on the surface gap over the interval: centre distance minus both radii
    // (growth included). Positions with coincident centres give -(sum of radii).
    double gap = infinity;
    double time = 0;             // s, where that bound is attained
    double closing_speed = 0;    // m/s, rate at which the centres approach there (>= 0)
    bool clear = true;           // gap >= required_gap everywhere on the interval
    double violation_time = infinity;  // s, start of the first sub-interval that is not clear
};

// Sweeps `a` against `b` over [t_begin, t_end] (t_end may be infinity).
//
// Time is cut at every segment boundary of either path. On a piece where the relative
// acceleration is zero the closest approach is exact (linear_approach). On a piece of length
// h with relative acceleration |a_rel| the centre distance is bounded below by the chord
// distance minus |a_rel| h^2 / 8; a piece whose bound does not show `required_gap` is halved
// until it does or until |a_rel| h^2 / 8 <= tolerance, at which point the bound is reported
// as it stands. Radius growth is taken at the end of each piece (its largest value there).
// The unaccelerated tails are one exact evaluation out to t_end.
//
// `required_gap` only decides when to stop refining and what `clear` means; the reported gap
// is the smallest bound found. Deterministic: pieces are visited in time order.
Clearance sweep(const Path& a, const Path& b, double t_begin, double t_end,
                double required_gap, double tolerance);

// One sphere of a compound proxy in reference axes (R * ProxySphere::center), attitude taken
// as constant over the prediction.
struct SphereAt {
    Vec3 offset{};      // m, from the path point
    double radius = 0;  // m
};

// The same sweep for compound proxies, used only when the bounding spheres do not show
// `required_gap`: the smallest sweep() result over all sphere pairs, each sphere riding its
// path at a fixed offset. An empty span stands for the bounding sphere itself. A body whose
// spin would carry a sphere further than `spin_allowance` metres within the interval
// (|angular velocity| * time * |offset|) is left as its bounding sphere.
Clearance sweep_compound(const Path& a, std::span<const SphereAt> a_spheres, double a_spin,
                         const Path& b, std::span<const SphereAt> b_spheres, double b_spin,
                         double t_begin, double t_end, double required_gap, double tolerance,
                         double spin_allowance);

}  // namespace flightweave::detail
