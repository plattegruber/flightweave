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
// until it does or until its slack, 2 |a_rel| h^2 / 8 + growth2 h^2 / 8, is inside the
// tolerance, at which point the bound is reported as it stands. A radius sum that grows
// across a piece is minimised together with the chord (sweep.cpp), so the cost of a sweep
// does not depend on how fast it grows: linear growth costs no refinement at all.
// The unaccelerated tails are one exact evaluation out to t_end.
//
// `required_gap` only decides when to stop refining and what `clear` means; the reported gap
// is the smallest bound found. Deterministic: pieces are visited in time order.
//
// What the result promises:
//   * gap is never above the true minimum gap of the interval.
//   * if gap < required_gap it is within `tolerance` of the true minimum (the piece that
//     attains it was refined: both the chord error, counted twice, and the radius growth
//     across it are inside the tolerance). If the pair is clear, gap is only a lower bound;
//     pass required_gap = infinity to get the minimum itself to tolerance.
//   * violation_time is never later than the true first loss of required_gap; it is exact
//     on unaccelerated pieces with constant radii.
//   * sweep(a, b, ...) and sweep(b, a, ...) are bit-identical.
//   * once a violation has been found, later pieces that cannot lower the smallest gap are
//     not refined (they cannot change any field).
// Limits: tolerances below 1e-6 m are served at 1e-6 m. With t_end infinite, tails whose
// relative speed is under 1e-9 m/s count as at relative rest (two brake-outs to one rest
// velocity agree only to rounding), and a pair whose radius sum grows for ever reports
// gap = -infinity, not clear: bound the interval for uncertain movers. Growth terms are
// expected to be >= 0.
Clearance sweep(const Path& a, const Path& b, double t_begin, double t_end,
                double required_gap, double tolerance);

// A second lower bound on the surface gap over [0, t_end] (finite), exact where sweep() is
// weakest: for a pair that is close and moves apart. With r(t) the relative position and
// u = unit(r(0)), |r(t)| >= r(t) . u, and that projection is a parabola on every piece, so
//     gap(t) >= |r(0)| + min over t of (r(t) - r(0)) . u - (radii)
// has a closed form without any slack from curvature. If the pair never moves back along u it
// is the present gap itself. sweep() reports such a pair at up to |a_rel| h^2 / 8 less (half a
// millimetre for one tick at 2 m/s^2) and stops refining there. For constant radii only:
// -infinity if either grows, or if the centres coincide.
double projected_gap(const Path& a, const Path& b, double t_end);

// The smallest sweep() result over all sphere pairs, each sphere (SphereAt, model.h) riding
// its body's path at a fixed offset with its own radius and the path's growth. No bounding
// sphere is consulted. An empty span stands for the single sphere the path itself describes.
// clear and violation_time cover all pairs; gap, time and closing_speed are those of the
// pair with the smallest gap (ties: the earlier time, then the larger closing speed, so the
// result does not depend on the order of the spheres). Swapping the bodies gives
// bit-identical results.
Clearance sweep_spheres(const Path& a, std::span<const SphereAt> a_spheres, const Path& b,
                        std::span<const SphereAt> b_spheres, double t_begin, double t_end,
                        double required_gap, double tolerance);

// The same sweep for compound proxies, used only when the bounding spheres do not show
// `required_gap`: the smallest sweep() result over all sphere pairs, each sphere riding its
// path at a fixed offset. An empty span stands for the bounding sphere itself. A body whose
// spin would carry a sphere further than `spin_allowance` metres within the interval
// (|angular velocity| * time * |offset|) is left as its bounding sphere.
// `a_spin`, `b_spin` are angular speeds in rad/s (the sign is ignored); time is
// t_end - t_begin, so over an endless interval only a body that does not spin is compound.
// The bounding spheres are swept first and their result returned if it is clear. clear and
// violation_time cover all sphere pairs; gap, time and closing_speed are those of the pair
// with the smallest gap. Swapping the bodies gives bit-identical results.
Clearance sweep_compound(const Path& a, std::span<const SphereAt> a_spheres, double a_spin,
                         const Path& b, std::span<const SphereAt> b_spheres, double b_spin,
                         double t_begin, double t_end, double required_gap, double tolerance,
                         double spin_allowance);

}  // namespace flightweave::detail
