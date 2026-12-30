// Internal. A cheap, one-sided answer to "is this pair certainly clear?", asked before a
// sweep (sweep.h). Most pairs are clear, and nothing is read of a clear sweep but that it is
// clear, so a sweep that would certainly say so need not be made. "Not certain" says nothing:
// the pair is then swept. No result depends on this module, only the time a tick takes.
//
// THE BOUND. Every path is sampled once, when it is made, at the same instants (node_time).
// Between two samples h seconds apart, a path whose acceleration never exceeds A stays within
// A h^2 / 8 of the chord between them, so the relative position of two paths stays within the
// sum of their two errors of the chord between their sampled differences. If that chord keeps
//
//     asked gap + both radii + both errors + clear_tolerances sweep tolerances
//
// from the origin on every slice, the true gap of the pair is above what was asked by
// clear_tolerances tolerances all the way.
//
// WHY THE SWEEP THEN SAYS "CLEAR". A sweep refines a piece until its bound shows the gap asked
// for or lies within one tolerance of the truth, so one tolerance to spare is enough. A
// compound pair is swept as bounding spheres first, against two tolerances more than was asked
// (select.cpp, pair_sweep): three are enough for that. The fourth is for rounding, together
// with what path_bounds adds to the radius for positions far from the origin.
//
// A build with FLIGHTWEAVE_VERIFY_BOUNDS defined sweeps every pair the bound calls clear and
// aborts if the sweep disagrees (select.cpp). tests/test_bounds.cpp compares the two on random
// paths, and tests/state_hashes.cpp holds the results of whole flights.
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "model.h"

namespace flightweave::detail {

// s. The common sampling instants: fine where manoeuvres differ, coarse where bodies are at
// rest or fly straight (a slice without acceleration has no error, however long). Pairs that
// are compared for longer than the last one are always swept.
inline constexpr std::array<double, path_nodes> node_time{
        0.0, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 12.0, 16.0, 32.0};

inline constexpr double clear_tolerances = 4.0;

// Samples `path`. Not usable (PathBounds::usable) if its keep-out grows.
PathBounds path_bounds(const Path& path);

// A body in uniform motion (a contact), read like a PathBounds.
struct UniformBounds {
    Vec3 position{};
    Vec3 velocity{};
    double radius = 0;
    double curvature = 0;
    bool usable = false;

    Vec3 node(std::size_t k) const { return position + velocity * node_time[k]; }
    double bend(std::size_t) const { return 0.0; }
    std::size_t straight_to(std::size_t) const { return path_nodes - 1; }
};
UniformBounds uniform_bounds(const Path& path);

// Whether |r0 + s d| >= reach for every s in [0, upto]; reach >= 0. Without a square root or a
// division. The factor covers the rounding of the products.
inline bool chord_keeps(Vec3 r0, Vec3 d, double upto, double reach) {
    const double excess = length_squared(r0) * (1.0 - 1e-14) - reach * reach;
    if (!(excess >= 0.0)) {
        return false;
    }
    const double toward = -dot(r0, d);
    if (!(toward > 0.0)) {
        return toward <= 0.0;  // moving apart from the start (false for NaN)
    }
    const double dd = length_squared(d);
    if (toward >= upto * dd) {
        return excess - upto * (2.0 * toward - upto * dd) >= 0.0;  // still closing at the end
    }
    return excess * dd >= toward * toward;
}

// True only if sweep(a, b, 0, t_end, asked, tolerance) reports the pair clear (and pair_sweep
// with the proxies of the two bodies). With `stray` > 0 this holds for every path that is never
// further than stray * t from `a` at time t.
template <typename Bounds>
bool surely_clear(const PathBounds& a, const Bounds& b, double t_end, double asked,
                  double tolerance, double stray) {
    if (!a.usable || !b.usable || !(t_end <= node_time.back())) {
        return false;
    }
    const double served = tolerance > 1e-6 ? tolerance : 1e-6;  // sweep.h, limits
    const double need = asked + a.radius + b.radius + clear_tolerances * served;
    if (!(need >= 0.0)) {
        return false;
    }
    std::size_t last = 1;  // the slice [last - 1, last] holds t_end
    while (node_time[last] < t_end) {
        ++last;
    }
    // The whole interval as one chord: enough for a body that is far away.
    Vec3 from = a.node(0) - b.node(0);
    {
        const double h = node_time[last];
        const Vec3 to = a.node(last) - b.node(last);
        const double error = (a.curvature + b.curvature) * h * h;
        if (chord_keeps(from, to - from, 1.0, need + stray * t_end + error)) {
            return true;
        }
    }
    for (std::size_t k = 0; k < last;) {
        // The next slice, or as many as both paths fly straight.
        const std::size_t straight =
                a.straight_to(k) < b.straight_to(k) ? a.straight_to(k) : b.straight_to(k);
        const std::size_t next = straight > k ? (straight < last ? straight : last) : k + 1;
        const double error = straight > k ? 0.0 : a.bend(k) + b.bend(k);
        const Vec3 to = a.node(next) - b.node(next);
        // The last chord is cut at t_end; its fraction is rounded up.
        const double begin = node_time[k];
        const double end = next < last ? node_time[next] : t_end;
        double upto = 1.0;
        if (next == last) {
            upto = (t_end - begin) / (node_time[last] - begin) * (1.0 + 1e-12);
            upto = upto < 1.0 ? upto : 1.0;
        }
        if (!chord_keeps(from, to - from, upto, need + stray * end + error)) {
            return false;
        }
        from = to;
        k = next;
    }
    return true;
}

}  // namespace flightweave::detail
