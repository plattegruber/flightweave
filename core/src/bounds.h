// Internal. A cheap, one-sided answer to "is this pair certainly clear?", asked before a
// sweep (sweep.h). Most pairs are clear, and nothing is read of a clear sweep but that it is
// clear, so a sweep that would certainly say so need not be made. "Not certain" says nothing:
// the pair is then swept. No result depends on this module, only the time a tick takes.
//
// THE BOUND. Every path is sampled once, when it is made, at the same instants (node_time).
// Between two of them, t0 and t1, a path r(t) is off the chord from r(t0) to r(t1) by
//
//     r(t) - chord(t) = - integral over s in [t0, t1] of G(t, s) r''(s) ds,
//     0 <= G(t, s) <= G(s, s) = (s - t0) (t1 - s) / (t1 - t0)
//
// (G is the Green's function of the second derivative on the interval), so by no more than
//
//     integral of (s - t0) (t1 - s) / (t1 - t0) |r''(s)| ds                              (1)
//
// at any time in between. That is small for a manoeuvre that is over soon, however long the
// chord: a change of velocity by v within T seconds of its start puts a path less than v T off.
// Multiplied out, (1) needs only the integrals of |a|, |a| s and |a| s^2 up to each instant, and
// gives the error of the chord between ANY two instants. The last of the three is stored as the
// error of the chord from the start (PathBounds::Node), which most tests get by with.
//
// The relative position of two paths is within the sum of their two errors of the chord between
// their sampled differences. If that chord keeps
//
//     asked gap + both radii + both errors + clear_tolerances sweep tolerances
//
// from the origin, the true gap of the pair is above what was asked by clear_tolerances
// tolerances from t0 to t1. The test tries the whole interval as one chord and cuts it only
// where that does not show enough.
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

// s. The common sampling instants. Pairs that are compared for longer than the last one are
// always swept.
inline constexpr std::array<double, path_nodes> node_time{0.0, 1.0, 2.0,  3.0,  4.0, 5.0,
                                                          6.0, 7.5, 10.0, 16.0, 32.0};

inline constexpr double clear_tolerances = 4.0;

// Samples `path`. Not usable (PathBounds::usable) if its keep-out grows.
PathBounds path_bounds(const Path& path);

// A body in uniform motion (a contact), read like a PathBounds.
struct UniformBounds {
    Vec3 position{};
    Vec3 velocity{};
    double radius = 0;
    bool usable = false;

    PathBounds::Node node(std::size_t k) const {
        return {position + velocity * node_time[k], 0.0};
    }
    PathBounds::Moments moments(std::size_t) const { return {}; }
};
UniformBounds uniform_bounds(const Path& path);

// 1 / s: chord_rate[i][j] = 1 / (node_time[j] - node_time[i]) for i < j.
inline constexpr auto chord_rate = [] {
    std::array<std::array<double, path_nodes>, path_nodes> rate{};
    for (std::size_t i = 0; i < path_nodes; ++i) {
        for (std::size_t j = i + 1; j < path_nodes; ++j) {
            rate[i][j] = 1.0 / (node_time[j] - node_time[i]);
        }
    }
    return rate;
}();

// m. (1) for both paths of a pair together, on the chord from node i to node j.
template <typename Bounds>
double chord_error(const PathBounds& a, const Bounds& b, std::size_t i, std::size_t j) {
    const double from_start_0 = a.node(i).from_start + b.node(i).from_start;
    const double from_start_1 = a.node(j).from_start + b.node(j).from_start;
    if (i == 0) {
        return from_start_1;
    }
    const PathBounds::Moments& a0 = a.moments(i);
    const PathBounds::Moments& a1 = a.moments(j);
    const PathBounds::Moments& b0 = b.moments(i);
    const PathBounds::Moments& b1 = b.moments(j);
    const double t0 = node_time[i];
    const double t1 = node_time[j];
    const double first_0 = a0.first + b0.first;
    const double first_1 = a1.first + b1.first;
    const double zeroth = (a1.zeroth - a0.zeroth) + (b1.zeroth - b0.zeroth);
    const double second = t1 * (first_1 - from_start_1) - t0 * (first_0 - from_start_0);
    const double error = ((t0 + t1) * (first_1 - first_0) - second - t0 * t1 * zeroth) *
                         chord_rate[i][j];
    return error > 0.0 ? error : 0.0;  // (below zero by rounding only)
}

// Whether |r0 + s d| >= reach for every s in [0, part / whole]; reach >= 0, 0 <= part <= whole.
// Without a square root or a division. The factor covers the rounding of the products.
inline bool chord_keeps(Vec3 r0, Vec3 d, double part, double whole, double reach) {
    const double excess = length_squared(r0) * (1.0 - 1e-14) - reach * reach;
    if (!(excess >= 0.0)) {
        return false;
    }
    const double toward = -dot(r0, d);
    if (!(toward > 0.0)) {
        return toward <= 0.0;  // moving apart from the start (false for NaN)
    }
    const double dd = length_squared(d);
    if (toward * whole >= part * dd) {  // still closing at the end
        return excess * whole * whole - part * (2.0 * toward * whole - part * dd) >= 0.0;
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
    std::size_t last = 1;  // the first node at or after t_end
    while (node_time[last] < t_end) {
        ++last;
    }
    // From node k to as far as one chord shows enough: try the end first, then half the way.
    std::size_t k = 0;
    std::size_t next = last;
    Vec3 from = a.node(0).at - b.node(0).at;
    while (true) {
        const Vec3 to = a.node(next).at - b.node(next).at;
        if (next < last && length_squared(to) < need * need) {
            return false;  // too near at this very instant
        }
        const double whole = node_time[next] - node_time[k];
        // The last chord is cut at t_end, its part rounded up.
        double end = node_time[next];
        double part = whole;
        if (next == last) {
            end = t_end;
            part = (t_end - node_time[k]) * (1.0 + 1e-12);
            part = part < whole ? part : whole;
        }
        const double reach = need + stray * end + chord_error(a, b, k, next);
        if (chord_keeps(from, to - from, part, whole, reach)) {
            if (next == last) {
                return true;
            }
            from = to;
            k = next;
            next = last;
        } else if (next == k + 1) {
            return false;
        } else {
            next = k + (next - k) / 2;
        }
    }
}

}  // namespace flightweave::detail
