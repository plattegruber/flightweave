// Module "sweep": conservative closest approach of two piecewise-constant-acceleration
// paths. See sweep.h for the contract.
//
// THE BOUND. On a piece [t0, t1] of length h on which both paths have constant acceleration,
// the relative position is a parabola. With s = (t - t0) / h, r0 and r1 its end points and
// a the relative acceleration,
//
//     r(s) = r0 + s (r1 - r0) - (a h^2 / 2) s (1 - s)
//
// so the curve never leaves the chord by more than e = |a| h^2 / 8 (the bump is largest at
// s = 1/2). Hence, for every t of the piece,
//
//     |r(t)| >= (closest distance of the chord to the origin) - e                       (1)
//
// and the true minimum distance is at most (chord distance) + e, because the curve point
// at the chord's closest parameter is within e of it. A reported bound is therefore at
// most 2 e below the true minimum of its piece.
//
// GROWING RADII. Keep-out radii may grow with time: R(t) = radius + growth t + growth2
// t^2 / 2. With growth2 >= 0, R is convex and lies under its secant across the piece, and
// the curve lies within e of the chord taken at the same fraction u of the piece (a
// quadratic minus its secant), so on the piece
//
//     gap(t) >= |r0 + (r1 - r0) u| - (R(t0) + (R(t1) - R(t0)) u) - e
//
// whose minimum over u in [0, 1] has a closed form (growing_closest): the chord and the
// growth are minimised together. At that u the true gap is at most the bound plus
// 2 e + growth2 h^2 / 8 (the secant is that far above R at most), which is the slack. A
// linear growth, however fast, costs no slack at all.
//
// Where the radius sum grows at least as fast as the centres can approach each other
// anywhere on the piece (R'(t0) >= the larger relative speed of its two ends), the gap does
// not increase across the piece: its minimum is the value at the end, one exact evaluation,
// whatever growth2 is. A quadratic growth is in that state from t = (relative speed) /
// growth2 on, so only the time before that is refined, at growth2 h^2 / 8 a piece.
//
// (As first written the bound was (smallest chord distance) - (largest radius sum of the
// piece), with the whole variation of the radius sum as slack. A piece was then halved until
// growth * h was inside the tolerance: a cost proportional to growth / tolerance, which
// Contact::velocity_uncertainty = 1e12, a value validation accepts, turned into 2^40 leaves.
// That bound is still what a shrinking radius sum (growth2 < 0, which nothing in the
// library produces) is swept with.)
//
// REFINEMENT. A piece is a leaf when
//     its bound shows the required gap, or
//     its total slack 2 e + growth2 h^2 / 8 is within the tolerance, or
//     a violation has already been found earlier in time and the bound cannot lower the
//       smallest gap found so far (it then changes nothing in the result),
// otherwise it is halved, earlier half first. Consequences:
//     * every reported gap is a lower bound on the true gap (never the reverse);
//     * when the reported gap is below `required_gap` it is within `tolerance` of the true
//       minimum over the interval; when it is not, the pair is clear and the gap is merely a
//       lower bound (pass required_gap = infinity to get the minimum itself to tolerance);
//     * swapping the two paths gives bit-identical results: each path is evaluated on its
//       own as a function of time only, and every relative quantity is then an exact
//       negation of its mirror image, which squares and dot products do not see.
#include "sweep.h"

#include "path.h"

namespace flightweave::detail {
namespace {

// Tolerances below this are not refined to: the cost grows with 1 / sqrt(tolerance) for
// curvature and 1 / tolerance for growing radii. The bound stays one-sided regardless.
constexpr double min_tolerance = 1e-6;  // m
// Halvings of one piece. 2^-40 of the longest piece is far below any tolerance above; the
// cap only guards against pathological input.
constexpr int max_depth = 40;
// Relative speeds below this in the unaccelerated tails count as "at relative rest" when
// the sweep runs to infinity. Two paths braked to the same rest velocity end with velocities
// that agree only to rounding (v + a T), and without this a residue of 1e-16 m/s would
// carry any pair together after 1e17 s. One nanometre per second is one metre in thirty
// years; finite intervals are never treated this way.
constexpr double rest_speed = 1e-9;  // m/s

// One path, evaluated at non-decreasing times. The cursor keeps the state at the start of
// the current segment, so a state is always p0 + v0 tau + a tau^2 / 2 from a segment start:
// a function of the path and the time alone.
struct Track {
    const Path* path = nullptr;
    std::uint32_t index = 0;   // current segment; == count in the unaccelerated tail
    double begin = 0;          // s, start of the current segment
    double end = 0;            // s, its end; infinity in the tail
    PathState at_begin{};
    Vec3 acceleration{};

    explicit Track(const Path& p) : path(&p), at_begin{p.position, p.velocity} { load(); }

    std::uint32_t count() const {
        const auto capacity = static_cast<std::uint32_t>(path->segments.size());
        return path->count < capacity ? path->count : capacity;
    }
    void load() {
        if (index < count()) {
            acceleration = path->segments[index].acceleration;
            end = begin + path->segments[index].duration;  // same sums as Path::rest_time
        } else {
            acceleration = Vec3{};
            end = infinity;
        }
    }
    // Moves to the segment that contains [t, ...): a time on a boundary belongs to the
    // later segment.
    void seek(double t) {
        while (t >= end) {
            // The stored duration, not end - begin: the state at a boundary is then the
            // same bits state_at() computes.
            const double duration = path->segments[index].duration;
            at_begin.position = at_begin.position + at_begin.velocity * duration +
                                acceleration * (0.5 * duration * duration);
            at_begin.velocity = at_begin.velocity + acceleration * duration;
            begin = end;
            ++index;
            load();
        }
    }
    // State at t within (or at the end of) the current segment.
    PathState at(double t) const {
        const double tau = t - begin;
        return {at_begin.position + at_begin.velocity * tau + acceleration * (0.5 * tau * tau),
                at_begin.velocity + acceleration * tau};
    }
};

struct RadiusRange {
    double low = 0;
    double high = 0;
};

// Smallest and largest value of q(t) = r + g t + g2 t^2 / 2 on [t0, t1]; t1 may be infinite.
RadiusRange radius_range(double r, double g, double g2, double t0, double t1) {
    const auto value = [&](double t) { return r + g * t + g2 * (0.5 * t * t); };
    const double first = value(t0);
    RadiusRange range{first, first};
    const auto include = [&range](double q) {
        if (q < range.low) range.low = q;
        if (q > range.high) range.high = q;
    };
    if (is_finite(t1)) {
        include(value(t1));
    } else if (g2 > 0.0 || (g2 == 0.0 && g > 0.0)) {
        range.high = infinity;
    } else if (g2 < 0.0 || g < 0.0) {
        range.low = -infinity;
    }
    // A turning point inside the interval (only when the two growth terms oppose).
    if (g2 != 0.0) {
        const double turn = -g / g2;
        if (turn > t0 && turn < t1) {
            include(value(turn));
        }
    }
    return range;
}

// Smallest value of |p0 + (p1 - p0) u| - rise * u over u in [0, 1], and where: a chord of
// the relative position against a radius sum that changes by `rise` across it, linearly. The
// function is convex (a norm of an affine function, minus a linear one), so the clamped
// stationary point is the minimum; the two ends are compared as well, so that rounding in
// the stationary point can only ever cost accuracy inside the piece, never at an end.
struct GrowingClosest {
    double value = 0;      // m
    double parameter = 0;  // u
};
GrowingClosest growing_closest(Vec3 p0, Vec3 p1, double rise) {
    const Vec3 d = p1 - p0;
    const double dd = length_squared(d);
    const auto value = [&](double u) {
        // At the far end p1 itself: p0 + 1 * (p1 - p0) need not round back to it.
        const Vec3 at = u == 1.0 ? p1 : (u == 0.0 ? p0 : p0 + d * u);
        return length(at) - rise * u;
    };
    GrowingClosest best{value(0.0), 0.0};
    const double at_end = value(1.0);
    if (at_end < best.value) {
        best = {at_end, 1.0};
    }
    if (!(dd > 0.0)) {
        return best;
    }
    const double span = std::sqrt(dd);
    if (!(rise < span) || !(rise > -span)) {
        return best;  // the radius outruns the motion: monotone across the piece
    }
    // With u* the foot of the origin on the chord's line and q its distance from it,
    // |p0 + d u| = sqrt(q^2 + dd (u - u*)^2); the derivative equals `rise` at
    // u = u* + rise q / (span sqrt(dd - rise^2)).
    const double foot = -dot(p0, d) / dd;
    const double q = length(cross(p0, d)) / span;
    const double u = foot + rise * q / (span * std::sqrt(dd - rise * rise));
    if (u > 0.0 && u < 1.0) {
        const double inside = value(u);
        if (inside < best.value) {
            best = {inside, u};
        }
    }
    return best;
}

// The first u in [0, upto] at which |p0 + (p1 - p0) u| - rise * u is down to `reach`: where
// the bound of a piece with a changing radius sum stops showing the required gap. Only
// called when the value at `upto` is below `reach`. The smaller root of
//     |p0 + d u|^2 = (reach + rise u)^2
// in the form that does not cancel; anything rounding makes of it falls back to 0, the
// start of the piece, which is never later than the truth.
double growing_entry(Vec3 p0, Vec3 p1, double rise, double reach, double upto) {
    const Vec3 d = p1 - p0;
    const double c = length_squared(p0) - reach * reach;
    if (!(c > 0.0) || !(reach > 0.0)) {
        return 0.0;  // inside from the start (or nothing sensible to solve)
    }
    const double a = length_squared(d) - rise * rise;
    const double b = dot(p0, d) - reach * rise;
    const double discriminant = b * b - a * c;
    if (!(discriminant >= 0.0)) {
        return 0.0;
    }
    const double denominator = -b + std::sqrt(discriminant);
    if (!(denominator > 0.0)) {
        return 0.0;
    }
    const double u = c / denominator;
    if (!(u > 0.0) || !(u <= upto) || !(reach + rise * u >= 0.0)) {
        return 0.0;
    }
    return u;
}

struct Sweeper {
    Track a;
    Track b;
    // Radius sum r + g t + g2 t^2 / 2 of the pair.
    double radius = 0;
    double growth = 0;
    double growth2 = 0;
    double required = 0;
    double tolerance = 0;
    Clearance result{};

    Sweeper(const Path& pa, const Path& pb, double required_gap, double tol)
        : a(pa),
          b(pb),
          radius(pa.radius + pb.radius),
          growth(pa.growth + pb.growth),
          growth2(pa.growth2 + pb.growth2),
          required(required_gap),
          tolerance(tol > min_tolerance ? tol : min_tolerance) {}

    double radius_value(double t) const { return radius + growth * t + growth2 * (0.5 * t * t); }

    PathState relative(double t) const {
        const PathState sa = a.at(t);
        const PathState sb = b.at(t);
        return {sa.position - sb.position, sa.velocity - sb.velocity};
    }

    // Whether the radius sum grows at least as fast as the centres can approach, everywhere
    // on a piece that starts at t0 with relative states r0 and r1 at its ends. With
    // growth2 >= 0 the growth rate is smallest at t0; the relative speed of a piece of
    // constant relative acceleration is largest at one of its ends (it is convex in time).
    bool outrun(double t0, const PathState& r0, const PathState& r1) const {
        const double rate = growth + growth2 * t0;
        const double v0 = length_squared(r0.velocity);
        const double v1 = length_squared(r1.velocity);
        return rate > 0.0 && rate * rate >= (v0 > v1 ? v0 : v1);
    }

    // On a piece [t0, t1] across which the gap does not increase and at whose end it is
    // below the required gap: a time at which it still shows the required gap, within a
    // rounding of the first time it does not (t0 if it never shows it). Never later than
    // the first loss.
    double first_below(double t0, const PathState& r0, double t1) const {
        if (!(length(r0.position) - radius_value(t0) >= required)) {
            return t0;
        }
        double lo = t0;
        double hi = t1;
        for (int k = 0; k < 64; ++k) {
            const double middle = lo + 0.5 * (hi - lo);
            if (!(middle > lo) || !(middle < hi)) {
                break;
            }
            if (length(relative(middle).position) - radius_value(middle) >= required) {
                lo = middle;
            } else {
                hi = middle;
            }
        }
        return lo;
    }

    // Rate at which the centres approach, never negative.
    static double closing(const PathState& rel) {
        const double distance = length(rel.position);
        if (!(distance > 0.0)) {
            return length(rel.velocity);
        }
        const double rate = -dot(rel.position, rel.velocity) / distance;
        return rate > 0.0 ? rate : 0.0;
    }

    // On a piece of uniform relative motion r + v t with a constant radius sum, the first
    // local time in [0, closest] at which the centre distance is down to `reach`
    // (= required gap + radii): the smaller root of |r + v t|^2 = reach^2. Only called when
    // the distance at `closest` is below `reach`; anything rounding makes of that falls back
    // to an end of the range.
    static double entry_time(const PathState& rel, double closest, double reach) {
        const double rr = length_squared(rel.position);
        if (rr <= reach * reach) {
            return 0.0;  // already inside at the start of the piece
        }
        const double vv = length_squared(rel.velocity);
        const double rv = dot(rel.position, rel.velocity);
        const double discriminant = rv * rv - vv * (rr - reach * reach);
        if (!(vv > 0.0) || !(discriminant >= 0.0)) {
            return closest;
        }
        const double t = (-rv - std::sqrt(discriminant)) / vv;
        if (!(t > 0.0)) {
            return 0.0;
        }
        return t < closest ? t : closest;
    }

    // Records a leaf: `bound` holds on the whole leaf and is attained (as a bound) at
    // `time`, where the relative state is `rel`. If the bound does not show the required
    // gap, the leaf is clear up to `not_clear_from` at least.
    void leaf(double bound, double not_clear_from, double time, const PathState& rel) {
        if (bound < result.gap) {  // strict: the earliest of equal bounds is kept
            result.gap = bound;
            result.time = time;
            result.closing_speed = closing(rel);
        }
        if (!(bound >= required) && result.clear) {
            result.clear = false;
            result.violation_time = not_clear_from;
        }
    }

    // A single instant.
    void point(double t) {
        // (leaf() takes the instant itself as the start of any violation.)
        const PathState rel = relative(t);
        const RadiusRange range = radius_range(radius, growth, growth2, t, t);
        leaf(length(rel.position) - range.high, t, t, rel);
    }

    // The unaccelerated tail [t0, infinity): one exact evaluation.
    void tail(double t0) {
        PathState rel = relative(t0);
        if (length_squared(rel.velocity) <= rest_speed * rest_speed) {
            rel.velocity = Vec3{};  // at relative rest; see rest_speed
        }
        const RadiusRange range = radius_range(radius, growth, growth2, t0, infinity);
        if (!is_finite(range.high)) {
            // A keep-out that grows for ever eventually reaches anything. Callers bound the
            // interval for uncertain movers (design 4.7, check F); there is nothing finite
            // to report here.
            leaf(-infinity, t0, infinity, PathState{});
            return;
        }
        const LinearApproach closest =
            linear_approach(rel.position, rel.velocity, 0.0, infinity);
        const double bound = closest.distance - range.high;
        // The radius sum is constant here (it neither grows nor, being a tail, is it worth
        // modelling as shrinking), so the start of the violation is exact.
        const double from =
            bound >= required ? t0
                              : t0 + entry_time(rel, closest.time, required + range.high);
        if (!is_finite(closest.time)) {
            leaf(bound, from, infinity, PathState{});
            return;
        }
        const PathState there{rel.position + rel.velocity * closest.time, rel.velocity};
        leaf(bound, from, t0 + closest.time, there);
    }

    // A finite piece [t0, t1] inside one segment of each path. r0, r1: relative states at
    // its ends.
    void piece(double t0, const PathState& r0, double t1, const PathState& r1, int depth) {
        const double h = t1 - t0;
        const Vec3 relative_acceleration = a.acceleration - b.acceleration;
        const double curvature = length(relative_acceleration);

        double distance = 0;   // lower bound on the centre distance over the piece
        double slack = 0;      // how far that bound can be below the true minimum
        double local = 0;      // s after t0, where the bound is attained
        if (curvature == 0.0) {
            const LinearApproach closest = linear_approach(r0.position, r0.velocity, 0.0, h);
            distance = closest.distance;
            local = closest.time;
        } else {
            const ChordClosest closest = chord_closest(r0.position, r1.position);
            const double bump = curvature * h * h * 0.125;
            distance = closest.distance - bump;
            slack = 2.0 * bump;
            local = closest.parameter * h;
        }
        const RadiusRange range = radius_range(radius, growth, growth2, t0, t1);
        double bound = distance - range.high;
        // Where the leaf stops being clear, if it does not show the required gap: exact on a
        // straight piece with a constant radius sum, otherwise its start unless something
        // better is known (a refined leaf is short).
        bool exact_entry = curvature == 0.0 && range.high == range.low;
        double entry_from = t0;
        bool have_entry = false;
        const bool growing = growth != 0.0 || growth2 != 0.0;
        if (growing && growth2 >= 0.0 && outrun(t0, r0, r1)) {
            // The radius sum grows at least as fast as the centres can close anywhere on
            // the piece, so the gap does not increase across it: its smallest value is the
            // one at the end, exactly, and it is first below the required gap at one
            // instant, found by bisection on the gap itself.
            const double r_end = radius_value(t1);
            bound = length(r1.position) - r_end;
            slack = 0.0;
            local = h;
            exact_entry = false;
            if (!(bound >= required) && result.clear) {
                entry_from = first_below(t0, r0, t1);
                have_entry = true;
            }
        } else if (growing && growth2 >= 0.0) {
            // A radius sum that changes across the piece (see GROWING RADII above): the
            // chord and the secant of the radius sum are minimised together.
            const double bump = curvature == 0.0 ? 0.0 : curvature * h * h * 0.125;
            const double r_begin = radius_value(t0);
            const double rise = radius_value(t1) - r_begin;
            const GrowingClosest closest = growing_closest(r0.position, r1.position, rise);
            bound = closest.value - r_begin - bump;
            slack = 2.0 * bump + growth2 * h * h * 0.125;
            local = closest.parameter * h;
            exact_entry = false;
            if (!(bound >= required) && result.clear) {
                entry_from = t0 + h * growing_entry(r0.position, r1.position, rise,
                                                    required + r_begin + bump,
                                                    closest.parameter);
                have_entry = true;
            }
        } else {
            slack += range.high - range.low;
        }

        const double middle = t0 + 0.5 * h;
        const bool shows_required = bound >= required;
        const bool irrelevant = !result.clear && bound >= result.gap;
        const bool fine = !(slack > tolerance) || depth >= max_depth || !(middle > t0) ||
                          !(middle < t1);
        if (shows_required || irrelevant || fine) {
            const double time = t0 + local;
            double from = t0;
            if (!shows_required && result.clear) {
                if (exact_entry) {
                    from = t0 + entry_time(r0, local, required + range.high);
                } else if (have_entry) {
                    from = entry_from;
                }
            }
            leaf(bound, from, time, bound < result.gap ? relative(time) : PathState{});
            return;
        }
        const PathState rm = relative(middle);
        piece(t0, r0, middle, rm, depth + 1);
        piece(middle, rm, t1, r1, depth + 1);
    }

    void run(double t_begin, double t_end) {
        double t0 = t_begin > 0.0 ? t_begin : 0.0;  // also for NaN
        if (!(t_end > t0)) {
            a.seek(t0);
            b.seek(t0);
            point(t0);
            return;
        }
        while (t0 < t_end) {
            a.seek(t0);
            b.seek(t0);
            // Cut at the next segment boundary of either path. The smaller of the two ends
            // does not depend on which path is called `a`.
            double t1 = a.end < b.end ? a.end : b.end;
            if (t_end < t1) {
                t1 = t_end;
            }
            if (!is_finite(t1)) {
                tail(t0);  // both paths are past their last segment and t_end is infinite
                return;
            }
            piece(t0, relative(t0), t1, relative(t1), 0);
            t0 = t1;
        }
    }
};

// Orders two results of the same pair of bodies: smaller gap first, then the earlier time,
// then the larger closing speed. By value only, so the choice does not depend on the order
// in which sphere pairs are visited.
bool worse(const Clearance& x, const Clearance& y) {
    if (x.gap != y.gap) return x.gap < y.gap;
    if (x.time != y.time) return x.time < y.time;
    return x.closing_speed > y.closing_speed;
}

// Whether a compound proxy may be used sphere by sphere: its spin must not carry any sphere
// centre further than the allowance during the interval.
bool rigid_enough(std::span<const SphereAt> spheres, double spin, double duration,
                  double allowance) {
    double reach_squared = 0;
    for (const SphereAt& sphere : spheres) {
        const double d = length_squared(sphere.offset);
        if (d > reach_squared) reach_squared = d;
    }
    const double rate = (spin < 0.0 ? -spin : spin) * std::sqrt(reach_squared);  // m/s
    if (!(rate > 0.0)) {
        return rate == 0.0;  // no motion of any centre; NaN is not rigid
    }
    return rate * duration <= allowance;  // an infinite interval never is
}

}  // namespace

ChordClosest chord_closest(Vec3 r0, Vec3 r1) {
    const Vec3 d = r1 - r0;
    const double dd = length_squared(d);
    if (!(dd > 0.0)) {
        return {length(r0), 0.0};
    }
    double s = -dot(r0, d) / dd;
    if (!(s > 0.0)) {
        s = 0.0;
    } else if (s > 1.0) {
        s = 1.0;
    }
    // At the far end use r1 itself: r0 + 1 * (r1 - r0) need not round back to it.
    const Vec3 closest = s == 1.0 ? r1 : r0 + d * s;
    return {length(closest), s};
}

LinearApproach linear_approach(Vec3 relative_position, Vec3 relative_velocity, double t_begin,
                               double t_end) {
    const double vv = length_squared(relative_velocity);
    const double begin = t_begin;
    if (!(vv > 0.0) || !(t_end > begin)) {
        // No relative motion, or a single instant: the distance at the start. (A velocity
        // without relative motion leaves the position unchanged, and avoids 0 * infinity.)
        const Vec3 at = vv > 0.0 ? relative_position + relative_velocity * begin
                                 : relative_position;
        return {begin, length(at)};
    }
    double t = -dot(relative_position, relative_velocity) / vv;
    if (t > t_end) {
        t = t_end;
    }
    if (!(t > begin)) {
        t = begin;
    }
    if (!is_finite(t)) {
        // Closest approach beyond every finite time (a vanishing velocity on an infinite
        // interval): the distance of the line itself from the origin.
        const Vec3 u = normalized(relative_velocity);
        const Vec3 foot = relative_position - u * dot(relative_position, u);
        return {infinity, length(foot)};
    }
    return {t, length(relative_position + relative_velocity * t)};
}

double projected_gap(const Path& a, const Path& b, double t_end) {
    const Vec3 r0 = a.position - b.position;
    const double distance = length(r0);
    if (!(distance > 0.0) || !(t_end >= 0.0) || !is_finite(t_end) || a.growth != 0.0 ||
        b.growth != 0.0 || a.growth2 != 0.0 || b.growth2 != 0.0) {
        return -infinity;
    }
    const Vec3 u = r0 * (1.0 / distance);
    Track ta(a);
    Track tb(b);
    double least = 0.0;  // m, of (r(t) - r0) . u
    double t = 0.0;
    while (t < t_end) {
        ta.seek(t);
        tb.seek(t);
        double next = ta.end < tb.end ? ta.end : tb.end;
        if (!(next < t_end)) {
            next = t_end;
        }
        const PathState sa = ta.at(t);
        const PathState sb = tb.at(t);
        const double along = dot((sa.position - sb.position) - r0, u);
        const double rate = dot(sa.velocity - sb.velocity, u);
        const double bend = dot(ta.acceleration - tb.acceleration, u);
        const double h = next - t;
        const double at_end = along + h * (rate + 0.5 * bend * h);
        least = at_end < least ? at_end : least;
        if (rate < 0.0 && bend > 0.0 && -rate < bend * h) {
            const double at_turn = along - 0.5 * rate * rate / bend;
            least = at_turn < least ? at_turn : least;
        }
        t = next;
    }
    return distance + least - (a.radius + b.radius);
}

Clearance sweep(const Path& a, const Path& b, double t_begin, double t_end,
                double required_gap, double tolerance) {
    Sweeper sweeper(a, b, required_gap, tolerance);
    sweeper.run(t_begin, t_end);
    return sweeper.result;
}

Clearance sweep_compound(const Path& a, std::span<const SphereAt> a_spheres, double a_spin,
                         const Path& b, std::span<const SphereAt> b_spheres, double b_spin,
                         double t_begin, double t_end, double required_gap, double tolerance,
                         double spin_allowance) {
    // The bounding spheres first: if they show the gap there is nothing to refine.
    const Clearance whole = sweep(a, b, t_begin, t_end, required_gap, tolerance);
    if (whole.clear) {
        return whole;
    }
    const double begin = t_begin > 0.0 ? t_begin : 0.0;
    const double duration = t_end > begin ? t_end - begin : 0.0;
    const bool a_compound =
        !a_spheres.empty() && rigid_enough(a_spheres, a_spin, duration, spin_allowance);
    const bool b_compound =
        !b_spheres.empty() && rigid_enough(b_spheres, b_spin, duration, spin_allowance);
    if (!a_compound && !b_compound) {
        return whole;
    }

    return sweep_spheres(a, a_compound ? a_spheres : std::span<const SphereAt>{}, b,
                         b_compound ? b_spheres : std::span<const SphereAt>{}, t_begin, t_end,
                         required_gap, tolerance);
}

Clearance sweep_spheres(const Path& a, std::span<const SphereAt> a_spheres, const Path& b,
                        std::span<const SphereAt> b_spheres, double t_begin, double t_end,
                        double required_gap, double tolerance) {
    // Every sphere rides its body's path at a fixed offset, with the body's radius growth.
    // A body without spheres is the single "sphere" its path already describes.
    const bool a_compound = !a_spheres.empty();
    const bool b_compound = !b_spheres.empty();
    const std::size_t a_count = a_compound ? a_spheres.size() : 1;
    const std::size_t b_count = b_compound ? b_spheres.size() : 1;
    Clearance result{};
    bool first = true;
    Path pa = a;
    Path pb = b;
    for (std::size_t i = 0; i < a_count; ++i) {
        if (a_compound) {
            pa.position = a.position + a_spheres[i].offset;
            pa.radius = a_spheres[i].radius;
        }
        for (std::size_t j = 0; j < b_count; ++j) {
            if (b_compound) {
                pb.position = b.position + b_spheres[j].offset;
                pb.radius = b_spheres[j].radius;
            }
            const Clearance pair = sweep(pa, pb, t_begin, t_end, required_gap, tolerance);
            const bool clear = (first || result.clear) && pair.clear;
            const double violation = first || pair.violation_time < result.violation_time
                                         ? pair.violation_time
                                         : result.violation_time;
            if (first || worse(pair, result)) {
                result = pair;
            }
            result.clear = clear;
            result.violation_time = violation;
            first = false;
        }
    }
    return result;
}

}  // namespace flightweave::detail
