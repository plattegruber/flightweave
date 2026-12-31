// Internal, release B. Module "retreat": the certified way out of a corridor.
//
// Next to a turning body neither "hold the velocity" nor "brake to the owner's velocity" is safe:
// both leave the socket moving away sideways. So the contingency of an agent in a corridor has two
// more stages than release A's (guidance.h, Approach):
//
//   orders in flight | commit a, dt | coast ac, Tc | retreat A, T | brake to V at the brake b | V
//
// with Tc = order_grace_ticks * dt. That is exactly what the order says and what reference()
// flies when nothing follows it: WHAT IS CERTIFIED IS WHAT IS ORDERED. A body that answers late is
// covered against the owner by certifying the same plan a second time with the retreat beginning
// response_delay later; the published path is the first. (Against the other agents the lag is
// covered by the tracking tolerance alone; design-b.md, section 15.) At most max_latency_ticks + 4
// = max_path_segments pieces of constant acceleration, so it is an ordinary Path: every other body
// is checked against it by the sweeps of release A. This module builds it and proves the one thing
// they cannot: that it keeps clear of the OWNER.
//
// THE CERTIFICATE. At every instant t of the path, one of the two holds:
//   outside     |b - o| >= S + growth(t):  release A's gap to the full owner
//   in funnel   funnel_room(shoe) >= lost(t)
// and from the last instant in the funnel on it is outside, through the brake and for `dwell`
// after it. The owner is taken at constant velocity and constant angular velocity; what that and
// the pilot may be wrong by is
//   growth(t) = slip + drift * t + uncertainty * t^2 / 2 + brake_uncertainty * s^2 / 2
// (s the time since the brake began)
// and the shoe is taken to turn with the owner from its present attitude error on.
// It is a proof for the whole path and not for samples of it: see check_retreat().
#pragma once

#include <cstdint>
#include <span>

#include "flightweave/math.h"
#include "model.h"

namespace flightweave::detail {

struct RetreatQuery {
    // The body now, realised.
    Vec3 position{};                  // m
    Vec3 velocity{};                  // m/s
    std::span<const Vec3> in_flight;  // m/s^2, one per latency tick (path.h, in_flight_schedule)
    double dt = 0;                    // s
    Vec3 commit{};                    // m/s^2, the candidate's own acceleration
    double commit_time = 0;           // s; dt, or 0 for what is left of an earlier plan
    double coast_time = 0;            // s, Tc
    double response = 0;              // s: how much later the retreat may begin; 0 or more
    RigidState owner{};               // now
    SocketShape shape{};
    Vec3 arm{};                       // m, reference axes: R Q c now
    double tilt = 0;                  // rad, attitude error now, whatever it is: it moves the shoe
                                      // by at most tilt * |arm|, a chord being no longer than its
                                      // arc
    double keep_out = 0;              // m, S
    double brake = 0;                 // m/s^2, the contingency brake b, against the motion only
    double push = 0;                  // m/s^2, the most that coast and retreat may ask for: what
                                      // the body has in every direction (Planning::retreat_push)
    double speed_cap = 0;             // m/s, relative to V, that the retreat stays below if it can; > 0
    double uncertainty = 0;           // m/s^2
    double brake_uncertainty = 0;     // m/s^2, on top of it from the beginning of the brake on: a
                                      // pilot errs by a share of what it does, and the brake may
                                      // be stronger than the push
    // m and m/s: how far off the place and the velocity may be to which the orders in flight take
    // the body. 0 unless ticks were lost (ApproachHead, approach.h).
    double slip = 0;
    double drift = 0;
    double dwell = 0;                 // s
    double radius = 0;                // m, of the agent: Path::radius
};

struct Retreat {
    bool certified = false;
    // m, the least funnel_room - lost along the path; infinity if it is outside all the time. If it
    // does not end outside, no more than what is missing there, < 0: certified exactly when this
    // is >= 0.
    double margin = -infinity;
    Vec3 coast{};             // m/s^2, ac
    Vec3 retreat{};           // m/s^2, A
    double retreat_time = 0;  // s, T; of plan_retreat() 0 for the plain plan and for no other
    Path path{};
    // m, slip + drift t of the query at the end of the path: after lost ticks it is that much less
    // sure where the way out leads, for the others too (DockView::astray, late_by() in select.h).
    double astray = 0;
};

// Checks one given plan: `query.commit` and in-flight pieces, then these. `rest` and `brake` are
// those of the plan (for an old one they may differ from what is planned now). Used for what is
// left of the last plan, and by plan_retreat for its own.
//
// Interval by interval, from t = 0 to rest_time: a step h of 0.05 s while t < 0.5 s and of 0.1 s
// after, cut short where a piece of the path ends, so that the acceleration a is constant in each.
// With d = b - o - V t at the two ends, an interval is
//   outside    if (distance of the chord d(t) .. d(t + h) from the centre) - |a| h^2 / 8
//              >= S + growth(t + h)
//   in funnel  else; with y the shoe in the owner's axes at both ends, vr the larger speed
//              relative to V and D the larger |d|, plus |a| h^2 / 8:
//     curve = (|a| + 2 |w| (vr + |w| D) + |w|^2 D) h^2 / 8
//     lost  = growth(t + h) + curve + tilt |arm|              (no tilt at t = 0)
//     room  = min(depth + funnel_depth - lost,
//                 funnel_radius + funnel_slope x - side - lost (1 + funnel_slope))
//     x     = depth, or 0 at both ends if the depth is negative at either
// In between the path strays from its chord by at most a second derivative times h^2 / 8: a seen
// from the centre, `curve` seen from the turning socket. The chord itself is measured for
// "outside", which is not convex, and lies in the funnel when its ends do, because the funnel is
// convex on either side of depth 0. An interval that begins in the funnel and ends outside has to
// pass one of the two as a whole.
// Certified: every room >= 0, outside from some interval on without a break, and through the dwell
// (again the chord: a plan made for an older velocity of the owner drifts) |d| >= S + growth(
// rest_time + dwell). At most 400 intervals: a path that has not been walked to its end
// by then is not certified.
// With query.response > 0 all of this holds for two paths, the plan and the plan with coast_time
// + response; margin is the smaller of the two, `path` and the times are those of the first. The
// chord between the places where the two end has to be outside too, less what the ends of the plans
// in between may be off it: the two ends may be outside and the way from one to the other not.
Retreat check_retreat(const RetreatQuery& query, Vec3 coast, Vec3 retreat, double retreat_time,
                      Vec3 rest, double brake);

// The way out after the candidate acceleration `query.commit`.
//   1. The plain plan: coast 0, retreat_time 0. If it is outside from beginning to end it is
//      taken: it is exactly release A's contingency, and an agent that holds it can become
//      ordinary again.
//   2. Else, with r1, r2 the positions relative to the centre at the beginning and end of the
//      coast, and v2 the velocity at its end relative to V + w x r2:
//        ac = w x (w x r1), |ac| <= push        it turns with the owner
//        ff = w x (w x r2) + 2 w x v2
//        N  = the axis at that time
//        room = way along N from r2 to |r| = S
//        L  = push, or speed_cap^2 / (2 room) if that is less
//      For each lead q of 1/2, 1/4, 3/4, 0, 1 (how much of the axis's turning is followed), three
//      rounds of
//        T = (u + sqrt(u^2 + 2 a room)) / a,  u = max(0, -v2 . N)        (first a = L)
//        d = N + (w x N) (2/3) q T
//        a = the larger root of |ff + a d| = L;  none, or below 1e-3: next lead
//      give A = ff + a d. T is then lengthened in steps of 0.25 s, at most 24, from where the
//      path is outside for good (0.05 s at least), until the brake after it keeps outside too, for
//      both beginnings of the retreat (query.response) and those in between.
//      What the turning gives and the lengthening come on top of the speed L was chosen for. If the
//      retreat ends faster than speed_cap, it is planned again with L (0.98 speed_cap / speed)^2,
//      at most three times.
//   Of the certified ones, one that stays below speed_cap goes before one that does not; of these
//   the largest margin wins, the earlier one on a tie. If no lead has a push at all:
//   the coast, and 0.05 s of no acceleration in place of the retreat.
// Not certified: `margin` is the best that was found and `path` belongs to it, so that the
// callers can still take the least bad.
Retreat plan_retreat(const RetreatQuery& query);

}  // namespace flightweave::detail
