#include "flightweave_host/clearance.h"

#include <algorithm>
#include <cmath>

namespace fwhost {

using flightweave::dot;
using flightweave::length;
using flightweave::length_squared;

const char* describe(BodyKind kind) {
    switch (kind) {
        case BodyKind::Agent: return "agent";
        case BodyKind::Obstacle: return "obstacle";
        case BodyKind::Intruder: return "intruder";
        case BodyKind::None: break;
    }
    return "none";
}

double chord_min_distance(Vec3 r0, Vec3 r1, double* t) {
    const Vec3 d = r1 - r0;
    const double dd = length_squared(d);
    double s = 0.0;
    if (dd > 0.0) s = std::clamp(-dot(r0, d) / dd, 0.0, 1.0);
    if (t != nullptr) *t = s;
    return length(r0 + d * s);
}

SweptDistance swept_min_distance(Vec3 r0, Vec3 v0, Vec3 r1, Vec3 v1, double h,
                                 double tolerance) {
    SweptDistance result;
    if (!(h > 0.0)) {
        result.distance = std::min(length(r0), length(r1));
        return result;
    }
    // Cubic through both ends: r(u) = r0 + u h v0 + u^2 c2 + u^3 c3, u in [0,1].
    const Vec3 d = r1 - r0;
    const Vec3 c2 = d * 3.0 - (v0 * 2.0 + v1) * h;
    const Vec3 c3 = (v0 + v1) * h - d * 2.0;
    // Second derivative with respect to u is linear in u; its largest magnitude is at an end.
    const double bend = std::max(length(c2 * 2.0), length(c2 * 2.0 + c3 * 6.0));
    std::uint32_t pieces = 1;
    if (tolerance > 0.0 && bend / 8.0 > tolerance) {
        const double wanted = std::ceil(std::sqrt(bend / (8.0 * tolerance)));
        pieces = static_cast<std::uint32_t>(std::min(wanted, 65536.0));
    }
    const double n = static_cast<double>(pieces);
    const double bound = bend / (8.0 * n * n);
    const auto at = [&](double u) { return r0 + v0 * (u * h) + c2 * (u * u) + c3 * (u * u * u); };
    double best = flightweave::infinity;
    double best_u = 0.0;
    Vec3 a = r0;
    for (std::uint32_t k = 0; k < pieces; ++k) {
        const double u1 = static_cast<double>(k + 1) / n;
        const Vec3 b = (k + 1 == pieces) ? r1 : at(u1);
        double t = 0.0;
        const double distance = chord_min_distance(a, b, &t);
        if (distance < best) {
            best = distance;
            best_u = (static_cast<double>(k) + t) / n;
        }
        a = b;
    }
    result.distance = std::max(0.0, best - bound);
    result.fraction = best_u;
    result.bound = bound;
    result.pieces = pieces;
    return result;
}

namespace {

void consider(GapRecord& record, double gap, Id first, BodyKind kind, Id other,
              std::uint64_t tick, double time) {
    if (gap < record.gap) {
        record.gap = gap;
        record.first = first;
        record.other_kind = kind;
        record.other = other;
        record.tick = tick;
        record.time = time;
    }
}

void consider(Nearest& nearest, double gap, BodyKind kind, Id id) {
    if (gap < nearest.gap) {
        nearest.gap = gap;
        nearest.kind = kind;
        nearest.id = id;
    }
}

}  // namespace

ClearanceReport check_clearance(const Scenario& scenario, const Recording& recording,
                                const ClearanceOptions& options) {
    ClearanceReport report;
    const std::size_t n = recording.ids.size();
    report.per_agent.resize(n);
    for (std::size_t i = 0; i < n; ++i) report.per_agent[i].first = recording.ids[i];
    if (recording.frames.empty() || scenario.agents.size() != n) return report;
    if (options.keep_per_agent) report.nearest.resize(recording.frames.size());

    for (std::size_t f = 0; f < recording.frames.size(); ++f) {
        // The first frame is checked as an instant; every later one as the substep to it.
        const Frame& end = recording.frames[f];
        const Frame& begin = recording.frames[f == 0 ? 0 : f - 1];
        if (end.agents.size() != n || begin.agents.size() != n) continue;
        const double h = f == 0 ? 0.0 : end.time - begin.time;
        std::vector<Nearest> nearest(options.keep_per_agent ? n : 0);
        if (f > 0) ++report.substeps;

        const auto record = [&](GapRecord& by_kind, std::size_t i, BodyKind kind, Id other,
                                std::size_t other_index, const SweptDistance& swept, double radii) {
            const double gap = swept.distance - radii;
            const double time = begin.time + swept.fraction * h;
            consider(report.overall, gap, recording.ids[i], kind, other, end.tick, time);
            consider(by_kind, gap, recording.ids[i], kind, other, end.tick, time);
            consider(report.per_agent[i], gap, recording.ids[i], kind, other, end.tick, time);
            if (kind == BodyKind::Agent) {
                consider(report.per_agent[other_index], gap, other, kind, recording.ids[i],
                         end.tick, time);
            }
            if (options.keep_per_agent) {
                consider(nearest[i], gap, kind, other);
                if (kind == BodyKind::Agent) {
                    consider(nearest[other_index], gap, BodyKind::Agent, recording.ids[i]);
                }
            }
            report.largest_bound = std::max(report.largest_bound, swept.bound);
            ++report.pair_checks;
        };

        for (std::size_t i = 0; i < n; ++i) {
            const AgentSample& i0 = begin.agents[i];
            const AgentSample& i1 = end.agents[i];
            const double ri = scenario.agents[i].radius;
            for (std::size_t j = i + 1; j < n; ++j) {
                const AgentSample& j0 = begin.agents[j];
                const AgentSample& j1 = end.agents[j];
                const SweptDistance swept =
                    swept_min_distance(i0.position - j0.position, i0.velocity - j0.velocity,
                                       i1.position - j1.position, i1.velocity - j1.velocity, h,
                                       options.tolerance);
                record(report.agent_agent, i, BodyKind::Agent, recording.ids[j], j, swept,
                       ri + scenario.agents[j].radius);
            }
            for (const ObstacleSpec& obstacle : scenario.obstacles) {
                const SweptDistance swept =
                    swept_min_distance(i0.position - obstacle.center, i0.velocity,
                                       i1.position - obstacle.center, i1.velocity, h,
                                       options.tolerance);
                record(report.agent_obstacle, i, BodyKind::Obstacle, obstacle.id, 0, swept,
                       ri + obstacle.radius);
            }
            // The intruder's own motion comes from the scenario, not from the recording.
            const IntruderState at_end = intruder_at(scenario, end.time);
            if (at_end.present) {
                const IntruderState at_begin = intruder_at(scenario, begin.time);
                SweptDistance swept;
                if (at_begin.present && f > 0) {
                    swept = swept_min_distance(i0.position - at_begin.position,
                                               i0.velocity - at_begin.velocity,
                                               i1.position - at_end.position,
                                               i1.velocity - at_end.velocity, h,
                                               options.tolerance);
                } else {
                    // It appeared at this tick: there is no earlier relative position.
                    swept.distance = length(i1.position - at_end.position);
                    swept.fraction = 1.0;
                }
                record(report.agent_intruder, i, BodyKind::Intruder, scenario.intruder.id, 0,
                       swept, ri + at_end.radius);
            }
        }
        if (options.keep_per_agent) report.nearest[f] = std::move(nearest);
    }
    return report;
}

}  // namespace fwhost
