#include "flightweave_host/intercept.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace fwhost {

using flightweave::dot;
using flightweave::length;

namespace {

// Per-agent minima of the intruder against the baseline.
std::vector<GapRecord> sweep_per_agent(const Scenario& scenario, const Recording& baseline,
                                       double tolerance) {
    const std::size_t n = baseline.ids.size();
    std::vector<GapRecord> result(n);
    if (!scenario.crossing || !scenario.has_intruder || scenario.agents.size() != n) return result;
    for (std::size_t f = 0; f < baseline.frames.size(); ++f) {
        const Frame& end = baseline.frames[f];
        const IntruderState at_end = intruder_at(scenario, end.time);
        if (!at_end.present || end.agents.size() != n) continue;
        const Frame& begin = baseline.frames[f == 0 ? 0 : f - 1];
        const IntruderState at_begin = intruder_at(scenario, begin.time);
        const double h = end.time - begin.time;
        for (std::size_t i = 0; i < n; ++i) {
            SweptDistance swept;
            if (f > 0 && at_begin.present && begin.agents.size() == n) {
                swept = swept_min_distance(begin.agents[i].position - at_begin.position,
                                           begin.agents[i].velocity - at_begin.velocity,
                                           end.agents[i].position - at_end.position,
                                           end.agents[i].velocity - at_end.velocity, h, tolerance);
            } else {
                swept.distance = length(end.agents[i].position - at_end.position);
                swept.fraction = 1.0;
            }
            const double gap = swept.distance - scenario.agents[i].radius - at_end.radius;
            if (gap < result[i].gap) {
                result[i].gap = gap;
                result[i].first = baseline.ids[i];
                result[i].other_kind = BodyKind::Intruder;
                result[i].other = scenario.intruder.id;
                result[i].tick = end.tick;
                result[i].time = begin.time + swept.fraction * h;
            }
        }
    }
    return result;
}

GapRecord smallest(const std::vector<GapRecord>& records) {
    GapRecord best;
    for (const GapRecord& record : records) {
        if (record.gap < best.gap) best = record;
    }
    return best;
}

}  // namespace

GapRecord sweep_intruder(const Scenario& scenario, const Recording& baseline, double tolerance) {
    return smallest(sweep_per_agent(scenario, baseline, tolerance));
}

InterceptAnalysis analyze_intercept(const Scenario& scenario, const Recording& baseline) {
    InterceptAnalysis result;
    result.has_intruder = scenario.has_intruder;
    result.required_gap = scenario.min_surface_gap;
    if (!scenario.has_intruder || baseline.frames.empty()) return result;

    result.nominal = sweep_intruder(with_crossing(scenario, true, 0.0), baseline);
    result.nominal_intercepts = result.nominal.gap < result.required_gap;

    const double speed = length(scenario.intruder.velocity);
    if (!(speed > 0.0) || baseline.physics_hz <= 0) return result;
    const Vec3 along = scenario.intruder.velocity * (1.0 / speed);
    const double hz = static_cast<double>(baseline.physics_hz);

    struct Candidate {
        double off_track = flightweave::infinity;
        double shift = 0;
    };
    std::vector<Candidate> candidates;
    double nearest = flightweave::infinity;
    for (const Frame& frame : baseline.frames) {
        for (const AgentSample& sample : frame.agents) {
            const Vec3 offset = sample.position - scenario.intruder.position;
            const double distance_along = dot(offset, along);
            if (distance_along < 0.0) continue;  // behind the point where it appears
            const double appears = frame.time - distance_along / speed;
            if (appears < 0.0) continue;  // it would have to appear before the run began
            Candidate candidate;
            candidate.off_track = length(offset - along * distance_along);
            candidate.shift = std::round((appears - scenario.intruder.appears) * hz) / hz;
            if (candidate.off_track < nearest + 0.5) {
                nearest = std::min(nearest, candidate.off_track);
                candidates.push_back(candidate);
            }
        }
    }
    const Candidate* best = nullptr;
    for (const Candidate& candidate : candidates) {
        if (candidate.off_track > nearest + 0.5) continue;
        if (best == nullptr || std::fabs(candidate.shift) < std::fabs(best->shift) ||
            (std::fabs(candidate.shift) == std::fabs(best->shift) &&
             candidate.off_track < best->off_track)) {
            best = &candidate;
        }
    }
    if (best == nullptr) return result;

    const Scenario shifted = with_crossing(scenario, true, best->shift);
    const std::vector<GapRecord> per_agent = sweep_per_agent(shifted, baseline, 1e-4);
    result.shift = best->shift;
    result.shifted = smallest(per_agent);
    for (const GapRecord& record : per_agent) {
        if (record.gap < result.required_gap) ++result.shifted_agents_inside;
    }
    result.shift_found = result.shifted.gap < result.required_gap;
    return result;
}

}  // namespace fwhost
