// Module "bounds": the samples a path is known by when pairs are tested. See bounds.h.
#include "bounds.h"

namespace flightweave::detail {
namespace {

// m. The rounding of a path's positions, in the samples and in the sweep, however far from the
// origin it is or gets: some forty units in the last place of the largest it can reach. More
// for the acceleration, whose moments chord_error() takes differences of.
double rounding(Vec3 position, Vec3 velocity, double acceleration) {
    const auto size = [](Vec3 v) { return std::fabs(v.x) + std::fabs(v.y) + std::fabs(v.z); };
    constexpr double t = node_time.back();
    return 1e-14 * (size(position) + size(velocity) * t) + 1e-13 * acceleration * t * t;
}

// The integrals of |a|, |a| t and |a| t^2 from the start of a path.
struct Integrals {
    double zeroth = 0;
    double first = 0;
    double second = 0;

    // Adds an acceleration of constant size over [t0, t1].
    void add(double size, double t0, double t1) {
        zeroth += size * (t1 - t0);
        first += size * (t1 * t1 - t0 * t0) * 0.5;
        second += size * (t1 * t1 * t1 - t0 * t0 * t0) * (1.0 / 3.0);
    }

    // The error (1) of bounds.h for the chord from the start to this node.
    double from_start(std::size_t node) const {
        const double error = node > 0 ? first - second * chord_rate[0][node] : 0.0;
        return error > 0.0 ? error : 0.0;  // (below zero by rounding only)
    }
};

}  // namespace

PathBounds path_bounds(const Path& path) {
    PathBounds out;
    out.usable = path.growth == 0.0 && path.growth2 == 0.0;
    if (!out.usable) {
        return out;
    }
    const auto capacity = static_cast<std::uint32_t>(path.segments.size());
    const std::uint32_t count = path.count < capacity ? path.count : capacity;
    Vec3 position = path.position;  // at the start of segment k, `begin` seconds in
    Vec3 velocity = path.velocity;
    double begin = 0.0;
    double largest = 0.0;  // m/s^2
    Integrals bending;     // up to `begin`
    std::size_t node = 0;
    for (std::uint32_t k = 0; k < count && node < path_nodes; ++k) {
        const Segment& segment = path.segments[k];
        const double end = begin + segment.duration;
        const double size = length(segment.acceleration);
        largest = size > largest ? size : largest;
        for (; node < path_nodes && node_time[node] < end; ++node) {
            const double tau = node_time[node] - begin;
            Integrals up_to_node = bending;
            up_to_node.add(size, begin, node_time[node]);
            out.nodes[node] = {
                    position + velocity * tau + segment.acceleration * (0.5 * tau * tau),
                    up_to_node.from_start(node)};
            out.bending[node] = {up_to_node.zeroth, up_to_node.first};
        }
        const double tau = segment.duration;
        position = position + velocity * tau + segment.acceleration * (0.5 * tau * tau);
        velocity = velocity + segment.acceleration * tau;
        bending.add(size, begin, end);
        begin = end;
    }
    for (; node < path_nodes; ++node) {
        out.nodes[node] = {position + velocity * (node_time[node] - begin),
                           bending.from_start(node)};
        out.bending[node] = {bending.zeroth, bending.first};
    }
    out.radius = path.radius + rounding(path.position, path.velocity, largest);
    return out;
}

UniformBounds uniform_bounds(const Path& path) {
    UniformBounds out;
    out.position = path.position;
    out.velocity = path.velocity;
    out.usable = path.count == 0 && path.growth == 0.0 && path.growth2 == 0.0;
    out.radius = path.radius + rounding(path.position, path.velocity, 0.0);
    return out;
}

}  // namespace flightweave::detail
