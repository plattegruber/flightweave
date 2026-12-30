// Module "bounds": the samples a path is known by when pairs are tested. See bounds.h.
#include "bounds.h"

namespace flightweave::detail {
namespace {

// m. The rounding of a path's positions, in the samples and in the sweep, however far from the
// origin it is or gets: some forty units in the last place of the largest it can reach.
double rounding(Vec3 position, Vec3 velocity, double acceleration) {
    const auto size = [](Vec3 v) { return std::fabs(v.x) + std::fabs(v.y) + std::fabs(v.z); };
    constexpr double t = node_time.back();
    return 1e-14 * (size(position) + size(velocity) * t + acceleration * t * t);
}

}  // namespace

PathBounds path_bounds(const Path& path) {
    PathBounds out;
    out.usable = path.growth == 0.0 && path.growth2 == 0.0;
    if (!out.usable) {
        return out;
    }
    const auto capacity = static_cast<std::uint32_t>(path.segments.size());
    const std::uint32_t count = path.count < capacity ? path.count : capacity;
    Vec3 position = path.position;  // at the start of segment `segment`, begin seconds in
    Vec3 velocity = path.velocity;
    double begin = 0.0;
    std::uint32_t segment = 0;
    double size = count > 0 ? length(path.segments[0].acceleration) : 0.0;
    double largest = size;  // over the whole path
    out.at[0] = position;
    for (std::size_t k = 1; k < path_nodes; ++k) {
        const double t = node_time[k];
        double worst = size;  // over the slice that ends at t
        while (segment < count && t >= begin + path.segments[segment].duration) {
            const Segment& s = path.segments[segment];
            position = position + velocity * s.duration +
                       s.acceleration * (0.5 * s.duration * s.duration);
            velocity = velocity + s.acceleration * s.duration;
            begin += s.duration;
            ++segment;
            size = segment < count ? length(path.segments[segment].acceleration) : 0.0;
            worst = begin < t && size > worst ? size : worst;
            largest = size > largest ? size : largest;
        }
        const double tau = t - begin;
        out.at[k] = position + velocity * tau;
        if (segment < count) {
            out.at[k] = out.at[k] + path.segments[segment].acceleration * (0.5 * tau * tau);
        }
        const double h = t - node_time[k - 1];
        out.error[k - 1] = worst * (h * h * 0.125);
    }
    out.curvature = largest * 0.125;
    out.straight[path_nodes - 1] = static_cast<std::uint8_t>(path_nodes - 1);
    for (std::size_t k = path_nodes - 1; k > 0; --k) {
        out.straight[k - 1] = out.error[k - 1] == 0.0 ? out.straight[k]
                                                      : static_cast<std::uint8_t>(k - 1);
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
