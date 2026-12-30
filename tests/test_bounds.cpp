// Bounds: whatever surely_clear() calls clear, the sweep calls clear (bounds.h). Random pairs
// of paths of the kinds the library builds, the gap asked for placed around the true one so
// that both answers occur, against sweep.h itself.
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>

#include "bounds.h"
#include "model.h"
#include "path.h"
#include "sweep.h"

using namespace flightweave;
using namespace flightweave::detail;

namespace {

struct Random {
    std::uint64_t state = 0;
    std::uint64_t next() {
        state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    double in(double low, double high) {
        return low + (high - low) * (static_cast<double>(next() >> 11) * 0x1.0p-53);
    }
    std::uint64_t below(std::uint64_t n) { return next() % n; }
    Vec3 box(double size) { return {in(-size, size), in(-size, size), in(-size, size)}; }
};

struct Setting {
    const char* name;
    double origin = 0;        // m, how far from it the pair is
    double tolerance = 0.005;  // m
    double acceleration = 2.0;  // m/s^2
};

// Up to `segments` segments of random length and acceleration, some of them coasts.
Path random_path(Random& random, Vec3 near, const Setting& setting, std::uint64_t segments) {
    Path path = constant_velocity_path(near + random.box(30.0), random.box(8.0),
                                       random.in(0.0, 4.0), 0.0, 0.0);
    const std::uint64_t count = random.below(segments + 1);
    for (std::uint64_t k = 0; k < count; ++k) {
        // Short ones, long ones, and ones that end exactly on a sampling instant.
        const std::uint64_t kind = random.below(4);
        const double duration = kind == 0 ? 0.05 : kind == 1 ? 0.5 : random.in(0.01, 6.0);
        const Vec3 acceleration =
                random.below(4) == 0 ? Vec3{} : random.box(setting.acceleration);
        REQUIRE(append(path, duration, acceleration));
    }
    return path;
}

// The largest radius-free gap a sweep of the pair can be asked for and still show.
double true_gap(const Path& a, const Path& b, double t_end) {
    return sweep(a, b, 0.0, t_end, infinity, 1e-6).gap;
}

}  // namespace

TEST_CASE("bounds: what is surely clear is swept clear", "[bounds]") {
    const Setting settings[] = {
            {"near the origin", 0.0, 0.005, 2.0},
            {"a coarse tolerance", 0.0, 0.5, 2.0},
            {"a tolerance below what the sweep serves", 0.0, 1e-12, 2.0},
            {"far from the origin", 1e9, 0.005, 2.0},
            {"farther still", 1e12, 1e-12, 2.0},
            {"hard acceleration", 0.0, 0.005, 60.0},
            {"hardly any acceleration", 0.0, 0.005, 1e-6},
    };
    for (const Setting& setting : settings) {
        Random random{47031};
        int shown = 0;
        int not_shown = 0;
        int wrong = 0;
        for (int n = 0; n < 6000; ++n) {
            const Vec3 near = Vec3{0.6, -0.64, 0.48} * setting.origin;
            const Path a = random_path(random, near, setting, 6);
            const bool uniform = n % 4 == 0;
            const Path b = random_path(random, near, setting, uniform ? 0 : 6);
            const double t_end = n % 7 == 0 ? 0.0 : n % 7 == 1 ? 32.0 : random.in(0.0, 32.0);
            // From well below the true gap (shown) to just above it (must not be).
            const double gap = true_gap(a, b, t_end);
            const double asked = gap - (n % 3 == 0 ? random.in(-0.01, 0.05) : random.in(0.0, 12.0));
            const PathBounds bounds = path_bounds(a);
            const bool clear =
                    uniform ? surely_clear(bounds, uniform_bounds(b), t_end, asked,
                                           setting.tolerance, 0.0)
                            : surely_clear(bounds, path_bounds(b), t_end, asked,
                                           setting.tolerance, 0.0);
            const bool mirrored = !uniform && surely_clear(path_bounds(b), bounds, t_end, asked,
                                                           setting.tolerance, 0.0);
            (clear ? shown : not_shown) += 1;
            if (clear || mirrored) {
                const double served = setting.tolerance > 1e-6 ? setting.tolerance : 1e-6;
                // As it is asked for a pair of spheres, and for two compound bodies.
                if (!sweep(a, b, 0.0, t_end, asked, setting.tolerance).clear ||
                    !sweep(a, b, 0.0, t_end, asked + 2.0 * served, setting.tolerance).clear) {
                    ++wrong;
                }
            }
        }
        INFO(setting.name << ": " << shown << " shown clear, " << not_shown << " not");
        CHECK(wrong == 0);
        CHECK(shown > 500);
        CHECK(not_shown > 500);
    }
}

TEST_CASE("bounds: the samples lie on the path and every chord holds it", "[bounds]") {
    Random random{7};
    const Setting setting{"", 0.0, 0.005, 3.0};
    const UniformBounds still{};
    double tightest = infinity;  // m, error bound less the largest distance seen
    for (int n = 0; n < 300; ++n) {
        const Path path = random_path(random, Vec3{}, setting, 6);
        const PathBounds bounds = path_bounds(path);
        REQUIRE(bounds.usable);
        REQUIRE(bounds.radius >= path.radius);
        for (std::size_t k = 0; k < path_nodes; ++k) {
            const Vec3 at = state_at(path, node_time[k]).position;
            REQUIRE(length(bounds.node(k).at - at) < 1e-9);
        }
        for (std::size_t i = 0; i + 1 < path_nodes; ++i) {
            for (std::size_t j = i + 1; j < path_nodes; ++j) {
                const double error = chord_error(bounds, still, i, j);
                double largest = 0;
                for (int s = 0; s <= 32; ++s) {
                    const double u = s / 32.0;
                    const Vec3 on_path =
                            state_at(path, node_time[i] + (node_time[j] - node_time[i]) * u)
                                    .position;
                    const Vec3 on_chord = bounds.node(i).at + (bounds.node(j).at - bounds.node(i).at) * u;
                    largest = std::fmax(largest, length(on_path - on_chord));
                }
                REQUIRE(largest <= error + 1e-9);
                if (error > 0.01) {
                    tightest = std::fmin(tightest, error / largest);
                }
            }
        }
    }
    // A bound that is never near the truth would pass everything above.
    CHECK(tightest < 1.5);
}

TEST_CASE("bounds: a stray allowance covers every path that keeps to it", "[bounds]") {
    // What the culls ask: one test for every manoeuvre whose velocity never differs from the
    // reference's by more than the stray.
    Random random{11};
    const Setting setting{"", 0.0, 0.005, 1.0};
    int shown = 0;
    for (int n = 0; n < 4000; ++n) {
        const Path a = random_path(random, Vec3{}, setting, 0);
        const Path b = random_path(random, Vec3{}, setting, 6);
        const double t_end = random.in(0.0, 12.0);
        const double stray = random.in(0.1, 3.0);
        const double asked = random.in(0.0, 6.0);
        if (!surely_clear(path_bounds(a), path_bounds(b), t_end, asked, setting.tolerance, stray)) {
            continue;
        }
        ++shown;
        for (int m = 0; m < 8; ++m) {
            // Another velocity from the start, as far off as is allowed, ramped to or not.
            const Vec3 off = normalized(random.box(1.0)) * (stray * (1.0 - 1e-9));
            Path other = a;
            if (m % 2 == 0) {
                other.velocity = a.velocity + off;
            } else {
                REQUIRE(append(other, 0.7, off * (1.0 / 0.7)));
            }
            REQUIRE(sweep(other, b, 0.0, t_end, asked, setting.tolerance).clear);
        }
    }
    CHECK(shown > 500);
}

TEST_CASE("bounds: what cannot be sampled is swept", "[bounds]") {
    const Path mine = constant_velocity_path({}, {}, 1.0, 0.0, 0.0);
    const Path far = constant_velocity_path({1000, 0, 0}, {}, 1.0, 0.0, 0.0);
    const PathBounds bounds = path_bounds(mine);
    REQUIRE(surely_clear(bounds, uniform_bounds(far), 10.0, 5.0, 0.005, 0.0));
    REQUIRE(surely_clear(bounds, path_bounds(far), 32.0, 5.0, 0.005, 0.0));
    SECTION("a keep-out that grows, linearly or not") {
        const Path linear = constant_velocity_path({1000, 0, 0}, {}, 1.0, 0.1, 0.0);
        const Path quadratic = constant_velocity_path({1000, 0, 0}, {}, 1.0, 0.0, 0.1);
        for (const Path& other : {linear, quadratic}) {
            CHECK_FALSE(path_bounds(other).usable);
            CHECK_FALSE(uniform_bounds(other).usable);
            CHECK_FALSE(surely_clear(bounds, uniform_bounds(other), 10.0, 5.0, 0.005, 0.0));
            CHECK_FALSE(surely_clear(path_bounds(other), bounds, 10.0, 5.0, 0.005, 0.0));
        }
    }
    SECTION("longer than the samples reach") {
        CHECK_FALSE(surely_clear(bounds, uniform_bounds(far), 32.5, 5.0, 0.005, 0.0));
        CHECK_FALSE(surely_clear(bounds, uniform_bounds(far), infinity, 5.0, 0.005, 0.0));
        const double nan = std::nan("");
        CHECK_FALSE(surely_clear(bounds, uniform_bounds(far), nan, 5.0, 0.005, 0.0));
    }
    SECTION("a path that accelerates is not in uniform motion") {
        Path path = far;
        REQUIRE(append(path, 1.0, {1, 0, 0}));
        CHECK_FALSE(uniform_bounds(path).usable);
        CHECK(path_bounds(path).usable);
    }
}
