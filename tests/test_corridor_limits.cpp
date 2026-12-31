// What a certificate next to a corridor may count on: the push a body has in any direction, and the
// distance by which a body whose thrust answers late is somewhere else than its path says.
#include <algorithm>
#include <cmath>

#include <catch2/catch_test_macros.hpp>

#include "planning_limits.h"
#include "test_selection_scene.h"

using namespace flightweave;
using namespace flightweave::detail;

namespace {

Planning limits_of(const Ability& ability, const Config& config, double scale = 1) {
    Agent a;
    a.id = 1;
    a.ability = ability;
    AgentMemory memory;
    memory.authority_scale = scale;
    return planning_limits(a, memory, config, 0.05, 0, {});
}

bool near(double a, double b) { return std::abs(a - b) < 1e-12; }

// The largest distance from `path` of a body that follows it with a thrust that answers late: as a
// first-order lag of `delay`, or `delay` later. Its thrust is `before` when the path begins.
double wanders(const Path& path, Vec3 before, double delay, bool lag) {
    const double h = 1e-4;
    Vec3 x = path.position;
    Vec3 v = path.velocity;
    Vec3 a = before;
    double most = 0;
    for (double t = 0; t < path.rest_time; t += h) {
        const auto asked = [&](double at) {
            double end = 0;
            for (std::uint32_t k = 0; k < path.count; ++k) {
                end += path.segments[k].duration;
                if (at < end) {
                    return path.segments[k].acceleration;
                }
            }
            return Vec3{};
        };
        if (lag) {
            a = a + (asked(t) - a) * (h / delay);
        } else {
            a = t < delay ? before : asked(t - delay);
        }
        v = v + a * h;
        x = x + v * h;
        most = std::max(most, length(x - state_at(path, t + h).position));
    }
    return most;
}

}  // namespace

TEST_CASE("corridor limits: a way out counts on what the body has in any direction", "[planning]") {
    const Config config;
    const double share = config.safety.contingency_brake_fraction;
    Ability ability;
    ability.max_speed = 14;
    ability.max_acceleration = 2;
    ability.max_braking = 2;
    SECTION("as strong one way as the other: the contingency brake") {
        const Planning p = limits_of(ability, config);
        CHECK(p.retreat_push == p.contingency_brake);
        CHECK(near(p.retreat_push, share * 2));
    }
    SECTION("a stronger brake adds nothing") {
        ability.max_braking = 6;
        const Planning p = limits_of(ability, config);
        CHECK(near(p.contingency_brake, share * 6));
        CHECK(near(p.retreat_push, share * 2));
    }
    SECTION("a weaker one is the limit") {
        ability.max_braking = 0.7;
        const Planning p = limits_of(ability, config);
        CHECK(p.retreat_push == p.contingency_brake);
        CHECK(near(p.retreat_push, share * 0.7));
    }
    SECTION("limits per axis: the smallest face") {
        ability.max_braking = 6;
        ability.has_axis_limits = true;
        ability.axis_positive = {3, 1.2, 3};
        ability.axis_negative = {3, 3, 3};
        CHECK(near(limits_of(ability, config).retreat_push, share * 1.2));
    }
    SECTION("authority below 1, reported or learned") {
        ability.max_braking = 6;
        ability.authority = 0.5;
        CHECK(near(limits_of(ability, config).retreat_push, share * 1));
        CHECK(near(limits_of(ability, config, 0.5).retreat_push, share * 0.5));
    }
}

TEST_CASE("corridor limits: a way out is flown with what is left", "[planning]") {
    Planning p;
    p.retreat_push = 1;
    DockMemory m;
    m.coast_acceleration = {0, 0.5, 0};
    m.retreat_acceleration = {0, 0, 1};
    CHECK_FALSE(limit_plan_retreat(p, m));
    CHECK(m.retreat_acceleration == Vec3{0, 0, 1});
    p.retreat_push = 0.4;
    CHECK(limit_plan_retreat(p, m));
    CHECK(length(m.coast_acceleration - Vec3{0, 0.4, 0}) < 1e-12);
    CHECK(length(m.retreat_acceleration - Vec3{0, 0, 0.4}) < 1e-12);
    CHECK_FALSE(limit_plan_retreat(p, m));  // once
}

TEST_CASE("corridor limits: late_by is more than a late thrust makes of a path", "[selection]") {
    selection_test::Scene s;
    const std::uint32_t a = s.add_agent(1, {0, 0, 0}, {0.3, 0, 1}, {100, 0, 0});
    s.tick = 10;
    AgentMemory& memory = s.memory[a];
    memory.has_plan = true;
    memory.plan_tick = 9;
    memory.schedule_count = 1;
    memory.schedule[0] = {0.5, -0.8, 0};
    s.resolve(false);

    Path path;
    path.position = {0, 0, 0};
    path.velocity = {0.3, 0, 1};
    path.segments[0] = {0.2, {1.5, 0, 0}};
    path.segments[1] = {3.0, {0, 1.7, 0}};
    path.segments[2] = {2.5, {-0.6, -1.6, 0.1}};
    path.count = 3;
    path.rest_time = 5.7;

    CHECK(late_by(s.world, a, path) == 0);  // it declares none
    double last = 0;
    for (const double delay : {0.05, 0.1, 0.3}) {
        s.agents[a].planning.response_delay = delay;
        const double allowed = late_by(s.world, a, path);
        CAPTURE(delay, allowed);
        const double lagging = wanders(path, memory.schedule[0], delay, true);
        const double delayed = wanders(path, memory.schedule[0], delay, false);
        CAPTURE(lagging, delayed);
        CHECK(lagging <= allowed + 1e-3);
        CHECK(delayed <= allowed + 1e-3);
        // And no more than it has to be: it is not a wall round everybody.
        CHECK(std::max(lagging, delayed) > 0.5 * allowed);
        CHECK(allowed > last);
        last = allowed;
    }
    s.agents[a].guided = false;  // where it goes is not for its orders to say
    CHECK(late_by(s.world, a, path) == 0);
}
