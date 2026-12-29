// The order in which a candidate is speed-limited and shortened to what is attainable.
//
// limit_speed takes the end velocity back to the speed cap along its own radius, which
// tilts an acceleration across the motion slightly against it. Applied after the shortening
// to the attainable acceleration, as candidates.cpp did, the tilted acceleration has a
// braking part the shortening never saw: a body that brakes much less than it accelerates
// (max_speed 1, max_acceleration 2, max_braking 0.1) at its speed cap had a candidate of
// 1.79 m/s^2 in a direction in which its Ability gives 1.46 and the planning share 1.31.
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

#include "test_selection_scene.h"

using namespace selection_test;

TEST_CASE("candidates at the speed cap stay inside the planning share of the acceleration",
          "[selection][candidates][integration]") {
    struct Body {
        double max_speed, max_braking;
    };
    for (const Body body : {Body{1, 0.5}, Body{1, 0.1}, Body{3, 0.1}, Body{14, 2}}) {
        Scene s;
        const double cap = s.config.safety.speed_fraction * body.max_speed;
        // At the cap across the way to the destination: the axis candidates across the
        // motion are the ones the speed limit tilts.
        const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, cap, 0}, Vec3{400, 0, 0});
        s.agent_inputs[a].ability.max_speed = body.max_speed;
        s.agent_inputs[a].ability.max_braking = body.max_braking;
        s.resolve(true);
        const Agent& agent = s.agent_inputs[a];
        const Planning& planning = s.agents[a].planning;
        REQUIRE(planning.speed_cap == cap);

        std::array<Candidate, max_candidates> c;
        generate_candidates(s.world, a, s.preference_of(a), Vec3{}, {}, c);
        std::size_t moving = 0;
        for (std::size_t k = 0; k < candidate::count; ++k) {
            const double size = length(c[k].acceleration);
            if (!c[k].valid || !(size > 0)) {
                continue;
            }
            ++moving;
            const double share =
                s.config.safety.acceleration_fraction *
                attainable_acceleration(agent, planning.scale, c[k].acceleration * (1.0 / size),
                                        normalized(agent.velocity));
            INFO("max_speed " << body.max_speed << ", max_braking " << body.max_braking
                              << ", candidate " << k << ": " << size << " m/s^2, planning share "
                              << share << " along it");
            CHECK(size <= share * (1 + 1e-9));
            CHECK(length(agent.velocity + c[k].acceleration * s.dt) <= cap * (1 + 1e-12));
        }
        CHECK(moving >= 20);
    }
}
