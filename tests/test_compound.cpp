// Compound sphere proxies (brief A4), end to end: validation, the selection's checks, the
// detour, and realised flights through gaps that the bounding spheres would close.
//
// The flights use the small host of flight_mini.h: flightweave::step, the reference pilot,
// and the reference host's own chord check on the realised states, sphere by sphere.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "flight_mini.h"
#include "flightweave/validate.h"
#include "test_selection_scene.h"

using Catch::Approx;
using flightweave::Agent;
using flightweave::Contact;
using flightweave::ContactKind;
using flightweave::Entity;
using flightweave::Id;
using flightweave::Problem;
using flightweave::ProxySphere;
using flightweave::Quat;
using flightweave::Status;
using flightweave::Vec3;
using flightweave::length;

namespace {

// --- Shapes -----------------------------------------------------------------------------------

// A dumbbell along body X: two balls of radius 12 m centred 40 m either side of the origin,
// joined by a bar of radius 1.5 m (spheres 2 m apart). Its bounding sphere has radius 52 m;
// between the balls, off the bar, there are 28 m of open space on either side that the
// bounding sphere covers.
constexpr double ball_radius = 12.0;
constexpr double ball_offset = 40.0;
constexpr double bar_radius = 1.5;
constexpr double dumbbell_bound = ball_offset + ball_radius;

flightweave::Proxy add_dumbbell(std::vector<ProxySphere>& spheres) {
    flightweave::Proxy proxy;
    proxy.radius = dumbbell_bound;
    proxy.first_sphere = static_cast<std::uint32_t>(spheres.size());
    spheres.push_back({Vec3{-ball_offset, 0, 0}, ball_radius});
    spheres.push_back({Vec3{ball_offset, 0, 0}, ball_radius});
    for (int k = -14; k <= 14; ++k) {
        spheres.push_back({Vec3{2.0 * k, 0, 0}, bar_radius});
    }
    proxy.sphere_count = static_cast<std::uint32_t>(spheres.size()) - proxy.first_sphere;
    return proxy;
}

// A rod along body X: five spheres of radius 1.5 m, 2.5 m apart; bounding radius 6.5 m.
constexpr double rod_radius = 1.5;
constexpr double rod_bound = 6.5;

flightweave::Proxy add_rod(std::vector<ProxySphere>& spheres) {
    flightweave::Proxy proxy;
    proxy.radius = rod_bound;
    proxy.first_sphere = static_cast<std::uint32_t>(spheres.size());
    for (int k = -2; k <= 2; ++k) {
        spheres.push_back({Vec3{2.5 * k, 0, 0}, rod_radius});
    }
    proxy.sphere_count = 5;
    return proxy;
}

// A quarter turn about +Y: body X to reference -Z, body Z to reference +X.
Quat quarter_turn_y() {
    const double h = 0.70710678118654752440;
    return Quat{h, 0, h, 0};
}

Contact obstacle(Id id, Vec3 position, const flightweave::Proxy& proxy) {
    Contact c;
    c.id = id;
    c.kind = ContactKind::Obstacle;
    c.position = position;
    c.proxy = proxy;
    return c;
}

// One drone past a dumbbell at the origin, from 150 m before it to 150 m beyond, along +Y
// on the line through `through` (its x and z).
mini::World past_dumbbell(Vec3 through, bool compound, Quat attitude = Quat{},
                          Vec3 spin = Vec3{}) {
    mini::World w;
    flightweave::Proxy proxy = add_dumbbell(w.spheres);
    if (!compound) {
        proxy.sphere_count = 0;
    }
    Contact c = obstacle(9, Vec3{}, proxy);
    c.orientation = attitude;
    c.angular_velocity = spin;
    w.contacts.push_back(c);
    w.agents.push_back(mini::drone(1, Vec3{through.x, -150, through.z},
                                   Vec3{through.x, 150, through.z}));
    w.start();
    return w;
}

// Largest distance of agent `i` from the line along +Y through its start.
double lateral_excursion(const mini::World& w, std::size_t i) {
    const Vec3 start = w.frames.front()[i].position;
    double most = 0;
    for (const std::vector<mini::Sample>& frame : w.frames) {
        const Vec3 d = frame[i].position - start;
        most = std::max(most, std::sqrt(d.x * d.x + d.z * d.z));
    }
    return most;
}

}  // namespace

// --- Validation -------------------------------------------------------------------------------

TEST_CASE("compound: a sphere outside its owner's bounding radius is rejected",
          "[compound][validate]") {
    std::vector<ProxySphere> spheres;
    const flightweave::Proxy rod = add_rod(spheres);
    std::vector<Agent> agents{mini::drone(1, Vec3{}, Vec3{0, 100, 0}),
                              mini::drone(2, Vec3{50, 0, 0}, Vec3{50, 100, 0})};
    agents[0].proxy = rod;
    agents[1].proxy = rod;  // a shared range is fine
    std::vector<Contact> contacts{obstacle(5, Vec3{0, 300, 0}, rod)};
    flightweave::Snapshot world;
    world.clock.dt = 0.05;
    world.agents = agents;
    world.contacts = contacts;
    world.proxy_spheres = spheres;
    const flightweave::Config config;
    const flightweave::Memory* fresh = new flightweave::Memory{};
    REQUIRE(flightweave::validate(world, config, *fresh).ok());

    // 5 m + 1.5 m reaches 6.5 m: exactly on the bound is inside it.
    agents[1].proxy.radius = 6.4;
    flightweave::Validation found = flightweave::validate(world, config, *fresh);
    REQUIRE_FALSE(found.ok());
    CHECK(found.count == 1);
    CHECK(found.problems[0].problem == Problem::ProxyRangeInvalid);
    CHECK(found.problems[0].entity == Entity::Agent);
    CHECK(found.problems[0].id == 2);

    agents[1].proxy.radius = rod_bound;
    contacts[0].proxy.radius = 3.0;
    found = flightweave::validate(world, config, *fresh);
    REQUIRE_FALSE(found.ok());
    CHECK(found.count == 1);
    CHECK(found.problems[0].problem == Problem::ProxyRangeInvalid);
    CHECK(found.problems[0].entity == Entity::Contact);
    CHECK(found.problems[0].id == 5);
    delete fresh;
}

// --- Selection --------------------------------------------------------------------------------

TEST_CASE("compound: the checks see the spheres, not the bounding sphere",
          "[compound][selection]") {
    using namespace selection_test;
    Scene s;
    const flightweave::Proxy dumbbell = add_dumbbell(s.spheres);
    // Already inside the bounding sphere, flying over the bar 12 m above it.
    s.add_agent(1, Vec3{0, -30, 12}, Vec3{0, 10, 0}, Vec3{0, 200, 12});
    s.add_contact(9, ContactKind::Obstacle, Vec3{}, Vec3{}, dumbbell_bound);
    s.contact_inputs[0].proxy = dumbbell;

    s.resolve(true);
    Decision d = select(s.world, 0, s.preference_of(0), s.memory[0], s.scratch);
    CHECK(d.chosen.index == candidate::preferred);
    CHECK(d.evaluation.tier == tier::clear);
    CHECK(d.evaluation.limiter.kind == Entity::None);

    // The same scene with the obstacle as its bounding sphere: the agent is 20 m inside it.
    Scene plain = s;
    plain.contact_inputs[0].proxy.sphere_count = 0;
    plain.resolve(true);
    d = select(plain.world, 0, plain.preference_of(0), plain.memory[0], plain.scratch);
    CHECK(d.evaluation.tier == tier::invariant_lost);
    CHECK(d.evaluation.limiter == (BodyRef{Entity::Contact, 0}));

    // A spinning obstacle is its bounding sphere whatever spheres it names.
    Scene spun = s;
    spun.contact_inputs[0].angular_velocity = Vec3{0, 0.01, 0};
    spun.resolve(true);
    d = select(spun.world, 0, spun.preference_of(0), spun.memory[0], spun.scratch);
    CHECK(d.evaluation.tier == tier::invariant_lost);

    // Turned a quarter about Y the bar stands along Z, across the agent's line: flying on
    // would hit it, and the limiting gap is the gap to the bar, not to the bounding sphere.
    Scene turned = s;
    turned.contact_inputs[0].orientation = quarter_turn_y();
    turned.resolve(true);
    d = select(turned.world, 0, turned.preference_of(0), turned.memory[0], turned.scratch);
    CHECK(d.preferred.tier >= tier::correct_later);
    CHECK(d.preferred.limiter == (BodyRef{Entity::Contact, 0}));
    CHECK(d.preferred.closest_gap == Approx(-(bar_radius + 3.3)).margin(0.02));

    // A world without sphere scratch falls back to the bounding spheres (conservative).
    Scene bare = s;
    bare.resolve(true);
    bare.world.sphere_scratch = {};
    d = select(bare.world, 0, bare.preference_of(0), bare.memory[0], bare.scratch);
    CHECK(d.evaluation.tier == tier::invariant_lost);
}

TEST_CASE("compound: the limiting gap is the gap between the spheres", "[compound][selection]") {
    using namespace selection_test;
    Scene s;
    const flightweave::Proxy rod = add_rod(s.spheres);
    // Two rods along X, 5 m apart in Z, at rest: 2 m between their surfaces, inside the
    // comfort gap but outside the required one. Their bounding spheres overlap by 8 m.
    s.add_agent(1, Vec3{0, 0, 0}, Vec3{}, Vec3{0, 100, 0});
    s.add_agent(2, Vec3{0, 0, 5}, Vec3{}, Vec3{0, 0, 5});
    s.agent_inputs[0].proxy = rod;
    s.agent_inputs[1].proxy = rod;
    s.resolve(true);
    Decision d = select(s.world, 0, s.preference_of(0), s.memory[0], s.scratch);
    CHECK(d.evaluation.tier == tier::clear);
    CHECK(d.preferred.limiter == (BodyRef{Entity::Agent, 1}));
    CHECK(d.preferred.closest_gap == Approx(5.0 - 2 * rod_radius).margin(0.02));

    // One of them turned a quarter about Y stands along Z and reaches toward the other:
    // its end sphere is at z = 5 - 5 = 0, on the first rod's axis.
    s.agent_inputs[1].orientation = quarter_turn_y();
    s.resolve(true);
    d = select(s.world, 0, s.preference_of(0), s.memory[0], s.scratch);
    CHECK(d.evaluation.tier == tier::invariant_lost);
    CHECK(d.evaluation.closest_gap == Approx(-2 * rod_radius).margin(0.02));
}

namespace {

using selection_test::Scene;

// One coordination tick of a selection scene, as in test_selection.cpp.
std::vector<flightweave::detail::Decision> scene_tick(Scene& s, bool cull) {
    using namespace selection_test;
    s.resolve(true);
    const auto n = static_cast<std::uint32_t>(s.agents.size());
    std::vector<Preference> preferences(n);
    for (std::uint32_t k = 0; k < n; ++k) {
        preferences[k] = s.preference_of(k);
    }
    std::vector<Decision> decisions(n);
    for (std::uint32_t k = 0; k < n; ++k) {
        if (s.agents[k].guided) {
            decisions[k] = select(s.world, k, preferences[k], s.memory[k], s.scratch, cull);
        }
    }
    for (std::uint32_t k = 0; k < n; ++k) {
        if (s.agents[k].guided) {
            s.commit(k, decisions[k]);
            const PathState next = state_at(s.contingency[k], s.dt);
            s.agent_inputs[k].position = next.position;
            s.agent_inputs[k].velocity = next.velocity;
        } else {
            s.agent_inputs[k].position =
                    s.agent_inputs[k].position + s.agent_inputs[k].velocity * s.dt;
        }
    }
    for (Contact& c : s.contact_inputs) {
        c.position = c.position + c.velocity * s.dt;
    }
    ++s.tick;
    return decisions;
}

}  // namespace

TEST_CASE("compound: the bounding-sphere cull changes nothing", "[compound][selection]") {
    using namespace selection_test;
    // Rods of several attitudes threading a dumbbell, a compound vessel crossing with an
    // uncertain track, a plain drone among them. Selection with every cull on (the reference
    // contingency culls and the bounding-sphere shortcut of each pair) and with all of them
    // off must decide and remember the same, bit for bit.
    Scene on;
    const flightweave::Proxy dumbbell = add_dumbbell(on.spheres);
    const flightweave::Proxy rod = add_rod(on.spheres);
    on.add_agent(1, Vec3{0, -120, 10}, Vec3{}, Vec3{0, 140, 10});
    on.add_agent(2, Vec3{8, -135, -9}, Vec3{}, Vec3{-6, 150, -9});
    on.add_agent(3, Vec3{-14, -110, 14}, Vec3{}, Vec3{-14, 150, 14});
    on.add_agent(4, Vec3{4, 150, 11}, Vec3{}, Vec3{4, -130, 11});  // the other way
    on.add_agent(5, Vec3{20, -125, 6}, Vec3{}, Vec3{20, 145, 6});  // a plain sphere
    on.agent_inputs[0].proxy = rod;
    on.agent_inputs[1].proxy = rod;
    on.agent_inputs[1].orientation = quarter_turn_y();
    on.agent_inputs[2].proxy = rod;
    on.agent_inputs[3].proxy = rod;
    on.agent_inputs[3].orientation = Quat{0.92387953251128675613, 0, 0, 0.38268343236508977173};
    on.add_contact(1, ContactKind::Obstacle, Vec3{}, Vec3{}, dumbbell_bound);
    on.contact_inputs[0].proxy = dumbbell;
    on.add_contact(2, ContactKind::Traffic, Vec3{-160, 70, 12}, Vec3{7, 0, 0}, rod_bound, 0.1);
    on.contact_inputs[1].proxy = rod;
    Scene off = on;

    bool neutral = true;
    std::uint8_t worst = 0;
    std::uint64_t limited_by_compound = 0;
    for (int t = 0; t < 900; ++t) {
        const std::vector<Decision> a = scene_tick(on, true);
        const std::vector<Decision> b = scene_tick(off, false);
        for (std::size_t k = 0; k < a.size(); ++k) {
            const bool same =
                    a[k].chosen.index == b[k].chosen.index &&
                    a[k].chosen.acceleration == b[k].chosen.acceleration &&
                    a[k].chosen.intent_velocity == b[k].chosen.intent_velocity &&
                    a[k].evaluation.tier == b[k].evaluation.tier &&
                    a[k].evaluation.wrong_side == b[k].evaluation.wrong_side &&
                    a[k].evaluation.cost == b[k].evaluation.cost &&
                    a[k].evaluation.limiter == b[k].evaluation.limiter &&
                    a[k].evaluation.closest_gap == b[k].evaluation.closest_gap &&
                    a[k].evaluation.closest_time == b[k].evaluation.closest_time &&
                    a[k].evaluation.failed == b[k].evaluation.failed &&
                    on.memory[k] == off.memory[k] &&
                    on.agent_inputs[k].position == off.agent_inputs[k].position;
            neutral = neutral && same;
            worst = a[k].evaluation.tier > worst ? a[k].evaluation.tier : worst;
            if (a[k].evaluation.limiter.kind != Entity::None) {
                ++limited_by_compound;
            }
        }
    }
    CHECK(neutral);
    CHECK(worst <= tier::correct_later);
    // The scene really exercised the sphere pairs: something limited someone.
    CHECK(limited_by_compound > 100);
}

// --- Realised flights -------------------------------------------------------------------------

TEST_CASE("compound flight: through the gap a dumbbell's bounding sphere would close",
          "[compound][flight]") {
    // The line passes 12 m above the bar, between the two balls: 7.2 m clear of the bar,
    // 40 m inside the bounding sphere.
    mini::World w = past_dumbbell(Vec3{0, 0, 12}, true);
    REQUIRE(w.bound());
    w.run_until(60.0);
    REQUIRE(w.rejected == 0);

    const mini::Gap gap = w.gap_to_contact(0, 0);
    INFO("swept gap to the dumbbell's spheres " << gap.gap << " m at " << gap.time << " s");
    // Straight through: never more than a hand's breadth off its line, 12 m from the centre.
    CHECK(lateral_excursion(w, 0) < 0.05);
    CHECK(w.closest_to(0, Vec3{}) == Approx(12.0).margin(0.05));
    CHECK(gap.gap == Approx(12.0 - bar_radius - 3.3).margin(0.05));
    CHECK(gap.gap >= 1.0);
    // It is inside the bounding sphere while it does so.
    CHECK(w.gap_to_contact(0, 0, false).gap < -30.0);
    CHECK(w.settled(0, Vec3{0, 150, 12}));
    CHECK(w.count_status(Status::Valid) == w.orders.size());
    CHECK(w.peak_acceleration(0) <= 2.0 * (1 + 1e-9));
    CHECK(w.peak_speed(0) <= 14.0);

    // The same flight past the same obstacle given as its bounding sphere goes round it.
    mini::World round = past_dumbbell(Vec3{0, 0, 12}, false);
    round.run_until(75.0);
    REQUIRE(round.rejected == 0);
    CHECK(round.closest_to(0, Vec3{}) >= dumbbell_bound + 3.3 + 1.0);
    CHECK(lateral_excursion(round, 0) > 40.0);
    CHECK(round.settled(0, Vec3{0, 150, 12}));
}

TEST_CASE("compound flight: a line the spheres block is turned out until it clears them",
          "[compound][flight]") {
    // 4 m above the bar is closer than the agent may pass (1.5 + 3.3 + 1.25 m). The detour
    // turns the agent along the tangent of the bounding sphere, and lets go as soon as its
    // line to the destination clears every sphere: it climbs over the bar, not round the
    // whole body.
    mini::World w = past_dumbbell(Vec3{0, 0, 4}, true);
    w.run_until(75.0);
    REQUIRE(w.rejected == 0);
    const mini::Gap gap = w.gap_to_contact(0, 0);
    INFO("swept gap " << gap.gap << " m at " << gap.time << " s, excursion "
                      << lateral_excursion(w, 0) << " m");
    CHECK(gap.gap >= 1.0);
    CHECK(lateral_excursion(w, 0) > 3.0);
    CHECK(lateral_excursion(w, 0) < 20.0);
    CHECK(w.gap_to_contact(0, 0, false).gap < 0.0);  // through the bounding sphere
    CHECK(w.settled(0, Vec3{0, 150, 4}));
    CHECK(w.count_status(Status::Valid) == w.orders.size());
}

TEST_CASE("compound flight: the spheres turn with the attitude of their body",
          "[compound][flight]") {
    // Turned a quarter about Y the bar stands along Z and the balls are above and below.
    // A line 12 m to the side of the bar is open now, and the line 12 m above the origin,
    // open before, runs into the bar.
    mini::World beside = past_dumbbell(Vec3{12, 0, 0}, true, quarter_turn_y());
    beside.run_until(60.0);
    REQUIRE(beside.rejected == 0);
    CHECK(lateral_excursion(beside, 0) < 0.05);
    CHECK(beside.gap_to_contact(0, 0).gap == Approx(12.0 - bar_radius - 3.3).margin(0.05));
    CHECK(beside.settled(0, Vec3{12, 150, 0}));

    mini::World above = past_dumbbell(Vec3{0, 0, 12}, true, quarter_turn_y());
    above.run_until(75.0);
    REQUIRE(above.rejected == 0);
    CHECK(above.gap_to_contact(0, 0).gap >= 1.0);
    CHECK(lateral_excursion(above, 0) > 40.0);
    CHECK(above.settled(0, Vec3{0, 150, 12}));

    // And without the turn the line beside the origin is the one that is blocked.
    mini::World blocked = past_dumbbell(Vec3{12, 0, 0}, true);
    blocked.run_until(75.0);
    CHECK(blocked.gap_to_contact(0, 0).gap >= 1.0);
    CHECK(lateral_excursion(blocked, 0) > 30.0);
}

TEST_CASE("compound flight: a spinning body is its bounding sphere", "[compound][flight]") {
    mini::World w = past_dumbbell(Vec3{0, 0, 12}, true, Quat{}, Vec3{0, 0.05, 0});
    w.run_until(75.0);
    REQUIRE(w.rejected == 0);
    CHECK(w.gap_to_contact(0, 0, false).gap >= 1.0);
    CHECK(w.settled(0, Vec3{0, 150, 12}));
}

TEST_CASE("compound flight: two rods pass inside each other's bounding spheres",
          "[compound][flight]") {
    const auto scene = [](bool compound) {
        mini::World w;
        flightweave::Proxy rod = add_rod(w.spheres);
        if (!compound) {
            rod.sphere_count = 0;
        }
        // Head-on along Y, both rods along X, one 10 m above the other: 7 m between their
        // surfaces, 4.5 m less than their bounding spheres would need.
        w.agents.push_back(mini::drone(1, Vec3{0, -150, 0}, Vec3{0, 150, 0}, rod_bound));
        w.agents.push_back(mini::drone(2, Vec3{0, 150, 10}, Vec3{0, -150, 10}, rod_bound));
        w.agents[0].proxy = rod;
        w.agents[1].proxy = rod;
        w.start();
        w.run_until(60.0);
        return w;
    };
    const mini::World w = scene(true);
    REQUIRE(w.rejected == 0);
    const mini::Gap gap = w.gap_between(0, 1);
    INFO("swept gap between the rods " << gap.gap << " m at " << gap.time << " s");
    CHECK(gap.gap >= 1.0);
    CHECK(gap.gap == Approx(10.0 - 2 * rod_radius).margin(0.1));
    CHECK(w.gap_between(0, 1, false).gap < 0.0);  // the bounding spheres overlapped
    CHECK(lateral_excursion(w, 0) < 0.1);
    CHECK(lateral_excursion(w, 1) < 0.1);
    CHECK(w.settled(0, Vec3{0, 150, 0}));
    CHECK(w.settled(1, Vec3{0, -150, 10}));
    CHECK(w.count_status(Status::Valid) == 2 * w.orders.size());

    // As bounding spheres the same two have to make room for each other.
    const mini::World plain = scene(false);
    REQUIRE(plain.rejected == 0);
    CHECK(plain.gap_between(0, 1, false).gap >= 1.0);
    CHECK(lateral_excursion(plain, 0) + lateral_excursion(plain, 1) > 3.0);
    CHECK(plain.settled(0, Vec3{0, 150, 0}));
    CHECK(plain.settled(1, Vec3{0, -150, 10}));
}

TEST_CASE("compound flight: a berth inside the bounding sphere is reached and held",
          "[compound][flight]") {
    // A rod is sent to hover 16 m above the middle of the bar: well inside the dumbbell's
    // bounding sphere, 13 m clear of the bar.
    mini::World w;
    const flightweave::Proxy dumbbell = add_dumbbell(w.spheres);
    const flightweave::Proxy rod = add_rod(w.spheres);
    w.contacts.push_back(obstacle(9, Vec3{}, dumbbell));
    w.agents.push_back(mini::drone(1, Vec3{0, -150, 16}, Vec3{0, 0, 16}, rod_bound));
    w.agents[0].proxy = rod;
    w.start();
    w.run_until(45.0);
    REQUIRE(w.rejected == 0);
    const mini::Gap gap = w.gap_to_contact(0, 0);
    INFO("swept gap " << gap.gap << " m at " << gap.time << " s");
    CHECK(gap.gap >= 1.0);
    CHECK(w.settled(0, Vec3{0, 0, 16}));
    CHECK(w.orders.back()[0].kind == flightweave::OrderKind::Hold);
    CHECK(w.count_status(Status::Valid) == w.orders.size());

    // Given as its bounding sphere the obstacle contains the berth: the agent must not go
    // in, and says why it is not arriving.
    mini::World plain;
    flightweave::Proxy whole = add_dumbbell(plain.spheres);
    whole.sphere_count = 0;
    plain.contacts.push_back(obstacle(9, Vec3{}, whole));
    plain.agents.push_back(mini::drone(1, Vec3{0, -150, 16}, Vec3{0, 0, 16}));
    plain.start();
    plain.run_until(45.0);
    CHECK(plain.gap_to_contact(0, 0, false).gap >= 1.0);
    CHECK_FALSE(plain.settled(0, Vec3{0, 0, 16}));
    CHECK(plain.orders.back()[0].reason == flightweave::Reason::GoalInsideKeepOut);
}
