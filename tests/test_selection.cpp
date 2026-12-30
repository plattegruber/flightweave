// Selection: passing sides, candidates, checks, tiers, the comparison rule and select().
//
// Two kinds of test live here.
//   [pure]         need nothing but the selection module's own code.
//   [integration]  run selection on the real path, sweep, limits, detour and hashing modules.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <vector>

#include "test_selection_scene.h"

using namespace selection_test;
using Catch::Approx;

namespace {

bool is_unit_vector(Vec3 v) { return std::fabs(length(v) - 1.0) < 1e-12; }

SideParty party(Id id, Vec3 position, Vec3 velocity, Vec3 lateral = Vec3{0, 0, 1}) {
    SideParty p;
    p.id = id;
    p.position = position;
    p.velocity = velocity;
    p.lateral_axis = lateral;
    p.acceleration = 1.8;
    return p;
}

Evaluation evaluation(std::uint8_t tier, double cost, bool wrong_side = false) {
    Evaluation e;
    e.tier = tier;
    e.cost = cost;
    e.wrong_side = wrong_side;
    return e;
}

// One coordination tick of a scene: preferences from the snapshot, then every guided agent
// in ascending id, then the plans are committed and every body moves along what it chose.
std::vector<Decision> run_tick(Scene& s, bool cull) {
    s.resolve(true);
    const std::uint32_t n = static_cast<std::uint32_t>(s.agents.size());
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

bool same_decision(const Decision& a, const Decision& b) {
    return a.chosen.index == b.chosen.index && a.chosen.acceleration == b.chosen.acceleration &&
           a.chosen.intent_velocity == b.chosen.intent_velocity &&
           a.chosen.rest_velocity == b.chosen.rest_velocity &&
           a.chosen.brake_tick == b.chosen.brake_tick && a.evaluation.tier == b.evaluation.tier &&
           a.evaluation.wrong_side == b.evaluation.wrong_side &&
           a.evaluation.cost == b.evaluation.cost && a.evaluation.limiter == b.evaluation.limiter &&
           a.evaluation.closest_gap == b.evaluation.closest_gap &&
           a.evaluation.closest_time == b.evaluation.closest_time &&
           a.evaluation.failed == b.evaluation.failed &&
           a.kept_rest_velocity == b.kept_rest_velocity;
}

struct RunSummary {
    double smallest_gap = infinity;   // m, between any two agents, at tick instants
    double smallest_contact_gap = infinity;
    std::uint8_t worst_tier = 0;
    std::uint64_t evaluated = 0;
    std::uint64_t decisions = 0;
    bool culling_neutral = true;
};

// Runs the same scene with culling on and off, side by side.
RunSummary run_both(Scene& on, Scene& off, int ticks, int settle_ticks = 0) {
    RunSummary summary;
    for (int t = 0; t < ticks; ++t) {
        const std::vector<Decision> a = run_tick(on, true);
        const std::vector<Decision> b = run_tick(off, false);
        for (std::size_t k = 0; k < a.size(); ++k) {
            if (!on.agents[k].guided) {
                continue;
            }
            if (!same_decision(a[k], b[k]) || !(on.memory[k] == off.memory[k]) ||
                !(on.agent_inputs[k].position == off.agent_inputs[k].position)) {
                summary.culling_neutral = false;
            }
            if (t >= settle_ticks && a[k].evaluation.tier > summary.worst_tier) {
                summary.worst_tier = a[k].evaluation.tier;
            }
            summary.evaluated += a[k].evaluated;
            ++summary.decisions;
        }
        for (std::size_t i = 0; i < on.agent_inputs.size(); ++i) {
            for (std::size_t j = i + 1; j < on.agent_inputs.size(); ++j) {
                const double gap = surface_gap(on, i, j);
                if (gap < summary.smallest_gap) {
                    summary.smallest_gap = gap;
                }
            }
            for (const Contact& c : on.contact_inputs) {
                const double gap = length(on.agent_inputs[i].position - c.position) -
                                   on.agent_inputs[i].proxy.radius - c.proxy.radius;
                if (gap < summary.smallest_contact_gap) {
                    summary.smallest_contact_gap = gap;
                }
            }
        }
    }
    return summary;
}

}  // namespace

// --- Passing sides ---------------------------------------------------------------------------

TEST_CASE("pair_side keeps the way two bodies already pass", "[selection][sides][pure]") {
    // lo flies +x, 2 m to the +y side of hi's line.
    const SideParty lo = party(1, Vec3{-50, 2, 0}, Vec3{8, 0, 0});
    const SideParty hi = party(2, Vec3{50, 0, 0}, Vec3{-8, 0, 0});
    const Vec3 side = pair_side(lo, hi, 7, 0.05);
    CHECK(is_unit_vector(side));
    CHECK(side.y == Approx(1.0));
    CHECK(std::fabs(side.x) < 1e-12);

    // The miss vector does not flip once they have passed each other.
    const SideParty lo_after = party(1, Vec3{60, 2, 0}, Vec3{8, 0, 0});
    const SideParty hi_after = party(2, Vec3{-60, 0, 0}, Vec3{-8, 0, 0});
    CHECK(pair_side(lo_after, hi_after, 7, 0.05).y == Approx(1.0));
}

TEST_CASE("pair_side is perpendicular to the relative motion", "[selection][sides][pure]") {
    const SideParty lo = party(3, Vec3{0, 0, 0}, Vec3{3, 4, 0});
    const SideParty hi = party(9, Vec3{40, 10, 5}, Vec3{-2, 1, 0.5});
    const Vec3 side = pair_side(lo, hi, 7, 0.05);
    CHECK(is_unit_vector(side));
    CHECK(std::fabs(dot(side, lo.velocity - hi.velocity)) < 1e-9);
}

TEST_CASE("pair_side: head-on falls back to the lower id's lateral axis",
          "[selection][sides][pure]") {
    const SideParty lo = party(1, Vec3{0, -80, 0}, Vec3{0, 8, 0}, Vec3{1, 0, 0});
    const SideParty hi = party(2, Vec3{0, 80, 0}, Vec3{0, -8, 0}, Vec3{0, 0, 1});
    const Vec3 side = pair_side(lo, hi, 7, 0.05);
    CHECK(side == Vec3{1, 0, 0});
    // A lateral axis with a part along the motion is made perpendicular to it first.
    const SideParty tilted = party(1, Vec3{0, -80, 0}, Vec3{0, 8, 0}, normalized(Vec3{1, 1, 0}));
    const Vec3 tilted_side = pair_side(tilted, hi, 7, 0.05);
    CHECK(tilted_side.x == Approx(1.0));
    CHECK(std::fabs(tilted_side.y) < 1e-12);
    // A miss below min_miss counts as head-on.
    const SideParty near_miss = party(1, Vec3{0, -80, 0.01}, Vec3{0, 8, 0}, Vec3{1, 0, 0});
    CHECK(pair_side(near_miss, hi, 7, 0.05) == Vec3{1, 0, 0});
}

TEST_CASE("pair_side: lane-mates of one group, the outward pass", "[selection][sides][pure]") {
    // Both in the corner lane (-12, ., -6); lo is 12 m behind hi, both at rest.
    SideParty lo = party(101, Vec3{-12, 0, -6}, Vec3{});
    SideParty hi = party(107, Vec3{-12, 12, -6}, Vec3{});
    lo.has_group_offset = hi.has_group_offset = true;
    lo.group_offset = Vec3{-12, -6, -6};
    hi.group_offset = Vec3{-12, 6, -6};
    const Vec3 outward = normalized(Vec3{-12, 0, -6});

    SECTION("the more able one goes out") {
        lo.acceleration = 1.8;
        hi.acceleration = 0.45;
        const Vec3 side = pair_side(lo, hi, 7, 0.05);
        CHECK(side.x == Approx(outward.x));
        CHECK(side.z == Approx(outward.z));
        CHECK(std::fabs(side.y) < 1e-12);
        lo.acceleration = 0.45;
        hi.acceleration = 1.8;
        CHECK(pair_side(lo, hi, 7, 0.05).x == Approx(-outward.x));
    }
    SECTION("a holding one stays where it is, whatever its ability") {
        lo.acceleration = 1.8;
        hi.acceleration = 0.45;
        lo.holding = true;
        CHECK(pair_side(lo, hi, 7, 0.05).x == Approx(-outward.x));
        hi.holding = true;  // both holding: ability again
        CHECK(pair_side(lo, hi, 7, 0.05).x == Approx(outward.x));
    }
    SECTION("equal in everything: the lower id") {
        CHECK(pair_side(lo, hi, 7, 0.05).x == Approx(outward.x));
    }
    SECTION("the one further out stays out") {
        // Side by side across the motion: the difference of the offsets decides. (With a
        // relative velocity the miss vector says the same thing.)
        lo = party(1, Vec3{-12, 0, 0}, Vec3{0, 5, 0});
        hi = party(2, Vec3{0, 30, 0}, Vec3{0, 4, 0});
        lo.has_group_offset = hi.has_group_offset = true;
        lo.group_offset = Vec3{-6, -15, 0};
        hi.group_offset = Vec3{6, 15, 0};
        CHECK(pair_side(lo, hi, 7, 0.05).x == Approx(-1.0));
    }
}

TEST_CASE("side latch table: sorted, refreshed, released, flipped", "[selection][sides][pure]") {
    AgentMemory memory;
    bool evicted = false;
    CHECK(find_side(memory, Entity::Agent, 5) == nullptr);

    CHECK(latch_side(memory, Entity::Contact, 4, Vec3{0, 1, 0}, 10, evicted) == Vec3{0, 1, 0});
    CHECK(latch_side(memory, Entity::Agent, 9, Vec3{1, 0, 0}, 10, evicted) == Vec3{1, 0, 0});
    CHECK(latch_side(memory, Entity::Agent, 3, Vec3{0, 0, 1}, 11, evicted) == Vec3{0, 0, 1});
    REQUIRE(memory.side_count == 3);
    CHECK_FALSE(evicted);
    // Ascending (kind, other): agents before contacts.
    CHECK(memory.sides[0].kind == Entity::Agent);
    CHECK(memory.sides[0].other == 3);
    CHECK(memory.sides[1].other == 9);
    CHECK(memory.sides[2].kind == Entity::Contact);

    // A latched side is returned whatever is offered, and marked as needed.
    CHECK(latch_side(memory, Entity::Agent, 9, Vec3{-1, 0, 0}, 20, evicted) == Vec3{1, 0, 0});
    REQUIRE(find_side(memory, Entity::Agent, 9) != nullptr);
    CHECK(find_side(memory, Entity::Agent, 9)->last_needed == 20);
    CHECK(memory.side_count == 3);
    // Agent 9 and contact 9 are different bodies.
    CHECK(find_side(memory, Entity::Contact, 9) == nullptr);

    SECTION("flip reverses once and says so") {
        CHECK(flip_side(memory, Entity::Agent, 9));
        CHECK(find_side(memory, Entity::Agent, 9)->side == Vec3{-1, 0, 0});
        CHECK(find_side(memory, Entity::Agent, 9)->flipped);
        CHECK_FALSE(flip_side(memory, Entity::Agent, 77));
        // A flipped side stays latched.
        CHECK(latch_side(memory, Entity::Agent, 9, Vec3{1, 0, 0}, 21, evicted) ==
              Vec3{-1, 0, 0});
    }
    SECTION("release drops what has not been needed, and leaves a clean table") {
        release_sides(memory, 31, 20);  // entries last needed at 10 and 11 are 21 and 20 old
        REQUIRE(memory.side_count == 2);
        CHECK(memory.sides[0].other == 3);
        CHECK(memory.sides[1].other == 9);
        CHECK(memory.sides[2] == PassingSide{});
        release_sides(memory, 100, 20);
        CHECK(memory.side_count == 0);
        CHECK(memory == AgentMemory{});
    }
}

TEST_CASE("side latch table: a full table evicts the stalest entry", "[selection][sides][pure]") {
    AgentMemory memory;
    bool evicted = false;
    for (Id id = 0; id < max_side_entries; ++id) {
        // Ids 2 and 5 are the stalest (tick 1); everything else is newer.
        const Tick tick = (id == 2 || id == 5) ? 1 : 10 + id;
        latch_side(memory, Entity::Agent, id * 10, Vec3{1, 0, 0}, tick, evicted);
    }
    REQUIRE(memory.side_count == max_side_entries);
    REQUIRE_FALSE(evicted);

    latch_side(memory, Entity::Agent, 35, Vec3{0, 1, 0}, 50, evicted);
    CHECK(evicted);
    CHECK(memory.side_count == max_side_entries);
    // Of the two stalest the larger key (50) went.
    CHECK(find_side(memory, Entity::Agent, 50) == nullptr);
    CHECK(find_side(memory, Entity::Agent, 20) != nullptr);
    REQUIRE(find_side(memory, Entity::Agent, 35) != nullptr);
    for (std::size_t k = 1; k < memory.side_count; ++k) {
        CHECK(memory.sides[k - 1].other < memory.sides[k].other);
    }
}

// --- The comparison rule ---------------------------------------------------------------------

TEST_CASE("better: tier first, then side, cost, index", "[selection][better][pure]") {
    // A lower tier wins whatever the cost and the side.
    CHECK(better(evaluation(tier::clear, 100.0, true), 9, evaluation(tier::no_clean_stop, 0.0), 1));
    CHECK_FALSE(better(evaluation(tier::correct_later, 0.0), 1, evaluation(tier::clear, 9.0), 9));
    CHECK(better(evaluation(tier::conflict, 0.0), 9, evaluation(tier::invariant_lost, 0.0), 1));

    // Same tier (0..2): the right side first.
    CHECK(better(evaluation(tier::clear, 5.0), 9, evaluation(tier::clear, 1.0, true), 1));
    CHECK_FALSE(better(evaluation(tier::clear, 1.0, true), 1, evaluation(tier::clear, 5.0), 9));

    // Then cost.
    CHECK(better(evaluation(tier::no_clean_stop, 1.0), 9, evaluation(tier::no_clean_stop, 2.0), 1));
    CHECK_FALSE(better(evaluation(tier::clear, 2.0), 1, evaluation(tier::clear, 1.0), 9));

    // Costs within 1e-9 relative, or 1e-12 absolute, are equal: the lower index wins.
    CHECK(better(evaluation(tier::clear, 1.0 + 1e-10), 3, evaluation(tier::clear, 1.0), 4));
    CHECK_FALSE(better(evaluation(tier::clear, 1.0), 4, evaluation(tier::clear, 1.0 + 1e-10), 3));
    CHECK(better(evaluation(tier::clear, 1e-13), 3, evaluation(tier::clear, 0.0), 4));
    CHECK(better(evaluation(tier::clear, 1.0), 4, evaluation(tier::clear, 1.0 + 1e-8), 3));

    // Never both ways, never better than itself.
    const Evaluation e = evaluation(tier::clear, 1.0);
    CHECK_FALSE(better(e, 2, e, 2));
}

TEST_CASE("better: in conflict the largest remaining margin wins", "[selection][better][pure]") {
    Evaluation a = evaluation(tier::invariant_lost, 0.0);
    Evaluation b = evaluation(tier::invariant_lost, 0.0);
    a.violation_gap = -0.5;
    b.violation_gap = -2.0;
    a.wrong_side = true;  // sides and cost play no part here
    a.cost = 1e6;
    CHECK(better(a, 9, b, 1));
    CHECK_FALSE(better(b, 1, a, 9));

    b.violation_gap = -0.5;
    a.violation_time = 3.0;
    b.violation_time = 1.0;
    CHECK(better(a, 9, b, 1));  // then the latest violation

    b.violation_time = 3.0;
    a.closing_speed = 2.0;
    b.closing_speed = 6.0;
    CHECK(better(a, 9, b, 1));  // then the lowest closing speed

    b.closing_speed = 2.0;
    CHECK(better(b, 1, a, 9));  // then the index
    CHECK_FALSE(better(a, 9, b, 1));
}

// --- Gaps, shares, look-ahead ----------------------------------------------------------------

TEST_CASE("required gap, responsibility and anticipation", "[selection][bodies][pure]") {
    Scene s;
    const std::uint32_t strong = s.add_agent(1, Vec3{0, -80, 0}, Vec3{0, 8, 0}, Vec3{0, 80, 0});
    const std::uint32_t other = s.add_agent(2, Vec3{0, 80, 0}, Vec3{0, -8, 0}, Vec3{0, -80, 0});
    const std::uint32_t weak =
            s.add_agent(3, Vec3{50, 0, 0}, Vec3{}, Vec3{50, 100, 0}, 0.5);
    const std::uint32_t adrift = s.add_agent(4, Vec3{90, 0, 0}, Vec3{0, 1, 0}, Vec3{});
    s.agent_inputs[adrift].state = FlightState::Uncontrolled;
    const std::uint32_t rock = s.add_contact(1, ContactKind::Obstacle, Vec3{0, 0, 200}, Vec3{}, 42);
    s.contact_inputs[rock].margin = 0.5;
    s.resolve(false);
    const World& w = s.world;
    const BodyRef contact{Entity::Contact, rock};

    // 1 m, plus 0.25 m per guided agent, plus the contact's own margin.
    CHECK(required_gap(w, strong, BodyRef{Entity::Agent, other}) == Approx(1.5));
    CHECK(required_gap(w, strong, BodyRef{Entity::Agent, adrift}) == Approx(1.25));
    CHECK(required_gap(w, strong, contact) == Approx(1.75));

    // Shares: equal agents halve it; nothing is expected of contacts and drifters.
    CHECK(responsibility(w, strong, BodyRef{Entity::Agent, other}) == Approx(0.5));
    CHECK(responsibility(w, strong, contact) == 1.0);
    CHECK(responsibility(w, strong, BodyRef{Entity::Agent, adrift}) == 1.0);
    // A 0.5 m/s^2 agent takes 0.2 against a 2 m/s^2 one (design 4.7).
    CHECK(responsibility(w, weak, BodyRef{Entity::Agent, strong}) == Approx(0.2));
    CHECK(responsibility(w, strong, BodyRef{Entity::Agent, weak}) == Approx(0.8));

    // Head-on at 16 m/s: 4 + 16 / (2 * 0.7 * 1.8 / 0.5) = 7.2 s; against a body that cannot
    // dodge the whole braking falls to this agent: 10.3 s.
    CHECK(anticipation_time(w, strong, BodyRef{Entity::Agent, other}, 16.0) ==
          Approx(4.0 + 16.0 / (2 * 0.7 * 3.6)));
    CHECK(anticipation_time(w, strong, BodyRef{Entity::Agent, adrift}, 16.0) ==
          Approx(4.0 + 16.0 / (2 * 0.7 * 1.8)));
    // The same number from either side of a pair, exactly.
    CHECK(anticipation_time(w, strong, BodyRef{Entity::Agent, weak}, 5.0) ==
          anticipation_time(w, weak, BodyRef{Entity::Agent, strong}, 5.0));
    // Never beyond the maximum, never below the minimum.
    CHECK(anticipation_time(w, weak, contact, 1e3) == s.config.selection.anticipation_max);
    CHECK(anticipation_time(w, strong, contact, -3.0) == s.config.selection.anticipation_min);

    SECTION("priority shifts the share by priority_ratio per step") {
        s.agent_inputs[other].priority = 1;
        s.resolve(false);
        // The lower priority deviates more: 1.8 / (1.8 + 1.8 / 4).
        CHECK(responsibility(s.world, strong, BodyRef{Entity::Agent, other}) == Approx(0.8));
        CHECK(responsibility(s.world, other, BodyRef{Entity::Agent, strong}) == Approx(0.2));
    }
    SECTION("a holding agent takes no share") {
        s.memory[other].holding = true;
        s.resolve(false);
        CHECK(responsibility(s.world, strong, BodyRef{Entity::Agent, other}) == 1.0);
        CHECK(anticipation_time(s.world, strong, BodyRef{Entity::Agent, other}, 16.0) ==
              Approx(4.0 + 16.0 / (2 * 0.7 * 1.8)));
        // ... and both parties still agree on the look-ahead.
        CHECK(anticipation_time(s.world, strong, BodyRef{Entity::Agent, other}, 16.0) ==
              anticipation_time(s.world, other, BodyRef{Entity::Agent, strong}, 16.0));
    }
}

TEST_CASE("collect_bodies gives every body the share and look-ahead of its own pair",
          "[selection][bodies][pure]") {
    // Neighbours in the list that differ in one thing at a time: list_bodies() gives the last
    // answer again where nothing has changed, and nowhere else.
    Scene s;
    for (std::uint32_t k = 0; k < 14; ++k) {
        const double x = 20.0 * k;
        s.add_agent(k + 1, Vec3{x, 3.0 * (k % 5), 0}, Vec3{1.0 - 0.3 * k, 0.2 * k, 0},
                    Vec3{0, 200, x}, k >= 3 && k < 6 ? 0.7 : 2.0);
    }
    s.agent_inputs[7].priority = 2;
    s.agent_inputs[8].priority = 2;
    s.agent_inputs[9].priority = -1;
    s.memory[1].holding = true;
    s.memory[8].holding = true;
    s.agent_inputs[11].state = FlightState::Uncontrolled;
    s.add_contact(1, ContactKind::Obstacle, Vec3{0, 60, 0}, Vec3{}, 5);
    s.add_contact(2, ContactKind::Traffic, Vec3{0, -60, 0}, Vec3{0, 3, 0}, 5);
    s.resolve(true);

    for (std::uint32_t me = 0; me < s.agents.size(); ++me) {
        AgentMemory memory = s.memory[me];
        std::uint32_t evictions = 0;
        const std::uint32_t count = collect_bodies(s.world, me, Preference{}, memory, s.scratch,
                                                   evictions, false);
        REQUIRE(count == s.agents.size() - 1 + s.contacts.size());
        for (std::uint32_t k = 0; k < count; ++k) {
            const ActiveBody& body = s.scratch[k];
            const bool agent = body.body.kind == Entity::Agent;
            const std::uint32_t j = body.body.index;
            const Vec3 r = s.agents[me].position -
                           (agent ? s.agents[j].position : s.contacts[j].position);
            const Vec3 v = s.agents[me].velocity -
                           (agent ? s.agents[j].velocity : s.contacts[j].velocity);
            const double closing = -dot(r, v) / length(r);
            CAPTURE(me, k, j, agent);
            CHECK(body.share == responsibility(s.world, me, body.body));
            CHECK(body.anticipation == anticipation_time(s.world, me, body.body, closing));
        }
    }
}

TEST_CASE("collect_bodies lists and classifies every other body", "[selection][bodies][pure]") {
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{0, -40, 0}, Vec3{0, 8, 0}, Vec3{0, 80, 0});
    const std::uint32_t b = s.add_agent(2, Vec3{0, 40, 0}, Vec3{0, -8, 0}, Vec3{0, -80, 0});
    const std::uint32_t drifter = s.add_agent(3, Vec3{300, 0, 0}, Vec3{0, 1, 0}, Vec3{});
    s.agent_inputs[drifter].state = FlightState::Uncontrolled;
    const std::uint32_t parked = s.add_agent(4, Vec3{0, 0, 300}, Vec3{}, Vec3{});
    s.agent_inputs[parked].state = FlightState::Excluded;
    s.add_contact(5, ContactKind::Obstacle, Vec3{400, 0, 0}, Vec3{}, 42);
    s.add_contact(6, ContactKind::Obstacle, Vec3{-400, 0, 0}, Vec3{0, 0.5, 0}, 10);
    s.add_contact(7, ContactKind::Traffic, Vec3{0, 0, -400}, Vec3{10, 0, 0}, 8, 0.5);
    s.resolve(false);

    std::uint32_t evictions = 0;
    const Preference preference;  // not needed without culling
    const std::uint32_t count = collect_bodies(s.world, a, preference, s.memory[a], s.scratch,
                                               evictions, false);
    // Agents in ascending id (not itself, not the excluded one), then contacts.
    REQUIRE(count == 5);
    CHECK(s.scratch[0].body == BodyRef{Entity::Agent, b});
    CHECK(s.scratch[1].body == BodyRef{Entity::Agent, drifter});
    CHECK(s.scratch[2].body == BodyRef{Entity::Contact, 0});
    CHECK(s.scratch[3].body == BodyRef{Entity::Contact, 1});
    CHECK(s.scratch[4].body == BodyRef{Entity::Contact, 2});
    CHECK(evictions == 0);

    // The cooperating agent with the same rest velocity and the obstacle at rest: check I,
    // for ever. Everything else: check F, over a finite horizon.
    CHECK(s.scratch[0].invariant);
    CHECK(s.scratch[0].horizon == infinity);
    CHECK(s.scratch[0].intent_exempt);
    CHECK_FALSE(s.scratch[1].invariant);
    CHECK_FALSE(s.scratch[1].intent_exempt);
    CHECK(s.scratch[2].invariant);
    CHECK(s.scratch[2].horizon == infinity);
    CHECK_FALSE(s.scratch[3].invariant);  // a moving obstacle
    CHECK_FALSE(s.scratch[4].invariant);  // traffic
    for (std::size_t k : {std::size_t{1}, std::size_t{3}, std::size_t{4}}) {
        CHECK(s.scratch[k].horizon > s.config.safety.traffic_dwell);
        CHECK(s.scratch[k].horizon <= s.config.safety.max_horizon);
    }

    // Gaps: closing at 16 m/s adds 1.6 m of comfort.
    CHECK(s.scratch[0].required_gap == Approx(1.5));
    CHECK(s.scratch[0].comfort_gap == Approx(1.5 + 2.0 + 0.1 * 16.0));
    CHECK(s.scratch[0].share == Approx(0.5));
    CHECK(s.scratch[0].anticipation == Approx(4.0 + 16.0 / (2 * 0.7 * 3.6)));
    CHECK(s.scratch[2].required_gap == Approx(1.25));
    CHECK(s.scratch[2].share == 1.0);
    for (std::uint32_t k = 0; k < count; ++k) {
        CHECK(s.scratch[k].check_contingency);  // nothing is culled when culling is off
        CHECK(s.scratch[k].check_intent);
    }

    // Only the head-on encounter is live; its side is latched, the far bodies have none.
    REQUIRE(s.scratch[0].has_side);
    CHECK(s.scratch[0].side == Vec3{1, 0, 0});  // agent 1's lateral axis in this scene
    CHECK_FALSE(s.scratch[1].has_side);
    CHECK_FALSE(s.scratch[2].has_side);
    REQUIRE(s.memory[a].side_count == 1);
    CHECK(s.memory[a].sides[0].kind == Entity::Agent);
    CHECK(s.memory[a].sides[0].other == 2);
    CHECK(s.memory[a].sides[0].last_needed == s.tick);

    // The other party gets the exact mirror image, whoever asks first.
    std::vector<ActiveBody> scratch_b(s.scratch.size());
    collect_bodies(s.world, b, preference, s.memory[b], scratch_b, evictions, false);
    REQUIRE(scratch_b[0].body == BodyRef{Entity::Agent, a});
    REQUIRE(scratch_b[0].has_side);
    CHECK(scratch_b[0].side == -s.scratch[0].side);
    CHECK(scratch_b[0].anticipation == s.scratch[0].anticipation);
    CHECK(scratch_b[0].comfort_gap == s.scratch[0].comfort_gap);

    // A latched side survives a change of geometry.
    s.agent_inputs[a].position = Vec3{-3, -30, 0};
    s.resolve(false);
    collect_bodies(s.world, a, preference, s.memory[a], s.scratch, evictions, false);
    CHECK(s.scratch[0].side == Vec3{1, 0, 0});
}

TEST_CASE("collect_bodies: a different rest velocity moves a pair from check I to check F",
          "[selection][bodies][pure]") {
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{0, 0, 0}, Vec3{}, Vec3{0, 80, 0});
    const std::uint32_t b = s.add_agent(2, Vec3{30, 0, 0}, Vec3{}, Vec3{30, 80, 0});
    s.resolve(false);
    s.agents[b].rest_velocity = Vec3{0, 3, 0};  // b's plan brakes to another velocity
    std::uint32_t evictions = 0;
    const Preference preference;
    REQUIRE(collect_bodies(s.world, a, preference, s.memory[a], s.scratch, evictions, false) == 1);
    CHECK_FALSE(s.scratch[0].invariant);
    CHECK(s.scratch[0].horizon <= s.config.safety.max_horizon);
}

// --- Candidates ------------------------------------------------------------------------------

TEST_CASE("preferred_acceleration closes the velocity error", "[selection][candidates][pure]") {
    Preference p;
    p.velocity = Vec3{0, 10, 0};
    p.response_time = 2.0;
    p.feedforward = Vec3{0, 0, 0.5};
    const Vec3 a = preferred_acceleration(p, Vec3{0, 4, 0}, false);
    CHECK(a.y == Approx(3.0));
    CHECK(a.z == Approx(0.5));
    // Coasting is exactly zero ...
    p.feedforward = Vec3{};
    CHECK(preferred_acceleration(p, Vec3{0, 9.99, 0}, true) == Vec3{});
    // ... unless there is a feedforward to follow.
    p.feedforward = Vec3{0, 0, 0.5};
    CHECK(preferred_acceleration(p, Vec3{0, 9.99, 0}, true).z == Approx(0.5));
}

TEST_CASE("candidate_basis is orthonormal and follows the preferred heading",
          "[selection][candidates][pure]") {
    const Basis b = candidate_basis(Vec3{3, 12, 0}, Vec3{0, 5, 0}, Vec3{3, 0, 0},
                                    normalized(Vec3{1, 1, 0}), 7, 42);
    CHECK(b.e1 == Vec3{0, 1, 0});  // preferred relative to rest
    CHECK(b.e2.x == Approx(1.0));  // the lateral axis made perpendicular to it
    CHECK(std::fabs(dot(b.e1, b.e2)) < 1e-12);
    CHECK(is_unit_vector(b.e2));
    CHECK(b.e3 == cross(b.e1, b.e2));
    // No preferred heading: the present one. Neither: the lateral axis itself.
    CHECK(candidate_basis(Vec3{}, Vec3{0, 0, -2}, Vec3{}, Vec3{1, 0, 0}, 7, 42).e1 ==
          Vec3{0, 0, -1});
    CHECK(candidate_basis(Vec3{}, Vec3{}, Vec3{}, Vec3{1, 0, 0}, 7, 42).e1 == Vec3{1, 0, 0});
}

TEST_CASE("in_flight_orders reads what is still on its way", "[selection][candidates][pure]") {
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{}, Vec3{0, 80, 0});
    s.tick = 10;
    s.resolve(false);
    std::array<Vec3, max_latency_ticks> out{};
    CHECK(in_flight_orders(s.world, a, out) == 0);  // no latency: nothing in flight

    s.agents[a].planning.latency_ticks = 2;
    AgentMemory& m = s.memory[a];
    m.has_plan = true;
    m.plan_tick = 9;
    m.schedule_count = 3;
    m.schedule[0] = Vec3{1, 0, 0};
    m.schedule[1] = Vec3{0, 1, 0};
    m.schedule[2] = Vec3{0, 0, 1};
    REQUIRE(in_flight_orders(s.world, a, out) == 2);
    CHECK(out[0] == Vec3{0, 1, 0});  // entry 0 has been flown
    CHECK(out[1] == Vec3{0, 0, 1});
    // A skipped tick: one order left, then nothing (the pilot holds its velocity).
    m.plan_tick = 8;
    REQUIRE(in_flight_orders(s.world, a, out) == 2);
    CHECK(out[0] == Vec3{0, 0, 1});
    CHECK(out[1] == Vec3{});
}

TEST_CASE("generate_candidates: fixed indices, attainable accelerations",
          "[selection][candidates][integration]") {
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, 6, 0}, Vec3{0, 400, 0});
    s.resolve(true);
    const Preference preference = s.preference_of(a);
    std::array<Candidate, max_candidates> c;

    SECTION("a fresh agent") {
        const std::uint32_t count = generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        CHECK(count == 25);  // preferred, coast, brake, 8 nudges, 6 axes, 8 corners
        for (std::size_t k = 0; k < c.size(); ++k) {
            CHECK(c[k].index == k);
        }
        CHECK_FALSE(c[candidate::hold].valid);    // not inside the arrival tolerances
        CHECK_FALSE(c[candidate::repeat].valid);  // no plan
        CHECK_FALSE(c[candidate::keep].valid);
        CHECK_FALSE(c[candidate::tangent].valid);  // no limiter
        CHECK_FALSE(c[candidate::tangent + 1].valid);
        CHECK_FALSE(c[candidate::count].valid);

        const double a_plan = s.agents[a].planning.acceleration;
        for (std::size_t k = 0; k < candidate::count; ++k) {
            if (!c[k].valid) {
                continue;
            }
            INFO("candidate " << k);
            CHECK(length(c[k].acceleration) <= a_plan * (1 + 1e-12));
            CHECK(length(c[k].intent_velocity) <= preference.cruise * (1 + 1e-12));
            CHECK(c[k].rest_velocity == Vec3{});
            CHECK(c[k].base_cost >= 0);
        }
        // preferred: wants 7.3 m/s more in one second, gets the planning acceleration.
        CHECK(c[candidate::preferred].acceleration.y == Approx(a_plan));
        CHECK(c[candidate::preferred].intent_velocity == preference.velocity);
        CHECK(c[candidate::preferred].brake_tick == s.tick + 2);  // one grace tick
        CHECK(c[candidate::preferred].hold_time == Approx(s.dt));
        CHECK(c[candidate::coast].acceleration == Vec3{});
        CHECK(c[candidate::coast].intent_velocity == Vec3{0, 6, 0});
        // brake: straight at the rest velocity, a Stop with no hold.
        CHECK(c[candidate::brake].acceleration.y == Approx(-s.agents[a].planning.contingency_brake));
        CHECK(c[candidate::brake].intent_velocity == Vec3{});
        CHECK(c[candidate::brake].hold_time == 0);
        CHECK(c[candidate::brake].brake_tick == s.tick);
        // Axes: e1 is the preferred heading (+y), e2 the lateral axis (+x for id 1).
        CHECK(c[candidate::axis + 0].acceleration.y == Approx(a_plan));
        CHECK(c[candidate::axis + 1].acceleration.y == Approx(-a_plan));
        CHECK(c[candidate::axis + 2].acceleration.x == Approx(a_plan));
        CHECK(c[candidate::axis + 3].acceleration.x == Approx(-a_plan));
        CHECK(std::fabs(c[candidate::axis + 4].acceleration.z) == Approx(a_plan));
        CHECK(c[candidate::axis + 4].acceleration.z == -c[candidate::axis + 5].acceleration.z);
        // Nudges turn the preferred acceleration sideways without exceeding the limit.
        CHECK(c[candidate::nudge + 0].acceleration.x > 0.1);
        CHECK(c[candidate::nudge + 2].acceleration.x < -0.1);
        CHECK(c[candidate::nudge + 0].acceleration.y > 1.0);
        // Nothing costs less than doing what is preferred, gently.
        for (std::size_t k = candidate::nudge; k < candidate::count; ++k) {
            CHECK(c[k].base_cost > c[candidate::preferred].base_cost);
        }
    }
    SECTION("with a plan: repeat and keep appear") {
        AgentMemory& m = s.memory[a];
        m.has_plan = true;
        m.order = OrderKind::Velocity;
        m.plan_tick = s.tick - 1;
        m.brake_tick = s.tick + 1;
        m.schedule_count = 1;
        m.schedule[0] = Vec3{0.5, 1.0, 0};
        m.rest_velocity = Vec3{};
        m.fallback_brake = 1.7;
        m.intent_velocity = Vec3{1, 9, 0};
        s.resolve(true);
        CHECK(generate_candidates(s.world, a, preference, Vec3{}, {}, c) == 27);
        // repeat flies toward last tick's intent at the response rate, inside the limit; the
        // acceleration is derived from that intent, not copied from the last order.
        CHECK(c[candidate::repeat].intent_velocity == Vec3{1, 9, 0});
        {
            const Vec3 toward = Vec3{1, 9, 0} - Vec3{0, 6, 0};
            const Vec3 acc = c[candidate::repeat].acceleration;
            CHECK(length(cross(acc, toward)) < 1e-9);
            CHECK(dot(acc, toward) > 0);
            const double asked = length(toward) / preference.response_time;
            const double limit = s.agents[a].planning.acceleration;
            CHECK(length(acc) == Approx(asked < limit ? asked : limit));
            CHECK_FALSE(acc == Vec3{0.5, 1.0, 0});
        }
        // An intent the velocity has already reached is repeated by coasting.
        m.intent_velocity = Vec3{0, 6, 0};
        s.resolve(true);
        generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        CHECK(length(c[candidate::repeat].acceleration) < 1e-12);
        m.intent_velocity = Vec3{1, 9, 0};
        s.resolve(true);
        generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        REQUIRE(c[candidate::keep].valid);
        CHECK(c[candidate::keep].acceleration == Vec3{});  // coast until the old order expires
        CHECK(c[candidate::keep].brake_tick == m.brake_tick);
        CHECK(c[candidate::keep].rest_velocity == m.rest_velocity);
        // The change term: repeating last tick's intent is cheaper than anything that only
        // differs by the intent.
        CHECK(c[candidate::repeat].base_cost <
              c[candidate::repeat].base_cost + s.config.selection.weight_change);

        // Once the old order has expired, keep is the brake it turned into.
        s.tick = m.brake_tick;
        s.resolve(true);
        generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        CHECK(c[candidate::keep].acceleration.y == Approx(-1.7));
        CHECK(c[candidate::keep].hold_time == 0);
    }
    SECTION("hold is offered only when the preference asks for it") {
        Preference holding = preference;
        holding.wants_hold = true;
        CHECK(generate_candidates(s.world, a, holding, Vec3{}, {}, c) == 26);
        REQUIRE(c[candidate::hold].valid);
        CHECK(c[candidate::hold].base_cost == 0);
        CHECK(c[candidate::hold].acceleration == Vec3{});
    }
    SECTION("velocity costs are judged against the speed that is asked for") {
        // The same 1 m/s short of the preference: a detail at cruise speed, half of the
        // manoeuvre at 2 m/s near a berth. The effort term is the same in both cases, so the
        // difference is the deviation term alone: weight 1 * (1 / 2)^2 against (1 / 12)^2.
        const auto coast_cost = [&](double wanted) {
            s.agent_inputs[a].velocity = Vec3{0, wanted - 1.0, 0};
            s.resolve(true);
            Preference p = s.preference_of(a);
            p.velocity = Vec3{0, wanted, 0};
            generate_candidates(s.world, a, p, Vec3{}, {}, c);
            return c[candidate::coast].base_cost - c[candidate::preferred].base_cost;
        };
        const double at_cruise = coast_cost(12.0);
        const double near_berth = coast_cost(2.0);
        CHECK(at_cruise > 0);
        CHECK(near_berth - at_cruise == Approx(1.0 / 4.0 - 1.0 / 144.0).epsilon(1e-6));
        // Not without bound: below 0.5 m/s the normaliser stays at 0.5 m/s.
        s.agent_inputs[a].velocity = Vec3{0, 0.3, 0};
        s.resolve(true);
        Preference slow = s.preference_of(a);
        slow.velocity = Vec3{0, 0.1, 0};
        generate_candidates(s.world, a, slow, Vec3{}, {}, c);
        const double floor_cost = c[candidate::coast].base_cost;
        slow.velocity = Vec3{0, 0.01, 0};
        generate_candidates(s.world, a, slow, Vec3{}, {}, c);
        CHECK(c[candidate::coast].base_cost < 2.0 * floor_cost + 1.0);
        CHECK(c[candidate::coast].base_cost < 4.0);
    }
    SECTION("the speed cap shortens what would exceed it") {
        s.agent_inputs[a].velocity = Vec3{0, 13.29, 0};
        s.resolve(true);
        const Preference fast = s.preference_of(a);
        generate_candidates(s.world, a, fast, Vec3{}, {}, c);
        const double cap = s.agents[a].planning.speed_cap;
        for (std::size_t k = 0; k < candidate::count; ++k) {
            if (c[k].valid) {
                INFO("candidate " << k);
                CHECK(length(Vec3{0, 13.29, 0} + c[k].acceleration * s.dt) <= cap * (1 + 1e-9));
            }
        }
    }
}

TEST_CASE("tangent_velocity passes at the asked distance on the asked side",
          "[selection][candidates][integration]") {
    const Vec3 position{0, 0, 0};
    const Vec3 other{0, 100, 0};
    const Vec3 other_velocity{0, -2, 0};
    const Vec3 preferred{0, 8, 0};
    const double distance = 12.0;
    const Vec3 side{1, 0, 0};

    const Vec3 v = tangent_velocity(position, preferred, other, other_velocity, distance, side);
    const Vec3 relative = v - other_velocity;
    CHECK(length(relative) == Approx(10.0));  // the relative speed is kept
    // The straight line along `relative` misses the other body by exactly `distance` ...
    const Vec3 r = position - other;
    const Vec3 miss = r - relative * (dot(r, relative) / dot(relative, relative));
    CHECK(length(miss) == Approx(distance));
    // ... on the side asked for.
    CHECK(dot(miss, side) > 0);

    // Mirror image for the other side.
    const Vec3 w = tangent_velocity(position, preferred, other, other_velocity, distance, -side);
    CHECK(w.x == Approx(-v.x));
    CHECK(w.y == Approx(v.y));

    // Already clear on that side: left alone.
    const Vec3 wide{6, 8, 0};
    CHECK(tangent_velocity(position, wide, other, Vec3{}, distance, side) == wide);
    // Inside the distance: straight out along the side.
    const Vec3 out = tangent_velocity(position, preferred, Vec3{0, 5, 0}, Vec3{}, distance, side);
    CHECK(out.x == Approx(8.0));
    CHECK(std::fabs(out.y) < 1e-12);
}

// --- Checks and tiers ------------------------------------------------------------------------

TEST_CASE("evaluate: tiers follow the three checks", "[selection][evaluate][integration]") {
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, 10, 0}, Vec3{0, 400, 0});

    const auto evaluate_candidate = [&](std::uint8_t index, std::uint32_t& checks) {
        s.resolve(true);
        const Preference preference = s.preference_of(a);
        std::array<Candidate, max_candidates> c;
        generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        std::uint32_t evictions = 0;
        const std::uint32_t count = collect_bodies(s.world, a, preference, s.memory[a], s.scratch,
                                                   evictions, false);
        PlanStart start;
        start.position = s.agents[a].position;
        start.velocity = s.agents[a].velocity;
        start.dt = s.dt;
        start.radius = s.agents[a].radius;
        const Path contingency =
                contingency_path(start, c[index].acceleration, c[index].hold_time,
                                 c[index].rest_velocity, s.agents[a].planning.contingency_brake);
        const Path intent = intent_path(start, c[index].acceleration, c[index].intent_velocity,
                                        s.agents[a].planning.acceleration);
        return evaluate(s.world, a, c[index], contingency, intent,
                        std::span<const ActiveBody>(s.scratch.data(), count), checks);
    };
    std::uint32_t checks = 0;

    SECTION("nothing near: clear, no limiter, cost is the base cost") {
        s.add_contact(1, ContactKind::Obstacle, Vec3{500, 0, 0}, Vec3{}, 10);
        const Evaluation e = evaluate_candidate(candidate::preferred, checks);
        CHECK(e.tier == tier::clear);
        CHECK(e.failed == Check::None);
        CHECK(e.limiter == BodyRef{});
        CHECK(e.closest_gap == infinity);
        CHECK_FALSE(e.wrong_side);
        CHECK(checks == 2);  // one contingency sweep, one intent sweep
    }
    SECTION("an obstacle inside the brake-out: the invariant is lost") {
        // Stopping from 10 m/s takes about 30 m; the obstacle's surface is 20 m ahead.
        s.add_contact(1, ContactKind::Obstacle, Vec3{0, 33.3, 0}, Vec3{}, 10);
        const Evaluation e = evaluate_candidate(candidate::brake, checks);
        CHECK(e.tier == tier::invariant_lost);
        CHECK(e.failed == Check::Invariant);
        CHECK(e.limiter == BodyRef{Entity::Contact, 0});
        CHECK(e.violation_gap < 0);
        CHECK(e.violation_time < 5.0);
        CHECK(e.required_gap == Approx(1.25));
        CHECK(checks == 1);  // I failing stops the evaluation
    }
    SECTION("an obstacle beyond the brake-out but on the way: correct later") {
        s.add_contact(1, ContactKind::Obstacle, Vec3{0, 80, 0}, Vec3{}, 10);
        const Evaluation e = evaluate_candidate(candidate::coast, checks);
        CHECK(e.tier == tier::correct_later);
        CHECK(e.failed == Check::Intent);
        CHECK(e.limiter == BodyRef{Entity::Contact, 0});
        // The gap is lost at (80 - 10 - 3.3 - 1.25) / 10 = 6.5 s; how finely the sweep
        // localises that is its own business, but never after the closest approach.
        CHECK(e.violation_time < 7.0);
        CHECK(e.violation_time <= e.closest_time);
        CHECK(e.cost > 0);  // comfort term
    }
    SECTION("crossing traffic that a stop would sit in front of: no clean stop") {
        // The agent's intent passes ahead of the vessel; its stop would end on the vessel's
        // line shortly before the vessel gets there.
        s.add_contact(1, ContactKind::Traffic, Vec3{-80, 32, 0}, Vec3{10, 0, 0}, 8);
        const Evaluation e = evaluate_candidate(candidate::coast, checks);
        CHECK(e.tier == tier::no_clean_stop);
        CHECK(e.failed == Check::CleanStop);
        CHECK(e.limiter == BodyRef{Entity::Contact, 0});
    }
    SECTION("traffic met both ways: conflict") {
        s.add_contact(1, ContactKind::Traffic, Vec3{0, 60, 0}, Vec3{0, -10, 0}, 8);
        const Evaluation e = evaluate_candidate(candidate::coast, checks);
        CHECK(e.tier == tier::conflict);
        CHECK(e.failed == Check::CleanStop);
        CHECK(e.violation_gap < 0);
        CHECK(e.violation_time < 3.0);
    }
    SECTION("inside the comfort gap only: clear, but it costs and names its limiter") {
        // A parallel lane-mate (same velocity, so its brake-out stays parallel too).
        s.add_agent(2, Vec3{9.6, 0, 0}, Vec3{0, 10, 0}, Vec3{9.6, 400, 0});
        const Evaluation e = evaluate_candidate(candidate::coast, checks);
        CHECK(e.tier == tier::clear);
        CHECK(e.limiter == BodyRef{Entity::Agent, 1});
        CHECK(e.closest_gap == Approx(3.0).margin(0.02));
        CHECK(e.required_gap == Approx(1.5));
        // Base: deviation (3.3 / 13.3)^2 plus effort 0.05 (it coasts where the preference
        // wants full acceleration). No comfort charge: the pair is 0.5 m inside the comfort
        // gap already and coasting alongside loses nothing more.
        const double base = (3.3 * 3.3) / (13.3 * 13.3) + 0.05;
        CHECK(e.cost == Approx(base).epsilon(1e-6));
    }
    SECTION("closing inside the comfort gap is charged for what it loses") {
        // The same lane-mate; this agent pushes toward it (axis + 2 is +x for id 1).
        s.add_agent(2, Vec3{9.6, 0, 0}, Vec3{0, 10, 0}, Vec3{9.6, 400, 0});
        s.resolve(true);
        const Preference preference = s.preference_of(a);
        std::array<Candidate, max_candidates> c;
        generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        REQUIRE(c[candidate::axis + 2].acceleration.x > 1.0);
        const Evaluation toward = evaluate_candidate(candidate::axis + 2, checks);
        CHECK(toward.closest_gap < 3.0);
        CHECK(toward.cost > c[candidate::axis + 2].base_cost + 1e-3);
        // Pulling away (axis + 3 is -x) opens the gap at once and is charged nothing.
        const Evaluation away = evaluate_candidate(candidate::axis + 3, checks);
        CHECK(away.tier == tier::clear);
        CHECK(away.cost == Approx(c[candidate::axis + 3].base_cost).epsilon(1e-9));
    }
}

// --- select() --------------------------------------------------------------------------------

TEST_CASE("select: in open space the preferred manoeuvre is the only one looked at",
          "[selection][select][integration]") {
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, 6, 0}, Vec3{0, 400, 0});
    s.add_agent(2, Vec3{200, 0, 0}, Vec3{0, 6, 0}, Vec3{200, 400, 0});
    s.add_contact(1, ContactKind::Obstacle, Vec3{-300, 0, 0}, Vec3{}, 42);
    s.resolve(true);
    const Preference preference = s.preference_of(a);
    const Path before = s.contingency[a];

    const Decision d = select(s.world, a, preference, s.memory[a], s.scratch, true);
    CHECK(d.chosen.index == candidate::preferred);
    CHECK(d.evaluation.tier == tier::clear);
    CHECK(d.evaluation.failed == Check::None);
    CHECK(d.evaluated == 1);
    CHECK(d.generated == 25);
    CHECK(d.pair_checks == 0);  // the bounds show both bodies clear of both paths
    CHECK_FALSE(d.kept_rest_velocity);
    CHECK(d.preferred.tier == tier::clear);
    CHECK(d.chosen.acceleration.y == Approx(1.8));

    // A World without bounds: the same decision, from two sweeps for each of the two bodies.
    Scene bare = s;
    bare.resolve(true);
    bare.world.contingency_bounds = {};
    bare.world.intent_bounds = {};
    const Decision swept = select(bare.world, a, preference, bare.memory[a], bare.scratch, true);
    CHECK(swept.pair_checks == 4);
    CHECK(same_decision(d, swept));

    // The winner's paths are published for those who decide later, and their bounds with them.
    CHECK(s.contingency_bounds[a].node(3).at == path_bounds(s.contingency[a]).node(3).at);
    CHECK(s.intent_bounds[a].node(3).at == path_bounds(s.intent[a]).node(3).at);
    CHECK(s.decided[a] == 1);
    CHECK(s.decided[1] == 0);
    CHECK_FALSE(s.contingency[a].rest_time == before.rest_time);
    CHECK(state_at(s.contingency[a], s.dt).velocity.y == Approx(6.0 + 1.8 * s.dt));
    // The intent holds the preferred velocity on the way and stops for the target: it ends at
    // rest on the berth, not 400 m beyond it.
    CHECK(state_at(s.intent[a], 10.0).velocity.y == Approx(preference.velocity.y));
    CHECK(length(state_at(s.intent[a], 120.0).velocity) < 1e-9);
    CHECK(length(state_at(s.intent[a], 120.0).position - Vec3{0, 400, 0}) < 1e-6);
    // The contingency ends at the rest velocity.
    CHECK(length(state_at(s.contingency[a], 60.0).velocity) < 1e-9);
}

TEST_CASE("select: a blocked preference gives way to a cleared alternative",
          "[selection][select][integration]") {
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, 10, 0}, Vec3{0, 400, 0});
    s.add_contact(1, ContactKind::Obstacle, Vec3{1, 70, 0}, Vec3{}, 10);
    s.resolve(true);
    const Preference preference = s.preference_of(a);
    const Decision d = select(s.world, a, preference, s.memory[a], s.scratch, true);

    // Preferred accelerates straight at the obstacle: its brake-out is still clear (tier 2 at
    // worst), carrying on is not.
    CHECK(d.preferred.tier >= tier::correct_later);
    CHECK(d.preferred.limiter == BodyRef{Entity::Contact, 0});
    CHECK(d.evaluation.tier <= d.preferred.tier);
    CHECK(d.chosen.index != candidate::preferred);
    CHECK(d.evaluated > 1);
    CHECK(d.generated >= 26);  // a tangent candidate was added
    // It goes round on the side it already leans to (the obstacle is at +x, so toward -x).
    CHECK(d.chosen.intent_velocity.x < 0);
    CHECK(length(d.chosen.acceleration) <= 1.8 * (1 + 1e-12));
    // The passing side against the obstacle is latched.
    REQUIRE(find_side(s.memory[a], Entity::Contact, 1) != nullptr);
    CHECK(find_side(s.memory[a], Entity::Contact, 1)->side.x < -0.99);
}

TEST_CASE("evaluate: a pass on the wrong side of a latched body is marked",
          "[selection][evaluate][sides][integration]") {
    // The agent flies +y and coasts past an obstacle 11 m to its +x side: 2.7 m of surface
    // gap, more than the required 1.25 m and less than the comfort gap, so the pass is clear
    // and the only thing that can be wrong with it is its side. At closest approach the
    // agent is displaced from the obstacle along -x.
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, 10, 0}, Vec3{0, 400, 0});
    s.add_contact(1, ContactKind::Obstacle, Vec3{11, 60, 0}, Vec3{}, 5);
    s.resolve(true);
    const Preference preference = s.preference_of(a);
    std::array<Candidate, max_candidates> c;
    generate_candidates(s.world, a, preference, Vec3{}, {}, c);
    std::uint32_t evictions = 0;
    const std::uint32_t count =
            collect_bodies(s.world, a, preference, s.memory[a], s.scratch, evictions, false);
    REQUIRE(count == 1);
    REQUIRE(s.scratch[0].body == BodyRef{Entity::Contact, 0});
    PlanStart start;
    start.position = s.agents[a].position;
    start.velocity = s.agents[a].velocity;
    start.dt = s.dt;
    start.radius = s.agents[a].radius;
    const Candidate& coast = c[candidate::coast];
    const Path contingency = contingency_path(start, coast.acceleration, coast.hold_time,
                                              coast.rest_velocity,
                                              s.agents[a].planning.contingency_brake);
    const Path intent = intent_path(start, coast.acceleration, coast.intent_velocity,
                                    s.agents[a].planning.acceleration);
    const auto with_side = [&](bool has_side, Vec3 side) {
        s.scratch[0].has_side = has_side;
        s.scratch[0].side = side;
        std::uint32_t checks = 0;
        return evaluate(s.world, a, coast, contingency, intent,
                        std::span<const ActiveBody>(s.scratch.data(), count), checks);
    };

    const Evaluation right = with_side(true, Vec3{-1, 0, 0});
    const Evaluation wrong = with_side(true, Vec3{1, 0, 0});
    const Evaluation none = with_side(false, Vec3{1, 0, 0});
    // The pass itself is the same pass each time.
    for (const Evaluation* e : {&right, &wrong, &none}) {
        CHECK(e->tier == tier::clear);
        CHECK(e->limiter == BodyRef{Entity::Contact, 0});
        CHECK(e->closest_gap > 1.25);
        CHECK(e->closest_gap < s.scratch[0].comfort_gap);
        CHECK(e->cost == right.cost);
    }
    CHECK_FALSE(right.wrong_side);
    CHECK(wrong.wrong_side);
    CHECK_FALSE(none.wrong_side);  // a side that is not latched binds nothing
    // Across the side (the body dead abeam along the side's normal) is not against it.
    CHECK_FALSE(with_side(true, Vec3{0, 0, 1}).wrong_side);
    // And the mark outranks cost within a tier: the same pass on the right side wins.
    CHECK(better(right, candidate::coast, wrong, candidate::coast));
    CHECK_FALSE(better(wrong, candidate::coast, right, candidate::coast));
}

TEST_CASE("select: a latched passing side is kept against the cheaper way round",
          "[selection][select][sides][integration]") {
    // The scene of "a blocked preference gives way to a cleared alternative": the obstacle
    // is 1 m to +x of the agent's line, and with no side latched the agent goes round by -x.
    const auto decide = [](bool latched, Vec3 side) {
        Scene s;
        const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, 10, 0}, Vec3{0, 400, 0});
        s.add_contact(1, ContactKind::Obstacle, Vec3{1, 70, 0}, Vec3{}, 10);
        if (latched) {
            bool evicted = false;
            latch_side(s.memory[a], Entity::Contact, 1, side, s.tick, evicted);
        }
        s.resolve(true);
        const Preference preference = s.preference_of(a);
        return select(s.world, a, preference, s.memory[a], s.scratch, true);
    };
    const Decision free = decide(false, Vec3{});
    const Decision same = decide(true, Vec3{-1, 0, 0});
    const Decision against = decide(true, Vec3{1, 0, 0});

    // Straight on leans to -x of the obstacle: that is the wrong side only for the third.
    CHECK_FALSE(free.preferred.wrong_side);
    CHECK_FALSE(same.preferred.wrong_side);
    CHECK(against.preferred.wrong_side);

    CHECK(free.chosen.intent_velocity.x < 0);
    CHECK(same.chosen.intent_velocity.x < 0);
    CHECK(same_decision(free, same));
    // Latched to +x it goes round by +x, the longer way, and not on the wrong side.
    CHECK(against.chosen.intent_velocity.x > 0);
    CHECK_FALSE(against.evaluation.wrong_side);
    CHECK(against.evaluation.tier <= tier::no_clean_stop);
    CHECK_FALSE(same_decision(free, against));
}

TEST_CASE("evaluate: a new contingency is certified with two sweep tolerances to spare",
          "[selection][evaluate][certify][integration]") {
    // An agent at rest beside an obstacle at rest: its contingency is to stay where it is,
    // and the sweep of two bodies that stand still reports their gap exactly. The required
    // gap is 1.25 m (1 m and the agent's tracking tolerance) and the sweep tolerance 5 mm.
    // `excess` is what the pair has beyond the required gap.
    const auto tiers = [](double excess, std::uint8_t& fresh, std::uint8_t& kept) {
        Scene s;
        const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{}, Vec3{0, 400, 0});
        s.add_contact(1, ContactKind::Obstacle, Vec3{3.3 + 10.0 + 1.25 + excess, 0, 0}, Vec3{},
                      10);
        s.resolve(true);
        const Preference preference = s.preference_of(a);
        std::array<Candidate, max_candidates> c;
        generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        std::uint32_t evictions = 0;
        const std::uint32_t count = collect_bodies(s.world, a, preference, s.memory[a],
                                                   s.scratch, evictions, false);
        REQUIRE(count == 1);
        REQUIRE(s.scratch[0].invariant);
        REQUIRE(s.scratch[0].required_gap == Approx(1.25).epsilon(1e-12));
        REQUIRE(s.config.safety.sweep_tolerance == 0.005);
        PlanStart start;
        start.position = s.agents[a].position;
        start.velocity = s.agents[a].velocity;
        start.dt = s.dt;
        start.radius = s.agents[a].radius;
        Candidate stand = c[candidate::coast];
        REQUIRE(stand.acceleration == Vec3{});
        const Path contingency =
                contingency_path(start, stand.acceleration, stand.hold_time, stand.rest_velocity,
                                 s.agents[a].planning.contingency_brake);
        const Path intent = intent_path(start, stand.acceleration, stand.intent_velocity,
                                        s.agents[a].planning.acceleration);
        const std::span<const ActiveBody> bodies(s.scratch.data(), count);
        std::uint32_t checks = 0;
        const Evaluation as_new = evaluate(s.world, a, stand, contingency, intent, bodies, checks);
        // The same path, offered as the remainder of the plan already certified.
        stand.index = candidate::keep;
        const Evaluation as_kept =
                evaluate(s.world, a, stand, contingency, intent, bodies, checks);
        fresh = as_new.tier;
        kept = as_kept.tier;
        if (as_new.tier == tier::invariant_lost) {
            CHECK(as_new.failed == Check::Invariant);
            CHECK(as_new.limiter == BodyRef{Entity::Contact, 0});
        }
    };
    std::uint8_t fresh = 0;
    std::uint8_t kept = 0;

    // Short of the required gap: nothing passes. (A margin taken off instead of added on
    // would certify this one.)
    tiers(-0.005, fresh, kept);
    CHECK(fresh == tier::invariant_lost);
    CHECK(kept == tier::invariant_lost);
    // The required gap and half the margin: enough to keep a plan, not to certify a new one.
    tiers(0.005, fresh, kept);
    CHECK(fresh == tier::invariant_lost);
    CHECK(kept != tier::invariant_lost);
    // Just under the whole margin of two tolerances, and just over it.
    tiers(0.0099, fresh, kept);
    CHECK(fresh == tier::invariant_lost);
    CHECK(kept != tier::invariant_lost);
    tiers(0.0101, fresh, kept);
    CHECK(fresh != tier::invariant_lost);
    CHECK(kept != tier::invariant_lost);
}

TEST_CASE("evaluate: a plan certified at the limit is still certified when it is swept again",
          "[selection][evaluate][certify][integration]") {
    // What the margin is for. An agent at 10 m/s brakes out past an obstacle abeam of its
    // track, and the obstacle is put at 600 distances 50 micrometres apart round the one at
    // which the brake-out keeps exactly the required gap. Wherever that plan is certified as
    // a new one it is committed and flown, and each tick its remainder is swept again from
    // where the agent then is, in other pieces, as `keep`. It must show the required gap
    // every time: a sweep reports up to two tolerances less than the true gap, and by how
    // much depends on where its pieces fall.
    //
    // What this does and does not show. It fails if a plan short of the required gap is
    // certified (the margin taken off instead of added: 80 such plans, 3784 remainders lost)
    // and if a plan with margin and sweep error in hand is refused. It does NOT fail with
    // the margin at zero: in this scene the sweep of the fresh plan is the one that reports
    // least (1.8 mm under the true gap), so 484 plans are then certified and none of their
    // 67760 remainders is lost. The margin is owed to the sweep's contract, which allows the
    // later sweep to report up to two tolerances less; its size and sign are pinned by the
    // test above.
    int certified = 0;
    int refused = 0;
    int resweeps = 0;
    int lost = 0;
    for (int k = 0; k < 600; ++k) {
        Scene s;
        const double excess = -0.004 + 0.00005 * k;  // m beyond the required gap, abeam
        const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, 10, 0}, Vec3{0, 400, 0});
        s.add_contact(1, ContactKind::Obstacle, Vec3{3.3 + 10.0 + 1.25 + excess, 15, 0}, Vec3{},
                      10);
        s.resolve(true);
        Preference preference = s.preference_of(a);
        std::array<Candidate, max_candidates> c;
        generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        std::uint32_t evictions = 0;
        std::uint32_t count = collect_bodies(s.world, a, preference, s.memory[a], s.scratch,
                                             evictions, false);
        REQUIRE(count == 1);
        REQUIRE(s.scratch[0].invariant);
        PlanStart start;
        start.position = s.agents[a].position;
        start.velocity = s.agents[a].velocity;
        start.dt = s.dt;
        start.radius = s.agents[a].radius;
        const Candidate& brake = c[candidate::brake];
        const Path contingency =
                contingency_path(start, brake.acceleration, brake.hold_time, brake.rest_velocity,
                                 s.agents[a].planning.contingency_brake);
        const Path intent = intent_path(start, brake.acceleration, brake.intent_velocity,
                                        s.agents[a].planning.acceleration);
        std::uint32_t checks = 0;
        const Evaluation fresh =
                evaluate(s.world, a, brake, contingency, intent,
                         std::span<const ActiveBody>(s.scratch.data(), count), checks);
        if (fresh.tier == tier::invariant_lost) {
            ++refused;
            // Never refused with the margin and the sweep's own two tolerances in hand.
            CHECK(excess < 0.0201);
            continue;
        }
        ++certified;
        // Never certified short of the required gap.
        CHECK(excess >= 0.0);

        Decision d;
        d.chosen = brake;
        d.evaluation = fresh;
        Path flown = contingency;
        for (int t = 0; t < 140; ++t) {
            s.commit(a, d);
            const PathState next = state_at(flown, s.dt);
            s.agent_inputs[a].position = next.position;
            s.agent_inputs[a].velocity = next.velocity;
            ++s.tick;
            s.resolve(true);
            preference = s.preference_of(a);
            generate_candidates(s.world, a, preference, Vec3{}, {}, c);
            REQUIRE(c[candidate::keep].index == candidate::keep);
            count = collect_bodies(s.world, a, preference, s.memory[a], s.scratch, evictions,
                                   false);
            const Evaluation kept =
                    evaluate(s.world, a, c[candidate::keep], s.contingency[a], s.intent[a],
                             std::span<const ActiveBody>(s.scratch.data(), count), checks);
            ++resweeps;
            lost += kept.tier == tier::invariant_lost;
            d.chosen = c[candidate::keep];
            d.evaluation = kept;
            flown = s.contingency[a];
        }
    }
    INFO(certified << " plans certified, " << refused << " refused, " << resweeps
                   << " sweeps of a remainder, " << lost << " with the invariant lost");
    CHECK(certified >= 100);
    CHECK(refused >= 100);
    CHECK(lost == 0);
}

TEST_CASE("evaluate: a pair at rest at the certified gap can still move apart",
          "[selection][evaluate][certify][integration]") {
    // Two agents have stopped for one another 0.2 mm outside the gap a new contingency is
    // certified against (1.5 m and two sweep tolerances). The sweep reports the first tick of
    // any manoeuvre up to half a millimetre short, so every order but "stay" used to fail
    // check I, the one straight apart included: neither could ever leave again.
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{}, Vec3{-400, 0, 0});
    s.add_agent(2, Vec3{6.6 + 1.5102, 0, 0}, Vec3{}, Vec3{400, 0, 0});
    s.resolve(true);
    const Preference preference = s.preference_of(a);
    std::array<Candidate, max_candidates> c;
    generate_candidates(s.world, a, preference, Vec3{}, {}, c);
    std::uint32_t evictions = 0;
    const std::uint32_t count =
            collect_bodies(s.world, a, preference, s.memory[a], s.scratch, evictions, false);
    REQUIRE(count == 1);
    REQUIRE(s.scratch[0].invariant);
    REQUIRE(s.scratch[0].required_gap == Approx(1.5).epsilon(1e-12));
    const auto tier_of = [&](Vec3 acceleration) {
        PlanStart start;
        start.position = s.agents[a].position;
        start.velocity = s.agents[a].velocity;
        start.dt = s.dt;
        start.radius = s.agents[a].radius;
        Candidate pushed = c[candidate::coast];
        pushed.acceleration = acceleration;
        const Path contingency =
                contingency_path(start, pushed.acceleration, pushed.hold_time,
                                 pushed.rest_velocity, s.agents[a].planning.contingency_brake);
        const Path intent = intent_path(start, pushed.acceleration, pushed.intent_velocity,
                                        s.agents[a].planning.acceleration);
        std::uint32_t checks = 0;
        return evaluate(s.world, a, pushed, contingency, intent,
                        std::span<const ActiveBody>(s.scratch.data(), count), checks)
                .tier;
    };
    CHECK(tier_of(Vec3{-1.5, 0, 0}) != tier::invariant_lost);  // apart
    CHECK(tier_of(Vec3{1.5, 0, 0}) == tier::invariant_lost);   // together: still refused
}

TEST_CASE("select: a squeezing agent keeps no comfort gap to agents, and still does to obstacles",
          "[selection][select][integration]") {
    // Beside a lane-mate inside the comfort gap, or bound to pass an obstacle inside it, with
    // a preference that leans across.
    const auto choice = [](bool agent, bool squeeze) {
        Scene s;
        const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{0, 10, 0}, Vec3{4, 400, 0});
        if (agent) {
            s.add_agent(2, Vec3{6.6 + 2.8, 0, 0}, Vec3{0, 10, 0}, Vec3{6.6 + 2.8, 400, 0});
        } else {
            s.add_contact(1, ContactKind::Obstacle, Vec3{3.3 + 10.0 + 2.0, 40, 0}, Vec3{}, 10);
        }
        s.resolve(true);
        Preference preference = s.preference_of(a);
        preference.velocity = {0.3, 10.0, 0};
        preference.squeeze = squeeze;
        const Decision d = select(s.world, a, preference, s.memory[a], s.scratch, true);
        CHECK(d.evaluation.tier == tier::clear);
        return d;
    };
    // Leaning across costs comfort against the agent, and nothing to one that squeezes. The
    // required gap is checked all the same: it comes no nearer than that.
    const Decision free = choice(true, false);
    const Decision squeezed = choice(true, true);
    CHECK(free.preferred.cost > 0.1);
    CHECK(squeezed.preferred.cost < 1e-9);
    CHECK(squeezed.preferred.closest_gap == free.preferred.closest_gap);
    CHECK(squeezed.preferred.closest_gap >= squeezed.preferred.required_gap);
    // Against the obstacle nothing changes.
    const Decision wall = choice(false, false);
    CHECK(wall.preferred.cost > 0.01);
    CHECK(same_decision(wall, choice(false, true)));
}

TEST_CASE("select: an obstacle dead ahead is never hit", "[selection][select][integration]") {
    // The preference here flies straight at the obstacle for ever (no detour module in this
    // test), so everything that keeps the agent out is selection.
    Scene on;
    on.add_agent(1, Vec3{0, 0, 0}, Vec3{}, Vec3{0, 300, 0});
    on.add_contact(1, ContactKind::Obstacle, Vec3{0.5, 150, 0}, Vec3{}, 20);
    Scene off = on;
    const RunSummary run = run_both(on, off, 1200);
    CHECK(run.culling_neutral);
    CHECK(run.worst_tier <= tier::correct_later);  // never a conflict, never the invariant
    CHECK(run.smallest_contact_gap >= 1.25);
    // It got past: the tangent and nudge candidates take it round.
    CHECK(on.agent_inputs[0].position.y > 200.0);
}

TEST_CASE("select: two agents head-on pass each other", "[selection][select][integration]") {
    Scene on;
    on.add_agent(1, Vec3{0, -80, 0}, Vec3{0, 8, 0}, Vec3{0, 80, 0});
    on.add_agent(2, Vec3{0, 80, 0}, Vec3{0, -8, 0}, Vec3{0, -80, 0});
    Scene off = on;
    const RunSummary run = run_both(on, off, 900);
    CHECK(run.culling_neutral);
    CHECK(run.worst_tier <= tier::correct_later);
    CHECK(run.smallest_gap >= 1.5);
    // Both got to the other end.
    CHECK(length(on.agent_inputs[0].position - Vec3{0, 80, 0}) < 2.0);
    CHECK(length(on.agent_inputs[1].position - Vec3{0, -80, 0}) < 2.0);
    // They latched mirror-image sides.
    const PassingSide* first = find_side(on.memory[0], Entity::Agent, 2);
    const PassingSide* second = find_side(on.memory[1], Entity::Agent, 1);
    if (first != nullptr && second != nullptr) {
        CHECK(first->side == -second->side);
    }
}

TEST_CASE("select: a school in step stays clear and cheap", "[selection][select][integration]") {
    Scene on;
    Id id = 100;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 2; ++column) {
            for (int layer = 0; layer < 2; ++layer) {
                const Vec3 p{12.0 * column, 12.0 * row, 12.0 * layer};
                on.add_agent(++id, p, Vec3{}, p + Vec3{0, 300, 0});
            }
        }
    }
    on.add_contact(1, ContactKind::Obstacle, Vec3{120, 150, 0}, Vec3{}, 42);
    Scene off = on;
    const RunSummary run = run_both(on, off, 800);
    CHECK(run.culling_neutral);
    CHECK(run.worst_tier == tier::clear);
    CHECK(run.smallest_gap >= 1.5);
    // Flying in step nobody has to look far: close to one candidate per decision.
    const double per_decision = static_cast<double>(run.evaluated) /
                                static_cast<double>(run.decisions);
    CHECK(per_decision < 3.0);
    for (std::size_t k = 0; k < on.agent_inputs.size(); ++k) {
        CHECK(length(on.agent_inputs[k].position - on.destinations[k]) < 3.0);
    }
}

TEST_CASE("select: a weak agent ahead and crossing traffic, culling changes nothing",
          "[selection][select][integration]") {
    Scene on;
    on.add_agent(1, Vec3{0, 0, 0}, Vec3{}, Vec3{0, 250, 0});
    on.add_agent(2, Vec3{0, 12, 0}, Vec3{}, Vec3{0, 262, 0}, 0.5);  // slow, directly ahead
    on.add_agent(3, Vec3{12, 0, 0}, Vec3{}, Vec3{12, 250, 0});
    on.add_agent(4, Vec3{60, 125, 0}, Vec3{-2, 0, 0}, Vec3{});
    on.agent_inputs[3].state = FlightState::Uncontrolled;  // drifts across the lanes
    on.add_contact(1, ContactKind::Traffic, Vec3{-200, 180, 4}, Vec3{9, 0, 0}, 8, 0.2);
    Scene off = on;
    const RunSummary run = run_both(on, off, 1000);
    CHECK(run.culling_neutral);
    // Cooperating agents never lose the invariant, whatever traffic does.
    CHECK(run.worst_tier <= tier::conflict);
    CHECK(run.smallest_gap >= 1.25);
}

TEST_CASE("select: the kept plan carries the invariant from tick to tick",
          "[selection][select][integration]") {
    // Follower behind a leader that stops dead: the follower's own certified contingency is
    // all that keeps them apart, and it must stay available on every tick.
    Scene s;
    s.add_agent(1, Vec3{0, 0, 0}, Vec3{0, 13, 0}, Vec3{0, 500, 0});
    s.add_agent(2, Vec3{0, 60, 0}, Vec3{0, 13, 0}, Vec3{0, 70, 0});  // stops 10 m on
    for (int t = 0; t < 700; ++t) {
        const std::vector<Decision> d = run_tick(s, true);
        INFO("tick " << t);
        REQUIRE(d[0].evaluation.tier < tier::invariant_lost);
        REQUIRE(d[1].evaluation.tier < tier::invariant_lost);
        REQUIRE(surface_gap(s, 0, 1) >= 1.5);
    }
}

TEST_CASE("select: a new rest velocity is adopted only when its brake-out is clear",
          "[selection][select][integration]") {
    Scene s;
    const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{}, Vec3{0, 0, 0});
    s.group_all(1, Vec3{});
    // A committed plan at rest velocity zero.
    for (int t = 0; t < 3; ++t) {
        run_tick(s, true);
    }
    REQUIRE(s.memory[a].has_plan);
    REQUIRE(s.memory[a].rest_velocity == Vec3{});

    SECTION("nothing in the way: the new rest velocity is taken at once") {
        s.group_inputs[0].frame.velocity = Vec3{0, 5, 0};
        const std::vector<Decision> d = run_tick(s, true);
        CHECK_FALSE(d[a].kept_rest_velocity);
        CHECK(d[a].chosen.rest_velocity == Vec3{0, 5, 0});
        CHECK(d[a].evaluation.tier <= tier::correct_later);
        CHECK(s.memory[a].rest_velocity == Vec3{0, 5, 0});
    }
    SECTION("an obstacle on the new course: the old contingency is kept, with no conflict") {
        // "At rest" in the new frame means drifting at 5 m/s into the obstacle.
        s.add_contact(1, ContactKind::Obstacle, Vec3{0, 25, 0}, Vec3{}, 10);
        s.group_inputs[0].frame.velocity = Vec3{0, 5, 0};
        const std::vector<Decision> d = run_tick(s, true);
        CHECK(d[a].kept_rest_velocity);
        CHECK(d[a].chosen.rest_velocity == Vec3{});
        CHECK(d[a].evaluation.tier <= tier::correct_later);
        CHECK(s.memory[a].rest_velocity == Vec3{});
        // Later agents see it as a body with the old rest velocity.
        CHECK(s.agents[a].rest_velocity == Vec3{});
    }
}

TEST_CASE("select: a start that is already too close is reported, with a bounded order",
          "[selection][select][integration]") {
    // +-5 m, closing at 16 m/s: no manoeuvre keeps the gap (design, section 10, A03).
    Scene s;
    s.add_agent(1, Vec3{0, -5, 0}, Vec3{0, 8, 0}, Vec3{0, 80, 0});
    s.add_agent(2, Vec3{0, 5, 0}, Vec3{0, -8, 0}, Vec3{0, -80, 0});
    const std::vector<Decision> d = run_tick(s, true);
    for (std::size_t k = 0; k < 2; ++k) {
        CHECK(d[k].evaluation.tier == tier::invariant_lost);
        CHECK(d[k].evaluation.failed == Check::Invariant);
        CHECK(d[k].evaluation.violation_gap < 0);
        CHECK(d[k].evaluation.violation_time < 1.0);
        CHECK(is_finite(d[k].chosen.acceleration));
        CHECK(length(d[k].chosen.acceleration) <= 1.8 * (1 + 1e-12));
        CHECK(d[k].evaluated >= 20);  // everything was tried
    }
    // The first to decide opens the gap as far as it can: it does not accelerate into it.
    CHECK(d[0].chosen.acceleration.y <= 0);
}

TEST_CASE("select: a holding agent keeps station while others pass",
          "[selection][select][integration]") {
    Scene s;
    const std::uint32_t parked = s.add_agent(1, Vec3{0, 0, 0}, Vec3{}, Vec3{0, 0, 0});
    const std::uint32_t mover = s.add_agent(2, Vec3{9, -60, 0}, Vec3{0, 8, 0}, Vec3{9, 60, 0});
    for (int t = 0; t < 400; ++t) {
        s.resolve(true);
        Preference hold = s.preference_of(parked);
        hold.wants_hold = true;
        const Preference go = s.preference_of(mover);
        const Decision first = select(s.world, parked, hold, s.memory[parked], s.scratch, true);
        const Decision second = select(s.world, mover, go, s.memory[mover], s.scratch, true);
        INFO("tick " << t);
        // The holder ignores the mover's intent and stays; the mover goes round.
        REQUIRE(first.chosen.index == candidate::hold);
        REQUIRE(first.evaluation.tier == tier::clear);
        REQUIRE(second.evaluation.tier <= tier::correct_later);
        // Its certified ball is its proxy plus the hold allowance.
        REQUIRE(s.contingency[parked].radius == Approx(3.3 + 0.75));
        s.commit(parked, first);
        s.commit(mover, second);
        const PathState next = state_at(s.contingency[mover], s.dt);
        s.agent_inputs[mover].position = next.position;
        s.agent_inputs[mover].velocity = next.velocity;
        ++s.tick;
        // Moving and holding: 1.5 m plus the allowance.
        REQUIRE(surface_gap(s, 0, 1) >= 1.5 + 0.75);
    }
    CHECK(s.agent_inputs[mover].position.y > 30.0);
}

TEST_CASE("cull: a body at the edge of the cull is one no covered candidate fails on",
          "[selection][cull][integration]") {
    // The cull drops a body when the reference contingency clears it by the asked gap, the
    // stray bound D and a slack of a few sweep tolerances. The slack has two jobs: a new
    // contingency is asked for two tolerances more than the required gap, and a sweep can
    // report up to two tolerances less than the true gap. A body dropped without it could
    // still fail the check it was dropped from.
    //
    // The scene makes D as tight as it gets. A hovering agent that brakes to rest has
    // nothing in D but what one commit at full acceleration adds, and its preferred
    // manoeuvre is that commit, straight at an obstacle. The obstacle is moved through the
    // distance at which the cull begins to apply in steps of a quarter of a millimetre, and
    // at every distance each candidate is predicted twice: against the culled list and
    // against the full one. With the slack at zero the preferred manoeuvre fails check I
    // against the full list at distances where the cull has already dropped the obstacle.
    int culled_distances = 0;
    int swept_distances = 0;
    int culled_candidates = 0;
    double first_culled = infinity;
    double closest_culled_margin = infinity;
    for (int step = 0; step <= 1200; ++step) {
        const double extra = 0.00025 * step;  // m beyond touching at the required gap
        Scene s;
        const std::uint32_t a = s.add_agent(1, Vec3{}, Vec3{}, Vec3{0, 400, 0});
        const double obstacle_radius = 10.0;
        s.add_contact(1, ContactKind::Obstacle,
                      Vec3{0, 3.3 + obstacle_radius + 1.25 + extra, 0}, Vec3{}, obstacle_radius);
        s.resolve(true);
        const Preference preference = s.preference_of(a);
        std::array<Candidate, max_candidates> c;
        generate_candidates(s.world, a, preference, Vec3{}, {}, c);
        REQUIRE(length(c[candidate::preferred].acceleration) > 1.7);
        REQUIRE(c[candidate::preferred].acceleration.y > 1.7);

        std::vector<ActiveBody> full(s.scratch.size());
        std::uint32_t evictions = 0;
        REQUIRE(collect_bodies(s.world, a, preference, s.memory[a], full, evictions, false) == 1);
        REQUIRE(collect_bodies(s.world, a, preference, s.memory[a], s.scratch, evictions, true) ==
                1);
        REQUIRE(full[0].required_gap == Approx(1.25));
        REQUIRE(full[0].invariant);
        const bool culled = !s.scratch[0].check_contingency;
        if (culled) {
            ++culled_distances;
            first_culled = std::fmin(first_culled, extra);
        } else {
            ++swept_distances;
            // The cull is monotone in the distance: once it applies it keeps applying.
            REQUIRE(culled_distances == 0);
        }

        PlanStart start;
        start.position = s.agents[a].position;
        start.velocity = s.agents[a].velocity;
        start.dt = s.dt;
        start.radius = s.agents[a].radius;
        for (const Candidate& candidate : c) {
            if (!candidate.valid || candidate.index == candidate::hold ||
                candidate.index == candidate::keep) {
                continue;
            }
            const Path contingency =
                    contingency_path(start, candidate.acceleration, candidate.hold_time,
                                     candidate.rest_velocity,
                                     s.agents[a].planning.contingency_brake);
            const Path intent = intent_path(start, candidate.acceleration,
                                            candidate.intent_velocity,
                                            s.agents[a].planning.acceleration);
            std::uint32_t checks = 0;
            const Evaluation with_cull =
                    evaluate(s.world, a, candidate, contingency, intent,
                             std::span<const ActiveBody>(s.scratch.data(), 1), checks);
            const Evaluation without =
                    evaluate(s.world, a, candidate, contingency, intent,
                             std::span<const ActiveBody>(full.data(), 1), checks);
            INFO("obstacle " << extra << " m beyond the required gap, candidate "
                             << static_cast<int>(candidate.index));
            REQUIRE(with_cull.tier == without.tier);
            REQUIRE(with_cull.failed == without.failed);
            REQUIRE(with_cull.cost == without.cost);
            REQUIRE(with_cull.violation_gap == without.violation_gap);
            if (culled) {
                ++culled_candidates;
                // What the candidate's own check I sweep leaves over, where the cull spared it.
                const Clearance swept =
                        sweep(contingency, constant_velocity_path(s.world.contacts[0].position, Vec3{},
                                                                 obstacle_radius, 0.0, 0.0), 0.0,
                              contingency.rest_time, full[0].required_gap,
                              s.config.safety.sweep_tolerance);
                closest_culled_margin =
                        std::fmin(closest_culled_margin, swept.gap - full[0].required_gap);
            }
        }
    }
    // The scan crossed the edge of the cull, and well inside it on both sides.
    CHECK(swept_distances > 100);
    CHECK(culled_distances > 100);
    CHECK(culled_candidates > 1000);
    // D here is a few centimetres, and the slack is 2.5 cm of the distance to the edge.
    CHECK(first_culled > 5 * 0.005);
    CHECK(first_culled < 0.25);
    // The margin the slack buys: every candidate the cull spared a sweep shows the required
    // gap with the certification margin of two tolerances to spare. Without the slack the
    // closest of them is short of it.
    CHECK(closest_culled_margin >= 2 * 0.005);
}
