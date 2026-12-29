// A vessel that does not yield, crossing late.
//
// The defect (design risk 5 as it stood): an agent comes up to the track of a crossing
// vessel that is still seconds away. Flying on would clear it by a wide margin, but for
// about two seconds of the approach a brake-out would come to rest on the track before the
// vessel has gone by, so every manoeuvre that flies on has no clean stop (check F). The one
// "clean" stop left is to brake now and end at the edge of the track, and it used to outrank
// everything else: the agent braked to a stand and let the vessel pass at the bare required
// gap. A stop that is a closer call than the flight it replaces no longer counts as clean
// (select.cpp, raise_stop_gaps).
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "flight_mini.h"
#include "flight_support.h"
#include "test_selection_scene.h"

using Catch::Approx;
using flightweave::ContactKind;
using flightweave::Status;
using flightweave::Vec3;
using flightweave::length;

namespace {

// --- Selection: one agent flying +Y at cruise speed toward a track along X at y = 0 -----------

constexpr double vessel_radius = 8.0;
constexpr double vessel_speed = 10.0;

// The agent `before` metres short of the track; the vessel `lead` seconds from the point
// where the agent's line crosses it.
selection_test::Scene approach(double before, double lead) {
    using namespace selection_test;
    Scene s;
    s.add_agent(1, Vec3{0, -before, 0}, Vec3{0, 13.3, 0}, Vec3{0, 600, 0});
    s.add_contact(9, ContactKind::Traffic, Vec3{-vessel_speed * lead, 0, 0},
                  Vec3{vessel_speed, 0, 0}, vessel_radius);
    return s;
}

// One coordination tick of the scene, the agent following what it chose.
flightweave::detail::Decision advance(selection_test::Scene& s, bool cull) {
    using namespace selection_test;
    s.resolve(true);
    const Decision d = select(s.world, 0, s.preference_of(0), s.memory[0], s.scratch, cull);
    s.commit(0, d);
    const PathState next = state_at(s.contingency[0], s.dt);
    s.agent_inputs[0].position = next.position;
    s.agent_inputs[0].velocity = next.velocity;
    s.contact_inputs[0].position = s.contact_inputs[0].position + s.contact_inputs[0].velocity * s.dt;
    ++s.tick;
    return d;
}

struct Approach {
    double lowest_speed = flightweave::infinity;
    double closest = flightweave::infinity;  // m, surface gap at the ticks
    std::uint32_t without_clean_stop = 0;    // ticks on which the choice was tier 1
    std::uint32_t braked = 0;                // ticks on which `brake` or `keep` was chosen
    std::uint8_t worst = 0;
    bool neutral = true;
};

Approach fly_approach(double lead) {
    using namespace selection_test;
    Scene on = approach(160.0, lead);
    Scene off = on;
    Approach result;
    for (int t = 0; t < 500; ++t) {
        const Decision a = advance(on, true);
        const Decision b = advance(off, false);
        result.neutral = result.neutral && a.chosen.index == b.chosen.index &&
                         a.chosen.acceleration == b.chosen.acceleration &&
                         a.evaluation.tier == b.evaluation.tier &&
                         a.evaluation.cost == b.evaluation.cost &&
                         a.evaluation.limiter == b.evaluation.limiter &&
                         on.memory[0] == off.memory[0];
        result.worst = std::max(result.worst, a.evaluation.tier);
        if (a.evaluation.tier == tier::no_clean_stop) {
            ++result.without_clean_stop;
        }
        if (a.chosen.index == candidate::brake || a.chosen.index == candidate::keep) {
            ++result.braked;
        }
        result.lowest_speed = std::min(result.lowest_speed, length(on.agent_inputs[0].velocity));
        result.closest = std::min(result.closest,
                                  length(on.agent_inputs[0].position -
                                         on.contact_inputs[0].position) -
                                          3.3 - vessel_radius);
    }
    return result;
}

}  // namespace

TEST_CASE("crossing: a stop at the edge of the track does not outrank flying on clear of it",
          "[crossing][selection]") {
    using namespace selection_test;
    // 65 m short of the track at 13.3 m/s: braking now ends 13.0 m short of the track's
    // centre line, 1.67 m clear of the vessel's swept path; the brake-out of flying on for
    // one more tick ends inside the required gap of 1.25 m. The vessel is 8.5 s from the
    // crossing point: it sweeps past the place where the agent would stand inside the dwell
    // time, and the agent, flying on, is across 3.6 s before it.
    Scene s = approach(65.0, 8.5);
    s.resolve(true);
    const Preference preference = s.preference_of(0);
    const Decision d = select(s.world, 0, preference, s.memory[0], s.scratch);
    // Flying on has no clean stop and keeps a wide gap ...
    CHECK(d.preferred.tier == tier::no_clean_stop);
    CHECK(d.preferred.failed == Check::CleanStop);
    CHECK(d.preferred.limiter == (BodyRef{Entity::Contact, 0}));
    // ... and it is what is chosen.
    CHECK(d.chosen.index == candidate::preferred);
    CHECK(d.evaluation.tier == tier::no_clean_stop);

    // Judged at the bare required gap, braking now is a clean stop: it ends inside the
    // comfort gap of the track but outside the required one. That is the stop that used to
    // win.
    Scene plain = approach(65.0, 8.5);
    plain.resolve(true);
    std::uint32_t evictions = 0;
    const std::uint32_t count = collect_bodies(plain.world, 0, preference, plain.memory[0],
                                               plain.scratch, evictions);
    REQUIRE(count == 1);
    std::array<Candidate, max_candidates> candidates;
    generate_candidates(plain.world, 0, preference, Vec3{}, {}, candidates);
    const Candidate& brake = candidates[candidate::brake];
    REQUIRE(brake.valid);
    PlanStart start;
    start.position = plain.agents[0].position;
    start.velocity = plain.agents[0].velocity;
    start.dt = plain.dt;
    start.radius = plain.agents[0].radius;
    const Path stop = contingency_path(start, brake.acceleration, brake.hold_time,
                                       brake.rest_velocity, plain.agents[0].planning.contingency_brake);
    const Path meant = intent_path(start, brake.acceleration, brake.intent_velocity,
                                   plain.agents[0].planning.acceleration);
    std::uint32_t checks = 0;
    const std::span<ActiveBody> bodies(plain.scratch.data(), count);
    CHECK(bodies[0].stop_gap == bodies[0].required_gap);
    Evaluation e = evaluate(plain.world, 0, brake, stop, meant, bodies, checks);
    CHECK(e.tier == tier::clear);
    const double rest = state_at(stop, stop.rest_time).position.y;
    CHECK(-rest - 3.3 - vessel_radius > bodies[0].required_gap);
    CHECK(-rest - 3.3 - vessel_radius < bodies[0].comfort_gap);
    // Asked to keep the comfort gap, as it is once flying on is seen to keep it, it is not.
    bodies[0].stop_gap = bodies[0].comfort_gap;
    e = evaluate(plain.world, 0, brake, stop, meant, bodies, checks);
    CHECK(e.tier == tier::no_clean_stop);
}

TEST_CASE("crossing: a stop is still preferred where it is not the closer call",
          "[crossing][selection]") {
    using namespace selection_test;
    // The same approach, with the vessel timed so that flying on would pass close ahead of
    // it or not at all.
    SECTION("flying on would lose the required gap: the agent gives way and keeps it") {
        for (const double lead : {11.0, 11.5, 12.0, 12.5, 13.0}) {
            const Approach a = fly_approach(lead);
            INFO("vessel " << lead << " s from the crossing point, the agent 12 s from it");
            CHECK(a.neutral);
            CHECK(a.worst <= tier::correct_later);
            CHECK(a.closest >= 1.25 - 0.02);
        }
    }
    SECTION("the vessel is far away: nothing happens at all") {
        const Approach a = fly_approach(60.0);
        CHECK(a.neutral);
        CHECK(a.worst == tier::clear);
        CHECK(a.lowest_speed >= 13.3 - 1e-9);
    }
}

TEST_CASE("crossing: the approach to a late vessel's track, tick by tick",
          "[crossing][selection]") {
    using namespace selection_test;
    // The agent starts 160 m short of the track (12 s at 13.3 m/s). A vessel `lead` seconds
    // from the crossing point at that moment arrives lead - 12 s after the agent.
    for (const double late : {2.5, 3.2, 4.0, 5.0, 6.0, 8.0}) {
        const Approach a = fly_approach(12.0 + late);
        INFO("vessel " << late << " s behind the agent at the crossing point: lowest speed "
                       << a.lowest_speed << " m/s, closest " << a.closest << " m, "
                       << a.without_clean_stop << " ticks without a clean stop");
        // Culling changes nothing, with the raised gaps as without.
        CHECK(a.neutral);
        // It flies on: it never brakes for the track, and never comes near the vessel.
        CHECK(a.braked == 0);
        CHECK(a.lowest_speed >= 13.0);
        CHECK(a.closest >= 1.25 + 2.0);
        CHECK(a.worst <= tier::no_clean_stop);
        // The price, stated: for the time its brake-out would have ended on the track it
        // has no clean stop. Under three seconds, and only while the vessel would get there
        // inside the dwell time.
        CHECK(a.without_clean_stop <= 60);
        if (late <= 6.0) {
            CHECK(a.without_clean_stop >= 10);
        }
    }
}

// --- Realised --------------------------------------------------------------------------------

namespace {

// One drone from 300 m short of a track to 300 m beyond it, and a vessel of radius 8 m along
// the track at 10 m/s that reaches the crossing point `after` seconds after the drone would.
mini::World single_crossing(double after) {
    mini::World w;
    w.agents.push_back(mini::drone(1, Vec3{0, -300, 0}, Vec3{0, 300, 0}));
    // The drone alone is at the track 26.25 s after the start (measured: 1.8 m/s^2 to
    // 13.3 m/s, then cruise).
    const double arrival = 26.25 + after;
    flightweave::Contact vessel;
    vessel.id = 9;
    vessel.kind = ContactKind::Traffic;
    vessel.position = Vec3{-vessel_speed * arrival, 0, 0};
    vessel.velocity = Vec3{vessel_speed, 0, 0};
    vessel.proxy.radius = vessel_radius;
    w.contacts.push_back(vessel);
    w.start();
    w.run_until(70.0);
    return w;
}

double lowest_speed(const mini::World& w, double from, double to) {
    double lowest = flightweave::infinity;
    for (std::size_t f = 0; f < w.frames.size(); ++f) {
        const double t = static_cast<double>(f) / mini::World::physics_hz;
        if (t >= from && t <= to) {
            lowest = std::min(lowest, length(w.frames[f][0].velocity));
        }
    }
    return lowest;
}

}  // namespace

TEST_CASE("crossing flight: one drone and a vessel that crosses late", "[crossing][flight]") {
    for (const double after : {2.5, 3.2, 4.0, 5.0, 6.0}) {
        const mini::World w = single_crossing(after);
        const mini::Gap gap = w.gap_to_contact(0, 0);
        INFO("vessel " << after << " s after the drone: swept gap " << gap.gap << " m at "
                       << gap.time << " s, lowest speed 10..40 s "
                       << lowest_speed(w, 10.0, 40.0) << " m/s");
        REQUIRE(w.rejected == 0);
        CHECK(gap.gap >= 1.0);
        // Across well ahead of the vessel, at cruise speed: no stand at the edge of the track.
        CHECK(gap.gap >= 1.25 + 2.0);
        CHECK(lowest_speed(w, 10.0, 40.0) >= 13.0);
        CHECK(w.settled(0, Vec3{0, 300, 0}));
        CHECK(w.count_status(Status::Valid) == w.orders.size());
    }
}

TEST_CASE("crossing flight: a vessel on a collision course is still given way to",
          "[crossing][flight]") {
    for (const double after : {-1.0, -0.3, 0.0, 0.4, 1.0}) {
        const mini::World w = single_crossing(after);
        const mini::Gap gap = w.gap_to_contact(0, 0);
        INFO("vessel " << after << " s after the drone: swept gap " << gap.gap << " m at "
                       << gap.time << " s");
        REQUIRE(w.rejected == 0);
        CHECK(gap.gap >= 1.0);
        CHECK(w.settled(0, Vec3{0, 300, 0}));
        CHECK(w.count_status(Status::UnavoidableConflict) == 0);
    }
}

TEST_CASE("crossing flight: every timing of the vessel keeps the gap", "[crossing][flight]") {
    // From the vessel well ahead of the drone to the vessel far behind it, in steps of a
    // quarter of a second: the realised swept gap, and whether the drone had to stand.
    double closest = flightweave::infinity;
    for (int step = -16; step <= 40; ++step) {
        const double after = 0.25 * static_cast<double>(step);
        const mini::World w = single_crossing(after);
        const mini::Gap gap = w.gap_to_contact(0, 0);
        const double lowest = lowest_speed(w, 10.0, 40.0);
        INFO("vessel " << after << " s after the drone: swept gap " << gap.gap << " m at "
                       << gap.time << " s, lowest speed 10..40 s " << lowest << " m/s");
        REQUIRE(w.rejected == 0);
        CHECK(gap.gap >= 1.0);
        CHECK(w.settled(0, Vec3{0, 300, 0}));
        CHECK(w.count_status(Status::UnavoidableConflict) == 0);
        closest = std::min(closest, gap.gap);
        // Whenever the drone is slowed at all, the vessel was close enough to matter: flown
        // without regard to it, it would have come inside the comfort gap. (A drone standing
        // while the vessel passes far ahead of where it would have been is the defect.)
        if (lowest < 13.0) {
            CHECK(after >= -2.5);
            CHECK(after <= 2.25);
        }
    }
    CHECK(closest >= 1.0);
}

TEST_CASE("crossing flight: the school and an intruder that is late", "[crossing][flight][a01]") {
    using namespace flight_test;
    // With the A01 intruder delayed by 2.5 s to 6 s agent 106 used to brake, from +4 s on to
    // a stand 1.25 m from the intruder's swept track, and arrive 4 s to 8.4 s after the rest.
    for (const double shift : {2.5, 4.0, 6.0}) {
        const Flight flight = fly(fwhost::with_crossing(school(), true, shift));
        INFO("intruder " << shift << " s late");
        INFO(failures_of(flight.summary));
        REQUIRE(flight.summary.passed());
        CHECK(flight.summary.arrived == 30);
        CHECK(flight.summary.min_gap_intruder.gap >= 1.0);
        CHECK(count_status(flight, Status::Valid) == 30 * flight.recording.coordination.size());
        const std::size_t i = index_of(flight, 106);
        const fwhost::AgentOutcome& agent = flight.summary.agents[i];
        // No stop on the way. From the obstacle to the track 106 keeps its speed: it used to
        // be down to 3.05 m/s (+2.5 s) and 1.86 m/s (+4 s, +6 s) by 36 s, and at 0.07 m/s
        // at 37 s. Without the intruder its lowest speed in this window is 12.5 m/s.
        double lowest = flightweave::infinity;
        for (const fwhost::Frame& frame : flight.recording.frames) {
            if (frame.time >= 25.0 && frame.time <= 36.0) {
                lowest = std::min(lowest, length(frame.agents[i].velocity));
            }
        }
        INFO("agent 106: lowest speed 25..36 s " << lowest << " m/s, arrives "
                                                 << agent.arrival_time << " s");
        CHECK(lowest >= 12.0);
        // It arrives with the others (it used to arrive at 58.9 s, 61.5 s and 63.3 s).
        CHECK(agent.arrival_time <= 55.0);
        CHECK(flight.summary.arrival_time <= 55.0);
        // And it does not pass the intruder at the bare minimum.
        if (agent.min_gap_kind == fwhost::BodyKind::Intruder) {
            CHECK(agent.min_gap >= 1.25 + 2.0);
        }
    }
}

// Not a test: prints the figures quoted in docs/design.md. Run with "[.figures]".
TEST_CASE("crossing figures", "[.figures]") {
    std::printf("vessel after drone | swept gap | at | lowest speed 10..40 s | arrives\n");
    for (int step = -16; step <= 40; ++step) {
        const double after = 0.25 * static_cast<double>(step);
        const mini::World w = single_crossing(after);
        const mini::Gap gap = w.gap_to_contact(0, 0);
        std::printf("%+6.2f s | %7.3f m | %6.2f s | %6.2f m/s | %s\n", after, gap.gap, gap.time,
                    lowest_speed(w, 10.0, 40.0), w.settled(0, Vec3{0, 300, 0}) ? "yes" : "NO");
    }
    for (const double late : {2.5, 3.2, 4.0, 5.0, 6.0, 8.0}) {
        const Approach a = fly_approach(12.0 + late);
        std::printf("selection, vessel %.1f s behind: lowest speed %.2f m/s, closest %.2f m, "
                    "%u ticks without a clean stop, braked %u\n",
                    late, a.lowest_speed, a.closest, a.without_clean_stop, a.braked);
    }
}
