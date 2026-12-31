// The flights of docking_trials.h: unequal engines, thrust lag, bodies that cross, escorts,
// bystanders, crews, and the wide crowd. What each must show is written beside it, in
// host/src/docking_trials.cpp and docs/design-b.md, section 12.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

#include "flightweave_host/docking_trials.h"

using namespace fwhost;
using Catch::Approx;

namespace {

// Every case whose name begins with this, each judged for itself: one that fails hides no other.
void fly_trials(const std::string& family) {
    int flown = 0;
    for (const DockingCase& c : docking_trials()) {
        if (c.name.compare(0, family.size(), family) != 0) continue;
        ++flown;
        const CaseReport report = c.run();
        std::string failed;
        for (const Failure& f : report.failures) failed += "  [" + f.check + "] " + f.detail + "\n";
        INFO(c.name << ", must show: " << c.must << "\n" << report.text << failed);
        CHECK(report.passed());
    }
    CHECK(flown > 0);
}

}  // namespace

TEST_CASE("docking trials: unequal engines, a ball at rest", "[docking][trial]") {
    fly_trials("unequal: ball, still");
}
TEST_CASE("docking trials: unequal engines, a ball at 0.10 rad/s", "[docking][trial][slow]") {
    fly_trials("unequal: ball, 0.10");
}
TEST_CASE("docking trials: unequal engines, a ball at 0.15 rad/s", "[docking][trial][slow]") {
    fly_trials("unequal: ball, 0.15");
}
TEST_CASE("docking trials: unequal engines, a cassette that turns about its axis",
          "[docking][trial][slow]") {
    fly_trials("unequal: cassette, 0.02");
}
TEST_CASE("docking trials: unequal engines, a cassette that turns across",
          "[docking][trial][slow]") {
    fly_trials("unequal: cassette, 0.05");
}
TEST_CASE("docking trials: unequal engines, a cassette that turns about x",
          "[docking][trial][slow]") {
    fly_trials("unequal: cassette, 0.08");
}

TEST_CASE("docking trials: thrust that answers late, cut off at every tick", "[docking][trial][slow]") {
    fly_trials("lag: ball");
    fly_trials("lag: cassette");
}
TEST_CASE("docking trials: thrust that answers late, another one flies past",
          "[docking][trial][slow]") {
    fly_trials("lag: one goes in");
}
TEST_CASE("docking trials: two flights of a crowd with thrust lag", "[docking][trial]") {
    fly_trials("lag: crowd");
}

TEST_CASE("docking trials: a body crosses, the drone is left alone", "[docking][trial][slow]") {
    fly_trials("crossing: left alone");
}
TEST_CASE("docking trials: a body crosses, the drone is called back", "[docking][trial][slow]") {
    fly_trials("crossing: called back, ");
}
TEST_CASE("docking trials: a body crosses, the drone is called back and sent again",
          "[docking][trial][slow]") {
    fly_trials("crossing: called back and sent again");
}

TEST_CASE("docking trials: an escort beside a vessel at rest, or nearly", "[docking][trial][slow]") {
    fly_trials("escort: w = 0.00");
    fly_trials("escort: w = 0.02");
}
TEST_CASE("docking trials: an escort beside a vessel that turns", "[docking][trial][slow]") {
    fly_trials("escort: w = 0.05");
    fly_trials("escort: w = 0.10");
}
TEST_CASE("docking trials: several escorts, and weak ones", "[docking][trial]") {
    fly_trials("escort: 1 ");
    fly_trials("escort: 2 ");
    fly_trials("escort: 3 ");
    fly_trials("escort: 4 ");
}

TEST_CASE("docking trials: a bystander without a goal", "[docking][trial][slow]") {
    fly_trials("bystander: ");
}
TEST_CASE("docking trials: a crew leaves past a bystander", "[docking][trial][slow]") {
    fly_trials("crew: ");
}

TEST_CASE("docking trials: every trial belongs to one of the tests", "[docking][trial]") {
    const std::set<std::string> families = {"unequal", "lag", "crossing", "escort", "bystander",
                                            "crew"};
    std::set<std::string> seen;
    std::set<std::string> names;
    for (const DockingCase& c : docking_trials()) {
        INFO(c.name);
        seen.insert(c.name.substr(0, c.name.find(':')));
        CHECK(names.insert(c.name).second);  // no name twice
    }
    CHECK(seen == families);
}

// --- The wide crowd ------------------------------------------------------------------------------

TEST_CASE("docking trials: a wide crowd", "[docking][trial][slow]") {
    // More of them: flightweave_school --crowd-docking <first seed> <count>.
    CrowdTally tally;
    std::string bad;
    for (std::uint64_t seed = 0; seed < 100; ++seed) {
        const CrowdFlight flight = fly_wide_crowd(seed);
        if (flight.bad()) bad += flight.line() + "\n";
        tally.add(flight);
    }
    INFO(bad << tally.summary());
    CHECK(tally.broken == 0);    // no rule of the checker, in any flight
    CHECK(tally.stranded == 0);  // whoever is sent docks, or is told that it cannot
    CHECK(tally.took.size() > 100);
}

TEST_CASE("docking trials: flights of the wide crowd that went badly once", "[docking][trial]") {
    // Of seeds 0 to 2999 those in which two bodies came nearest, or a drone was where it had no
    // business to be: 532 and 1509 with a body that crosses, 886 and 2702 after a change of socket,
    // the others with a second drone on its way past. The later ones went badly while the repairs
    // of the corridor were put together: 139 came in too fast after it had turned round, 602 let a
    // body come within 0.19 m because it slowed down in front of it, 1335 and 204922 left faster
    // than they can fly, 3220 and 101329 were called ready a little too early, 101049 turned round
    // for a body that crosses and met it because of that; 5799, 101532 and 102776 came too near to
    // somebody; in 310669 a drone that waited beside a corridor stood in front of a slow body,
    // because every new plan was asked for the room a late pilot needs; 402900 was called
    // back, stayed for a body that crossed, and took its time to stop; and in 200045, 321441,
    // 402551 and 502261 lost orders had looked like missing thrust, and somebody braked with a
    // quarter of what it had: two escorts touched, a drone flew past its station by 15 m.
    for (const int seed : {235, 532, 886, 979, 1509, 2337, 2652, 2702, 139, 602, 1335, 3220, 5799,
                           101049, 101329, 101532, 102776, 204922, 310669,
                           402900, 200045, 321441, 402551, 502261}) {
        const CrowdFlight flight = fly_wide_crowd(static_cast<std::uint64_t>(seed));
        INFO(flight.line());
        CHECK(flight.clean());
    }
}

TEST_CASE("docking trials: half the thrust, and the host does not know", "[docking][trial]") {
    // The pilots give half of what Ability says. What the library believes of it then is right, and
    // braking gently because of it still is not: 47 of the seeds 0 to 599 broke a rule that way, 12
    // when everybody brakes as hard as it can before it runs into somebody. These are some of the 35.
    // (Nothing is promised for a wrong Ability; how long a hold is ready is not asked here.)
    for (const int seed : {4, 194, 326, 364}) {
        DockingScene scene = scene_wide_crowd(static_cast<std::uint64_t>(seed));
        scene.pilot.thrust_gain = 0.5;
        const DockingResult flown = fly_docking(scene);
        INFO("seed " << seed);
        CHECK(flown.check.min_agent_gap >= 1.0);
        CHECK(flown.check.min_vessel_gap >= 1.0);
        CHECK(flown.check.min_hull_gap > 0);
    }
}

TEST_CASE("docking trials: a flight of the wide crowd is the same again", "[docking][trial]") {
    for (std::uint64_t seed = 3; seed <= 11; seed += 8) {
        const CrowdFlight one = fly_wide_crowd(seed);
        const CrowdFlight two = fly_wide_crowd(seed);
        INFO(one.line());
        CHECK(one.what == two.what);
        CHECK(one.result.order_hash == two.result.order_hash);
        CHECK(one.result.state_hash == two.result.state_hash);
        CHECK(one.took == two.took);
    }
}

TEST_CASE("docking trials: the wide crowd is wide", "[docking][trial]") {
    // Of the first 300, how many have what: none of it may be missing by an oversight.
    int unequal = 0;
    int boxed = 0;
    int lags = 0;
    int late = 0;
    int noisy = 0;
    int loses = 0;
    int bodies = 0;
    int boxes = 0;
    int escorted = 0;
    int bystanders = 0;
    int drifting = 0;
    std::size_t most = 0;
    for (std::uint64_t seed = 0; seed < 300; ++seed) {
        const DockingScene s = scene_wide_crowd(seed);
        INFO(s.name << ": " << s.what);
        bool any_unequal = false;
        bool any_boxed = false;
        bool any_slot = false;
        bool any_idle = false;
        std::size_t crew = 0;
        for (const DroneSpec& d : s.drones) {
            const flightweave::Ability& a = d.agent.ability;
            any_unequal = any_unequal || a.max_braking != a.max_acceleration;
            any_boxed = any_boxed || a.has_axis_limits;
            any_slot = any_slot || (d.agent.group >= 70 && d.agent.group < 80);
            any_idle = any_idle || (d.agent.id >= 50 && !d.agent.has_slot);
            crew += d.agent.id < 50;
            // It starts outside everything, and says of itself what its pilot does.
            for (const VesselSpec& v : s.vessels) {
                CHECK(length(d.agent.position - v.start.position) >= v.radius + 3.3 + 1);
            }
            CHECK(a.response_time == s.pilot.thrust_lag);
        }
        unequal += any_unequal;
        boxed += any_boxed;
        escorted += any_slot;
        bystanders += any_idle;
        lags += s.pilot.thrust_lag > 0;
        late += s.latency > 0;
        noisy += s.noise.position > 0;
        loses += static_cast<bool>(s.loses);
        drifting += length(s.vessels[0].start.velocity) > 0;
        most = std::max(most, crew);
        for (const VesselSpec& v : s.vessels) {
            bodies += v.id >= 200;
            boxes += v.hull.half.x > 0;
        }
    }
    CHECK(unequal > 100);
    CHECK(boxed > 30);
    CHECK(lags > 100);
    CHECK(late > 100);
    CHECK(noisy > 60);
    CHECK(loses > 40);
    CHECK(bodies > 60);
    CHECK(boxes > 60);
    CHECK(escorted > 60);
    CHECK(bystanders > 50);
    CHECK(drifting > 100);
    CHECK(most == 6);
}

TEST_CASE("docking trials: the tally counts what it is given", "[docking][trial]") {
    CrowdTally tally;
    CHECK(tally.time_to_dock(0.5) == -1);
    for (int k = 1; k <= 20; ++k) {
        CrowdFlight f;
        f.took.push_back(k);
        f.sent = 1;
        f.result.check.min_agent_gap = 1.0 + k;
        if (k == 7) f.result.check.count[static_cast<std::size_t>(DockingRule::Funnel)] = 3;
        if (k == 9) {
            f.never_docked = 2;
            f.stranded = "1: staging, none, 2: staging, none";
        }
        CHECK(f.bad() == (k == 7 || k == 9));
        CHECK(f.clean() == (k != 7));
        tally.add(f);
    }
    CHECK(tally.flights == 20);
    CHECK(tally.broken == 1);
    CHECK(tally.stranded == 2);
    CHECK(tally.with_stranded == 1);
    CHECK(tally.violations[static_cast<std::size_t>(DockingRule::Funnel)] == 3);
    CHECK(tally.least_agent_gap == Approx(2.0));
    CHECK(tally.time_to_dock(0.5) == Approx(10.0));
    CHECK(tally.time_to_dock(0.95) == Approx(19.0));
    CHECK(tally.time_to_dock(1.0) == Approx(20.0));
}
