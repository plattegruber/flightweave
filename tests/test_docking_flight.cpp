// The docking host (host/docking.h) and the parts of the pilot that release B adds: attitude,
// Approach orders, latches. Flown by hand and with the stand-in, so none of it needs step(); the
// scenes of docs/design-b.md at the end are flown with it.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <set>
#include <string>
#include <vector>

#include "flightweave_host/docking.h"
#include "flightweave_host/docking_scenes.h"
#include "flightweave_host/pilot.h"

using namespace fwhost;
using Catch::Approx;
using flightweave::Guidance;
using flightweave::OrderKind;
using flightweave::Phase;
using flightweave::Quat;
using flightweave::Reference;
using flightweave::Vec3;
using flightweave::cross;
using flightweave::length;
using flightweave::rotate;

namespace {

constexpr double h = 1.0 / 60.0;

struct Dice {
    std::uint64_t state;
    double next() {  // [0, 1)
        state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return static_cast<double>((z ^ (z >> 31)) >> 11) * 0x1.0p-53;
    }
    double in(double a, double b) { return a + (b - a) * next(); }
    Vec3 box(double s) {
        const double x = in(-s, s);
        const double y = in(-s, s);
        return {x, y, in(-s, s)};
    }
};

flightweave::Ability drone_ability() { return docking_drone(1, {}).agent.ability; }

Guidance approach_order(Dice& dice) {
    Guidance g;
    g.id = 1;
    g.kind = OrderKind::Approach;
    g.issued_tick = 100;
    g.valid_until_tick = 102 + static_cast<flightweave::Tick>(dice.next() * 3);
    g.position = dice.box(20);
    g.velocity = dice.box(2);
    g.acceleration = dice.box(1);
    g.commit_time = 0.05;
    g.coast_acceleration = dice.box(0.3);
    g.retreat_acceleration = dice.box(0.8);
    g.retreat_time = dice.in(0, 4);
    g.rest_velocity = dice.box(3);
    g.fallback_brake = 1.5;
    g.acceleration_cap = 1.8;
    g.has_orientation = true;
    g.orientation = rotation(dice.box(1.5));
    g.angular_velocity = dice.box(0.2);
    g.target_position = dice.box(20);
    g.target_velocity = dice.box(3);
    g.target_acceleration = dice.box(0.2);
    g.position_tolerance = 0.05;
    g.velocity_tolerance = 0.05;
    return g;
}

double apart(const Quat& a, const Quat& b) { return length(rotation_between(a, b)); }

ReferencePilotOptions turning() {
    ReferencePilotOptions o;
    o.turns = true;
    return o;
}

}  // namespace

// --- Rotations ---------------------------------------------------------------------------------

TEST_CASE("docking host: rotation vectors there and back", "[docking][host]") {
    Dice dice{1};
    for (int i = 0; i < 200; ++i) {
        Vec3 v = dice.box(1.7);
        if (length(v) > 3.1) continue;
        const Quat from = rotation(dice.box(1.5));
        const Quat to = turned_by(from, v);
        CHECK(length(rotation_between(from, to) - v) < 1e-9);
        // The core's rotation without trigonometry is the same one.
        CHECK(apart(flightweave::turned(from, v, 1.0), to) < 1e-9);
    }
    CHECK(length(rotation_between({}, {})) == 0.0);
    const Vec3 tiny{1e-9, -2e-9, 0};
    CHECK(length(rotation_between({}, rotation(tiny)) - tiny) < 1e-15);
}

// --- The model of the timeline -------------------------------------------------------------------

TEST_CASE("docking host: the model of an Approach order agrees with reference()", "[docking][host]") {
    Dice dice{2};
    for (int i = 0; i < 100; ++i) {
        const Guidance g = approach_order(dice);
        for (int k = 0; k <= 400; ++k) {
            const double t = 0.02 * k + 0.0007;
            const Reference a = flightweave::reference(g, 0.05, t);
            const Reference b = reference_model(g, 0.05, t);
            REQUIRE(length(a.position - b.position) < 1e-9);
            REQUIRE(length(a.velocity - b.velocity) < 1e-9);
            REQUIRE(length(a.acceleration - b.acceleration) < 1e-9);
            REQUIRE(apart(a.orientation, b.orientation) < 1e-9);
            REQUIRE(a.angular_velocity == b.angular_velocity);
            REQUIRE(a.expired == b.expired);
            REQUIRE(a.at_rest == b.at_rest);
            REQUIRE(b.thrust);
            REQUIRE(b.has_position);
            REQUIRE(b.has_orientation);

            flightweave::SocketTrack track;
            track.position = g.target_position + g.target_velocity * t + dice.box(0.1);
            track.velocity = g.target_velocity + g.target_acceleration * t + dice.box(0.1);
            const Reference c = flightweave::reference_tracking(g, 0.05, t, track);
            const Reference d = follow_socket(b, g, t, track);
            REQUIRE(length(c.position - d.position) < 1e-9);
            REQUIRE(length(c.velocity - d.velocity) < 1e-9);
        }
    }
}

TEST_CASE("docking host: an attitude is modelled on every kind of order", "[docking][host]") {
    Dice dice{3};
    for (const OrderKind kind : {OrderKind::Coast, OrderKind::Velocity, OrderKind::Hold,
                                 OrderKind::Stop, OrderKind::None}) {
        Guidance g = approach_order(dice);
        g.kind = kind;
        for (const double t : {0.0, 0.03, 0.2, 5.0}) {
            const Reference a = flightweave::reference(g, 0.05, t);
            const Reference b = reference_model(g, 0.05, t);
            CHECK(a.has_orientation == b.has_orientation);
            CHECK(apart(a.orientation, b.orientation) < 1e-9);
            CHECK(a.angular_velocity == b.angular_velocity);
        }
    }
}

// --- The attitude loop -------------------------------------------------------------------------------

TEST_CASE("docking host: a body turns to its attitude within its limits", "[docking][host]") {
    Dice dice{4};
    const flightweave::Ability ability = drone_ability();
    for (int i = 0; i < 40; ++i) {
        Guidance g;
        g.id = 1;
        g.kind = OrderKind::Stop;
        g.issued_tick = g.valid_until_tick = 1;
        g.fallback_brake = 1.5;
        g.acceleration_cap = 1.8;
        g.has_orientation = true;
        g.orientation = rotation(dice.box(1.7));
        g.angular_velocity = dice.box(0.1);
        ReferencePilot pilot(flightweave::reference, turning());
        BodyState b;
        b.orientation = rotation(dice.box(1.7));
        b.angular_velocity = dice.box(0.15);
        double settled = -1;
        for (int k = 0; k < 60 * 60; ++k) {
            PilotInput in;
            in.order = &g;
            in.coordination_dt = 0.05;
            in.seconds = k * h;
            in.dt = h;
            in.ability = ability;
            const BodyState before = b;
            pilot.advance(in, b);
            REQUIRE(length(b.angular_velocity) <= ability.turn_rate + 1e-12);
            REQUIRE(length(b.angular_velocity - before.angular_velocity) <=
                    ability.turn_acceleration * h + 1e-12);
            REQUIRE(length(rotation_between(before.orientation, b.orientation) -
                           (before.angular_velocity + b.angular_velocity) * (h / 2)) < 1e-12);
            const Quat wanted = turned_by(g.orientation, g.angular_velocity * ((k + 1) * h));
            const bool there = apart(b.orientation, wanted) < 1e-3;
            if (!there) settled = -1;
            if (there && settled < 0) settled = (k + 1) * h;
        }
        INFO("case " << i);
        CHECK(settled > 0);
        CHECK(settled < 40);  // half a turn at 0.3 rad/s is 10.5 s, against its own turning more
    }
}

TEST_CASE("docking host: an attitude is only integrated where it is asked for", "[docking][host]") {
    Dice dice{5};
    const Guidance g = approach_order(dice);
    BodyState b;
    b.orientation = rotation({0.1, 0.2, 0.3});
    b.angular_velocity = {0.1, 0, 0};
    const BodyState start = b;
    PilotInput in;
    in.order = &g;
    in.coordination_dt = 0.05;
    in.dt = h;
    in.ability = drone_ability();
    ReferencePilot plain;
    plain.advance(in, b);
    CHECK(b.orientation == start.orientation);
    CHECK(b.angular_velocity == start.angular_velocity);

    // One that turns, under an order that says nothing of it, comes to rest; under none it goes on.
    ReferencePilot turns(flightweave::reference, turning());
    Guidance stop;
    stop.id = 1;
    stop.kind = OrderKind::Stop;
    stop.fallback_brake = 1.5;
    in.order = nullptr;
    turns.advance(in, b);
    CHECK(length(b.angular_velocity - start.angular_velocity) < 1e-15);
    CHECK(apart(start.orientation, b.orientation) == Approx(0.1 * h));
    in.order = &stop;
    for (int k = 0; k < 60; ++k) {
        in.seconds = k * h;
        turns.advance(in, b);
    }
    CHECK(length(b.angular_velocity) < 1e-12);
}

// --- Approach orders ----------------------------------------------------------------------------------

TEST_CASE("docking host: the pilot flies all stages of an Approach order", "[docking][host]") {
    Dice dice{6};
    for (int i = 0; i < 30; ++i) {
        Guidance g = approach_order(dice);
        ReferencePilot pilot(flightweave::reference, turning());
        BodyState b;
        b.position = g.position;
        b.velocity = g.velocity;
        b.orientation = g.orientation;
        b.angular_velocity = g.angular_velocity;
        double worst = 0;
        for (int k = 0; k < 60 * 8; ++k) {
            PilotInput in;
            in.order = &g;
            in.coordination_dt = 0.05;
            in.seconds = k * h;
            in.dt = h;
            in.ability = drone_ability();
            const Vec3 before = b.velocity;
            pilot.advance(in, b);
            REQUIRE(length(b.velocity - before) <= g.acceleration_cap * h + 1e-12);
            const Reference r = flightweave::reference(g, 0.05, (k + 1) * h);
            worst = std::max(worst, length(b.position - r.position));
            REQUIRE(apart(b.orientation, r.orientation) < 1e-9);
        }
        INFO("case " << i);
        CHECK(worst < 0.03);  // m, of the body origin, whatever the control point is
    }
}

TEST_CASE("docking host: a pilot that is late with the way out coasts until then", "[docking][host]") {
    Dice dice{7};
    Guidance g = approach_order(dice);
    g.valid_until_tick = g.issued_tick + 2;  // expires at 0.1 s
    g.coast_acceleration = {0.1, 0, 0};
    g.retreat_acceleration = {0, 1.2, 0};
    g.retreat_time = 3;
    ReferencePilotOptions late = turning();
    late.retreat_delay = 0.3;
    ReferencePilot pilot(flightweave::reference, late);
    BodyState b;
    b.position = g.position;
    b.velocity = g.velocity;
    for (int k = 0; k < 60; ++k) {
        PilotInput in;
        in.order = &g;
        in.coordination_dt = 0.05;
        in.seconds = k * h;
        in.dt = h;
        in.ability = drone_ability();
        const Vec3 before = b.velocity;
        pilot.advance(in, b);
        const Vec3 a = (b.velocity - before) * 60.0;
        INFO("step " << k);
        if (k >= 6 && k < 23) CHECK(length(a - g.coast_acceleration) < 0.05);
        if (k >= 24) CHECK(length(a - g.retreat_acceleration) < 1e-9);
    }
}

TEST_CASE("docking host: the pilot follows a socket that is not where it was expected",
          "[docking][host]") {
    Dice dice{8};
    Guidance g = approach_order(dice);
    g.valid_until_tick = g.issued_tick + 40;
    g.acceleration = g.coast_acceleration = {};
    const Vec3 off{0.03, -0.02, 0.01};
    ReferencePilot pilot(flightweave::reference, turning());
    BodyState b;
    b.position = g.position;
    b.velocity = g.velocity;
    double t = 0;
    for (int k = 0; k < 115; ++k, t += h) {
        flightweave::SocketTrack track;
        track.position =
            g.target_position + g.target_velocity * t + g.target_acceleration * (t * t / 2) + off;
        track.velocity = g.target_velocity + g.target_acceleration * t;
        PilotInput in;
        in.order = &g;
        in.coordination_dt = 0.05;
        in.seconds = t;
        in.dt = h;
        in.ability = drone_ability();
        in.socket = &track;
        pilot.advance(in, b);
    }
    // Two seconds at 2 rad/s, critically damped: most of the way there.
    CHECK(length(b.position - (g.position + g.velocity * t) - off) < 0.2 * length(off));
}

// --- Vessels, latches ----------------------------------------------------------------------------------

TEST_CASE("docking host: vessels move and turn as the scene says", "[docking][host]") {
    DockingScene s;
    s.vessels.push_back(docking_ball(10, {0, 0, 0.1}));
    VesselSpec manoeuvres = docking_ball(5, {0, 0.05, 0});
    manoeuvres.id = 10;
    manoeuvres.start.position = {100, 0, 0};
    manoeuvres.legs = {{2.0, {0, 0.2, 0}, {0, 0.01, 0}}, {4.0, {}, {}}};
    s.vessels.push_back(manoeuvres);
    s.duration = 10;
    DockingSim sim(s, nullptr);
    sim.run();
    CHECK(sim.time() == Approx(10));
    CHECK(length(sim.vessel_body(9).position - Vec3{30, 0, 0}) < 1e-9);
    CHECK(apart(sim.vessel_body(9).orientation, rotation({0, 0, 1.0})) < 1e-9);
    const BodyState& b = sim.vessel_body(10);
    CHECK(length(b.velocity - Vec3{3, 0.4, 0}) < 1e-9);
    CHECK(length(b.position - Vec3{130, 0.4 + 0.4 * 6, 0}) < 1e-9);
    CHECK(length(b.angular_velocity - Vec3{0, 0.07, 0}) < 1e-12);
    CHECK(apart(b.orientation, rotation({0, 0.1 + 0.12 + 0.42, 0})) < 1e-9);
}

TEST_CASE("docking host: a latched drone rides its seat and leaves with its velocity",
          "[docking][host]") {
    DockingScene s;
    s.vessels.push_back(docking_ball(10, {0.02, -0.05, 0.1}));
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
    DroneSpec d = docking_drone(1, {});
    d.agent.state = flightweave::FlightState::Excluded;
    d.agent.docking.socket = 1;
    s.drones.push_back(d);
    s.duration = 40;
    DockingSim sim(s, nullptr);
    for (int k = 0; k < 600; ++k) {
        sim.step();
        const ShoeError e = sim.shoe(1, 1);
        REQUIRE(e.position < 1e-9);
        REQUIRE(e.speed < 1e-9);
        REQUIRE(e.angle < 1e-7);
        REQUIRE(e.rate < 1e-12);
    }
    sim.let_go(1);
    const BodyState& o = sim.vessel_body(9);
    const BodyState b = sim.body(1);
    CHECK(length(b.velocity - o.velocity - cross(o.angular_velocity, b.position - o.position)) <
          1e-12);
    CHECK(length(b.angular_velocity - o.angular_velocity) < 1e-15);
    // Nobody steers it: straight on, turning evenly.
    sim.run_for(2.0);
    CHECK(length(sim.body(1).position - b.position - b.velocity * 2.0) < 1e-9);
    CHECK(sim.checker().report().broken(DockingRule::Release) == 0);
    CHECK(sim.checker().report().broken(DockingRule::Continuity) == 0);
}

TEST_CASE("docking host: a latch draws the drone in and nothing jumps", "[docking][host]") {
    DockingScene s;
    s.vessels.push_back(docking_ball(10, {0, 0, 0.1}));
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
    s.drones.push_back(docking_drone(1, {}));
    // 5 cm and 2 degrees off, riding along.
    const BodyState o = s.vessels[0].start;
    flightweave::Agent& a = s.drones[0].agent;
    a.orientation = turned_by(s.sockets[0].orientation, {0, 0.035, 0});
    a.position = Vec3{10.03, 0.04, 0} - rotate(a.orientation, a.control_point);
    a.velocity = o.velocity + cross(o.angular_velocity, a.position);
    a.angular_velocity = o.angular_velocity;
    a.docking.socket = 1;
    s.duration = 20;
    DockingSim sim(s, nullptr);
    sim.latch(1);
    CHECK(sim.shoe(1, 1).position == Approx(0.05).margin(1e-9));
    double before = 0.05;
    for (int k = 0; k < 300; ++k) {
        sim.step();
        const double now = sim.shoe(1, 1).position;
        REQUIRE(now <= before + 1e-9);
        REQUIRE(before - now <= s.latch_speed * h + 1e-9);
        before = now;
    }
    CHECK(before < 1e-9);
    CHECK(sim.shoe(1, 1).angle < 1e-7);
    CHECK(sim.checker().report().broken(DockingRule::Continuity) == 0);
}

// --- The whole host with the stand-in ---------------------------------------------------------------------

TEST_CASE("docking host: B01 with the stand-in", "[docking][host]") {
    const DockingScene s = scene_b01();
    StandinDocking standin;
    const DockingResult r = fly_docking(s, standin);
    INFO(format_docking(r, true));
    CHECK(r.passed());
    CHECK(r.mark("release speed") >= 0);
    CHECK(r.mark("release speed") <= 1e-9);
    CHECK(r.check.ready_ticks == 101);

    // Cut off at every coordination tick from entry to latch, 15 s each: it always gets out.
    StandinDocking again;
    const CutOffReport cuts = cut_off_everywhere(s, again, 1);
    INFO(format_docking_report(cuts.worst));
    CHECK(cuts.cuts > 400);
    CHECK(cuts.broken == 0);
    CHECK(cuts.flight.order_hash == r.order_hash);
}

TEST_CASE("docking host: the cut-offs can fail", "[docking][host]") {
    // The same with a push of more than the drone can hold against.
    const DockingScene s = scene_b01();
    StandinDocking standin;
    const CutOffReport cuts = cut_off_everywhere(
        s, standin, 1, 15.0, 20, [](DockingSim& sim) { sim.push(1, {0, 0, 3.0}); });
    CHECK(cuts.cuts > 20);
    CHECK(cuts.broken > 0);
    CHECK(cuts.left_funnel > 0);
}

TEST_CASE("docking host: a seat of the cassette with the stand-in", "[docking][host]") {
    DockingScene s = scene_b01();
    s.vessels = {docking_cassette({0, 0, 0.02})};
    s.sockets.assign(1, seat_below(1, 5, 5.55));
    s.drones[0].agent.position = {20, 18, -45};
    s.scripts[0].erase(s.scripts[0].begin());  // the velocity of B01's socket
    s.duration = 200;
    s.expect = {};
    StandinDocking standin;
    const DockingResult r = fly_docking(s, standin);
    INFO(format_docking(r, true));
    CHECK(r.passed());
    CHECK(r.find(1)->latched > 0);
    CHECK(r.find(1)->left > r.find(1)->released);
}

TEST_CASE("docking host: the same flight again, in any order, saved and moved", "[docking][host]") {
    DockingScene s = scene_b01();
    s.expect = {};
    s.vessels.push_back(docking_ball(4, {}));
    s.vessels[1].id = 20;
    s.vessels[1].start.position = {0, 300, 0};
    s.sockets.push_back(socket_on_ball(2, {0, 0, 1}, 10));
    s.drones.push_back(docking_drone(2, {0, 200, 0}, {}));
    StandinDocking first;
    const DockingResult a = fly_docking(s, first);
    REQUIRE(a.passed());

    DockingScene shuffled = s;
    shuffled.shuffle_seed = 5;
    StandinDocking second;
    const DockingResult b = fly_docking(shuffled, second);
    CHECK(a.order_hash == b.order_hash);

    DockingScene saved = s;
    saved.scripts.push_back({{"save", [](DockingSim& sim) { return sim.time() > 20; },
                              [](DockingSim& sim) {
                                  sim.expect(sim.save_and_restore(), "it can be saved");
                              }}});
    StandinDocking third;
    const DockingResult c = fly_docking(saved, third);
    CHECK(c.passed());
    CHECK(a.order_hash == c.order_hash);
    CHECK(a.state_hash == c.state_hash);

    DockingScene moved = s;
    moved.scripts.push_back({{"rebase", [](DockingSim& sim) { return sim.time() > 20; },
                              [](DockingSim& sim) {
                                  sim.expect(sim.rebase({1000, -500, 20}), "it can be moved");
                              }}});
    StandinDocking fourth;
    const DockingResult d = fly_docking(moved, fourth);
    INFO(format_docking(d, true));
    CHECK(d.passed());
    CHECK(d.find(1)->ready == Approx(a.find(1)->ready).margin(0.051));
}

TEST_CASE("docking host: orders arrive late, or not at all", "[docking][host]") {
    DockingScene s = scene_b01();
    s.duration = 1.0;
    s.scripts.clear();
    s.expect = {};
    s.latency = 3;
    StandinDocking standin;
    DockingSim sim(s, &standin);
    sim.run_for(0.15);
    CHECK(sim.order_in_force(1).id == no_id);
    sim.step();
    CHECK(sim.order_in_force(1).issued_tick == 1);
    CHECK(sim.order(1).issued_tick == 4);

    // From now on nobody sends any: what is under way still comes, and then nothing.
    DockingSim cut = sim.without_orders();
    cut.run_for(0.7);
    CHECK(cut.order_in_force(1).issued_tick == 4);
    CHECK(cut.order(1).issued_tick == 4);
    // The flight it was taken from does not notice.
    sim.run_for(0.7);
    CHECK(sim.order(1).issued_tick == 18);

    s.latency = 0;
    s.loses = [](DockingSim& it, Id) { return it.coordination_tick() % 2 == 0; };
    StandinDocking other;
    DockingSim lossy(s, &other);
    lossy.run_for(0.55);
    CHECK(lossy.order(1).issued_tick == 11);
    lossy.run_for(0.05);
    CHECK(lossy.order(1).issued_tick == 12);
    CHECK(lossy.order_in_force(1).issued_tick == 11);
}

TEST_CASE("docking host: a rejected flight is refused, not passed", "[docking][host]") {
    struct Mute final : Coordinator {
        const char* name() const override { return "mute"; }
        TickOutput step(const flightweave::Snapshot&) override {
            TickOutput out;
            out.result.problem = flightweave::Problem::DtChanged;
            return out;
        }
        std::vector<std::byte> save() const override { return {}; }
        bool restore(std::span<const std::byte>) override { return false; }
        std::uint64_t state_hash() const override { return 0; }
    } mute;
    DockingScene s = scene_b01();
    s.duration = 2;
    const DockingResult r = fly_docking(s, mute);
    CHECK(r.refused);
    CHECK_FALSE(r.passed());
}

// --- The scenes of docs/design-b.md, section 12 --------------------------------------------------------------

TEST_CASE("docking scenes: they are well formed", "[docking][scene]") {
    std::set<std::string> names;
    for (const DockingCase& c : docking_cases()) {
        INFO(c.name);
        CHECK(names.insert(c.name).second);
        CHECK_FALSE(c.must.empty());
        CHECK(static_cast<bool>(c.run));
    }
    CHECK(names.size() > 80);
    // Every scene is input the library accepts.
    for (std::uint64_t seed = 0; seed < 50; ++seed) {
        const DockingScene s = scene_crowd(seed);
        CHECK_FALSE(s.drones.empty());
        CHECK(s.sockets.size() >= s.drones.size());
        DockingScene brief = s;
        brief.duration = 0.05;
        const DockingResult r = fly_docking(brief);
        CHECK(r.problem == flightweave::Problem::None);
    }
}

namespace {

void judge(const CaseReport& report) {
    INFO(report.name << "\n" << report.text);
    for (const Failure& f : report.failures) {
        UNSCOPED_INFO(f.check << ": " << f.detail);
    }
    CHECK(report.passed());
}

}  // namespace

TEST_CASE("docking scenes: B01", "[docking][scene]") { judge(run_b01()); }

TEST_CASE("docking scenes: B02", "[docking][scene]") { judge(run_b02()); }

// What the library does not do, as docs/design-b.md records it (section 15, risks 1 and 14). The
// scenes ask what they always asked. Each of these has to fail in exactly this way: one that fails
// in another way, one that is not listed, and one that does not fail any more are errors.
struct KnownFailure {
    const char* scene;
    const char* detail;
};
constexpr KnownFailure known_failures[] = {
        // The way out it leaves by is certified and the one of going on is not, so it leaves.
        {"3c: a body stops 19 m out, 0.5 m/s", "1 gets ready within 200 s, not -1.00"},
        {"3c: a body stops 21 m out, 0.5 m/s", "1 gets ready within 200 s, not -1.00"},
        {"3c: a body stops 22 m out, 0.5 m/s", "1 gets ready within 200 s, not -1.00"},
        {"3c: a body stops 27 m out, 0.5 m/s", "1 gets ready within 200 s, not -1.00"},
};
// Of the crowd: the seed, and that conflicts are reported in it. No rule of the checker is broken.
constexpr const char* known_crowd_conflict = "crowd 138: ";

TEST_CASE("docking scenes: those that break weak designs", "[docking][scene][slow]") {
    std::size_t known = 0;
    for (const DockingCase& c : docking_cases()) {
        const auto* listed = std::find_if(std::begin(known_failures), std::end(known_failures),
                                          [&](const KnownFailure& k) { return c.name == k.scene; });
        if (listed == std::end(known_failures)) {
            judge(c.run());
            continue;
        }
        ++known;
        const CaseReport report = c.run();
        INFO(report.name << "\n" << report.text);
        REQUIRE(report.failures.size() == 1);
        CHECK(report.failures[0].check == "scene");
        CHECK(report.failures[0].detail == listed->detail);
        WARN("KNOWN FAILURE: " << report.name << ": " << report.failures[0].detail);
    }
    CHECK(known == std::size(known_failures));
}

TEST_CASE("docking scenes: a crowd, 200 flights", "[docking][scene][slow]") {
    const CaseReport report = run_crowd(0, 200);
    INFO(report.text);
    REQUIRE(report.failures.size() == 1);
    CHECK(report.failures[0].check == "conflict");
    CHECK(report.failures[0].detail.rfind(known_crowd_conflict, 0) == 0);
    WARN("KNOWN FAILURE: " << report.failures[0].detail);
}
