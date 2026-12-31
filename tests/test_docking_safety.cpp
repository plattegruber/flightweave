// Flights that once came nearer than they may, next to a corridor or in it: found by review, and
// flown here so that they stay found. The scenes ask what every scene asks (docking_check.h): the
// checker reads what the bodies did and shares nothing with the library.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>

#include <catch2/catch_test_macros.hpp>

#include "flightweave_host/docking_scenes.h"

using namespace fwhost;
using flightweave::DockingCommand;
using flightweave::FlightState;

namespace {

struct Body {
    double acceleration = 2;  // m/s^2
    double braking = 2;       // m/s^2
    double lag = 0;           // s, of its thrust, and declared
    int latency = 0;          // ticks, and declared
    double authority = 1;
    bool box = false;         // limits per axis, one of them two thirds of the others
};

enum class Owner : std::uint8_t { Ball, Cassette };

DockingScene come_in(const Body& body, Owner owner, Vec3 spin) {
    DockingScene s = owner == Owner::Ball ? scene_b01_approach(spin, {40, 20, 10})
                                          : scene_b01_approach();
    if (owner == Owner::Cassette) {
        s.vessels = {docking_cassette(spin)};
        s.sockets = {seat_below(1, 5, 5.55)};
        s.drones[0].agent.position = {20, 10, -40};
        s.drones[0].agent.velocity = {3, 0, 0};
    }
    flightweave::Ability& can = s.drones[0].agent.ability;
    can.max_acceleration = body.acceleration;
    can.max_braking = body.braking;
    can.response_time = body.lag;
    can.command_latency = body.latency * 0.05;
    can.authority = body.authority;
    if (body.box) {
        const double most = std::max(body.acceleration, body.braking);
        can.has_axis_limits = true;
        can.axis_positive = {most, most / 1.5, most};
        can.axis_negative = {most / 1.5, most, most};
    }
    s.latency = body.latency;
    s.pilot.thrust_lag = body.lag;
    s.duration = 150;  // a weak body may have to come in at a quarter of the approach speed
    return s;
}

struct Cuts {
    int let_in = 0;
    std::uint64_t cuts = 0;
    std::uint64_t broken = 0;
};

void cut_everywhere(const DockingScene& s, int stride, Cuts& all) {
    CoreCoordinator core(s.config, docking_limits(s));
    const CutOffReport r = cut_off_everywhere(s, core, 1, 20.0, stride);
    INFO(format_docking(r.flight));
    CHECK(r.flight.check.clean());
    if (r.broken > 0) {
        INFO("the first broken cut: at " << r.worst_time << " s, " << r.worst.first.front().text);
        CHECK(r.broken == 0);
    }
    const DroneOutcome& d = r.flight.drones[0];
    CHECK((d.entered < 0 || d.ready >= 0));  // whoever is let in gets there
    all.let_in += d.entered >= 0;
    all.cuts += r.cuts;
    all.broken += r.broken;
}

}  // namespace

TEST_CASE("docking safety: a weak thrust and a strong brake, the orders cut off",
          "[docking][safety]") {
    // Each of these left its funnel by metres when the orders stopped, up to 64 m: its way out was
    // certified with an acceleration it has only against its motion.
    Cuts all;
    cut_everywhere(come_in({1, 3}, Owner::Ball, {0, 0, 0.15}), 5, all);
    cut_everywhere(come_in({0.6, 2}, Owner::Ball, {0, 0, 0.1}), 5, all);
    cut_everywhere(come_in({1.5, 6, 0.05, 2}, Owner::Cassette, {0.013, 0, 0}), 5, all);
    cut_everywhere(come_in({0.96, 5.76, 0, 3}, Owner::Ball, {0, 0.025, 0}), 5, all);
    CHECK(all.let_in == 4);
    CHECK(all.cuts > 200);
    // This one the library may refuse, as it refuses one that brakes no better than it accelerates.
    cut_everywhere(come_in({1, 3}, Owner::Cassette, {0.1, 0, 0}), 5, all);
}

TEST_CASE("docking safety: every ratio of thrust to brake, lag and latency, cut off everywhere",
          "[docking][safety][slow]") {
    Cuts all;
    int flown = 0;
    for (int ratio = 1; ratio <= 6; ++ratio) {
        for (const double lag : {0.0, 0.15, 0.3}) {
            for (int latency = 0; latency <= 3; ++latency) {
                Body body;
                body.acceleration = ratio % 2 == 0 ? 0.9 : 1.5;
                body.braking = ratio * body.acceleration;
                body.lag = lag;
                body.latency = latency;
                body.box = (ratio + latency) % 3 == 0;
                body.authority = latency == 2 ? 0.8 : 1.0;
                const Owner owner = (flown % 2) == 0 ? Owner::Ball : Owner::Cassette;
                const double spin = 0.02 + 0.01 * (flown % 5);
                CAPTURE(ratio, lag, latency);
                cut_everywhere(come_in(body, owner,
                                       owner == Owner::Ball ? Vec3{0, 0, spin} : Vec3{spin, 0, 0}),
                               3, all);
                ++flown;
            }
        }
    }
    CHECK(all.broken == 0);
    CHECK(all.let_in * 2 > flown);
    CHECK(all.cuts > 3000);
}

TEST_CASE("docking safety: called back in front of a body that crosses", "[docking][safety]") {
    // The body holds a straight course that the snapshot tells truly, and crosses the corridor's
    // axis at `out`. The drone is called back a few seconds before it does, and wanted again two
    // seconds later. It could stay where it is: so it must not come nearer than 1 m.
    int flights = 0;
    int in = 0;
    for (const double speed : {1.0, 2.5, 4.0, 6.0}) {
        for (const double out : {19.0, 20.0, 21.0, 22.0, 23.0}) {
            for (const double crosses : {22.0, 27.0, 29.0, 31.0, 33.0, 36.0}) {
                DockingScene s = scene_b01_approach({0, 0, 0}, {40, 5, 5});
                const double before = 2 + (flights % 5);  // s
                const Vec3 way = flightweave::normalized(Vec3{0.1, 0.2, 1});
                VesselSpec body = docking_ball(2, {});
                body.id = 200;
                body.start.velocity = s.vessels[0].start.velocity + way * speed;
                body.start.position =
                        s.vessels[0].start.position + Vec3{out, 0, 0} - way * (speed * crosses);
                s.vessels.push_back(body);
                const auto flies = [](DockingSim& sim) {
                    return sim.agent(1).state == FlightState::Active;
                };
                s.scripts = {{{"call back",
                               [=](DockingSim& sim) { return sim.time() > crosses - before; },
                               [=](DockingSim& sim) {
                                   if (flies(sim)) {
                                       sim.withdraw(1);
                                   }
                               }},
                              {"wanted again",
                               [=](DockingSim& sim) { return sim.time() > crosses - before + 2; },
                               [=](DockingSim& sim) {
                                   if (flies(sim)) {
                                       sim.commit(1, 1);
                                   }
                               }}}};
                s.duration = 50;
                s.done = {};
                const DockingResult r = fly_docking(s);
                CAPTURE(speed, out, crosses, before);
                INFO(format_docking(r));
                CHECK(r.check.broken(DockingRule::OwnerGap) == 0);
                CHECK(r.check.broken(DockingRule::Hull) == 0);
                CHECK(r.check.broken(DockingRule::Funnel) == 0);
                ++flights;
                in += r.drones[0].entered >= 0 && r.drones[0].entered < crosses - before;
            }
        }
    }
    // The others are kept waiting outside by the body that comes, which is as it should be.
    CHECK(in * 3 > flights);
}

TEST_CASE("docking safety: a late pilot keeps to the seat while a body crosses the way out",
          "[docking][safety]") {
    // Ready in a socket that turns, and a body crosses its axis. New plans allow for the late
    // thrust and came a little too near to the body, the kept one did not have to, and so it was
    // flown: out of the seat and in front of the body.
    int flights = 0;
    int in = 0;
    for (const double lag : {0.2, 0.28}) {
        for (const int latency : {0, 3}) {
            for (const double out : {23.0, 25.0, 27.0}) {
                for (const double speed : {2.0, 4.0}) {
                    for (const double crosses : {34.0, 37.0, 40.0}) {
                        DockingScene s = scene_b01_approach({0, 0, 0.08}, {40, 5, 5});
                        flightweave::Ability& can = s.drones[0].agent.ability;
                        can.response_time = lag;
                        can.command_latency = latency * 0.05;
                        s.latency = latency;
                        s.pilot.thrust_lag = lag;
                        const Vec3 way = flightweave::normalized(Vec3{0.1, 0.2, 1});
                        const double angle = 0.08 * crosses;
                        const Vec3 axis{std::cos(angle), std::sin(angle), 0};
                        VesselSpec body = docking_ball(3, {});
                        body.id = 200;
                        body.start.velocity = s.vessels[0].start.velocity + way * speed;
                        body.start.position =
                                s.vessels[0].start.position + axis * out - way * (speed * crosses);
                        s.vessels.push_back(body);
                        s.duration = 50;
                        s.done = {};
                        const DockingResult r = fly_docking(s);
                        CAPTURE(lag, latency, out, speed, crosses);
                        INFO(format_docking(r));
                        CHECK(r.check.broken(DockingRule::OwnerGap) == 0);
                        CHECK(r.check.broken(DockingRule::Hull) == 0);
                        CHECK(r.check.broken(DockingRule::Funnel) == 0);
                        ++flights;
                        in += r.drones[0].entered >= 0 && r.drones[0].entered < crosses - 5;
                    }
                }
            }
        }
    }
    CHECK(in * 3 > flights);
}

TEST_CASE("docking safety: two that leave a crowd do not meet", "[docking][safety]") {
    // Drones whose thrust answers 0.1 s late, one of them on its way out of a corridor. They came
    // within 0.391 m and 0.533 m of each other, where 1 m is asked.
    for (const std::uint64_t seed : {std::uint64_t{6601}, std::uint64_t{13167}}) {
        const DockingScene s = scene_crowd(seed);
        const DockingResult r = fly_docking(s);
        CAPTURE(seed);
        INFO(format_docking(r));
        CHECK(r.check.clean());
        CHECK(r.check.min_agent_gap >= 1.0);
        for (const DroneOutcome& d : r.drones) {
            CHECK(d.ready >= 0);
        }
    }
}

TEST_CASE("docking safety: ready holds between the ticks too", "[docking][safety]") {
    // Two of the crowd in which the shoe was out of a tolerance for one step of 1/60 s, between two
    // ticks that both had it inside.
    for (const std::uint64_t seed : {std::uint64_t{5774}, std::uint64_t{8174}}) {
        const DockingResult r = fly_docking(scene_crowd(seed));
        CAPTURE(seed);
        INFO(format_docking(r));
        CHECK(r.check.broken(DockingRule::Ready) == 0);
        CHECK(r.check.ready_ticks > 0);
    }
}

TEST_CASE("docking safety: how far one called back outside may dip", "[docking][safety]") {
    // The bound that docking.h gives beside Socket::approach_speed.
    int flights = 0;
    double deepest = 0;  // m
    for (const double speed : {0.5, 1.2}) {
        for (const int latency : {0, 3}) {
            for (double depth = 2.4; depth < 4.2; depth += 0.15) {
                DockingScene s = scene_b01_approach({0, 0, 0.05}, {25, 5, 3});
                s.sockets[0].approach_speed = speed;
                s.latency = latency;
                flightweave::Ability& can = s.drones[0].agent.ability;
                can.command_latency = latency * 0.05;
                s.duration = 60;
                s.done = [](DockingSim& sim) {
                    return sim.mark("back") >= 0 && sim.time() > sim.mark("back") + 8;
                };
                const double asked = 1.0;
                s.watch = [depth](DockingSim& sim) {
                    const double gap = sim.centre_distance(1, docking_owner) - 13.3;
                    if (sim.mark("back") < 0) {
                        if (sim.order(1).kind == flightweave::OrderKind::Approach &&
                            sim.shoe(1, 1).depth <= depth) {
                            sim.set_mark("back", sim.time());
                            sim.set_mark("from", gap);
                            sim.withdraw(1);
                        }
                    }
                };
                double least = 1e9;
                CoreCoordinator core(s.config, docking_limits(s));
                DockingSim sim(s, &core);
                while (sim.step()) {
                    if (sim.mark("back") >= 0) {
                        least = std::min(least, sim.centre_distance(1, docking_owner) - 13.3);
                    }
                }
                if (sim.mark("from") < asked) {
                    continue;
                }
                const flightweave::Config& c = s.config;
                const double brake = std::min(c.safety.acceleration_fraction * can.max_braking,
                                              c.docking.speed_gain * c.docking.withdraw_speed);
                const double bound = speed * (latency * 0.05 + can.response_time) +
                                     speed * speed / (2 * brake);
                CAPTURE(speed, latency, depth, sim.mark("from"), least, bound);
                CHECK(least >= asked - bound);
                deepest = std::max(deepest, asked - least);
                ++flights;
            }
        }
    }
    CHECK(flights > 20);
    CHECK(deepest > 0);  // there is something to bound
}
