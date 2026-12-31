// Release B through JetSelect: attitude and Approach orders flown by the real nozzles of the drone
// of fixtures/hardware.json, judged by the same independent checker as on the reference host and
// at the same limits. The first flights are coordinated by the stand-in, to tell a fault of the pilot
// from one of the library; the last ones by step().
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <memory>
#include <utility>

#include "flightweave_host/coordinator.h"
#include "flightweave_host/docking.h"
#include "flightweave_host/docking_scenes.h"
#include "flightweave_jetselect/drone.h"
#include "flightweave_jetselect/pilot.h"
#include "flightweave_jetselect/rigid_body.h"

using namespace fwhost;
using namespace fwjet;
using Catch::Approx;
using flightweave::Guidance;
using flightweave::OrderKind;
using flightweave::Quat;
using flightweave::length;

namespace {

constexpr double h = 1.0 / 60.0;

std::shared_ptr<const Drone> provided_drone() {
    DroneLoad loaded = load_drone(FLIGHTWEAVE_FIXTURE_DIR "/hardware.json");
    REQUIRE(loaded.ok);
    return std::make_shared<const Drone>(std::move(loaded.drone));
}

DockingScene through_jets(DockingScene s, const std::shared_ptr<const Drone>& drone,
                          const std::shared_ptr<PilotLog>& log) {
    s.pilot_factory = [drone, log](const DroneSpec&) {
        return std::make_unique<JetSelectPilot>(drone, log);
    };
    // The nozzles give the force that is asked for to some millionths: 7.3e-6 m/s^2 too much on one
    // step of 396 cut-offs is the most that was seen where the limit itself is flown.
    s.check.acceleration_slack = 2e-5;
    return s;
}

DockingScene cassette_seat() {
    DockingScene s = scene_b01();
    s.vessels = {docking_cassette({0, 0, 0.02})};
    s.sockets = {seat_below(1, 5, 5.55)};
    s.drones[0].agent.position = {20, 18, -45};
    s.scripts[0].erase(s.scripts[0].begin());  // the velocity of B01's socket
    s.duration = 200;
    s.expect = {};
    return s;
}

// A drone whose nozzles push `most` m/s^2 along each side of its body, and no more than `reserve`
// times that: whoever asks for more than the Ability says does not get it. +z is where the shoe is, so
// it goes in with that side and backs out with the other.
struct Sides {
    Vec3 plus{};
    Vec3 minus{};
};
std::shared_ptr<const Drone> lopsided_drone(const Sides& most, double reserve) {
    Drone drone = *provided_drone();
    const double wanted[6] = {most.plus.x,  most.plus.y,  most.plus.z,
                              most.minus.x, most.minus.y, most.minus.z};
    const jetselect::Vec3 sides[6] = {{1, 0, 0},  {0, 1, 0},  {0, 0, 1},
                                      {-1, 0, 0}, {0, -1, 0}, {0, 0, -1}};
    for (std::size_t k = 0; k < 6; ++k) {
        double all = 0;  // N
        for (std::size_t i = 0; i < drone.ship.thrusters.size(); ++i) {
            const jetselect::Thruster& t = drone.ship.thrusters[i];
            if (drone.is_main[i] == 0 && jetselect::dot(t.direction, sides[k]) > 0.9) {
                all += t.max_thrust;
            }
        }
        REQUIRE(all > 0);
        const double factor = wanted[k] * reserve * drone.ship.body.mass / all;
        drone = with_side_scaled(std::move(drone), sides[k], factor);
    }
    REQUIRE(jetselect::validate(drone.ship).ok());
    return std::make_shared<const Drone>(std::move(drone));
}

void healthy(const PilotLog& log) {
    CHECK(log.max_main_thrust == 0.0);
    CHECK(log.status[static_cast<std::size_t>(jetselect::Status::InvalidInput)] == 0);
    CHECK(log.thruster_saturated_ticks == 0);
}

}  // namespace

TEST_CASE("jetselect docking: the jets turn the body within its limits", "[jetselect][docking]") {
    const auto drone = provided_drone();
    const flightweave::Ability ability = docking_drone(1, {}).agent.ability;
    const Vec3 turns[] = {{0.8, 0, 0}, {0, -2.4, 0}, {0.6, 0.9, -1.3}, {0, 0, 3.0}};
    for (const Vec3 turn : turns) {
        const auto log = std::make_shared<PilotLog>();
        JetSelectPilot pilot(drone, log);
        Guidance g;
        g.id = 1;
        g.kind = OrderKind::Stop;
        g.issued_tick = g.valid_until_tick = 1;
        g.fallback_brake = 1.5;
        g.acceleration_cap = 1.8;
        g.velocity = g.rest_velocity = {3, 0, 0};
        g.has_orientation = true;
        g.orientation = rotation(turn);
        g.angular_velocity = {0, 0, 0.1};
        BodyState b;
        b.velocity = {3, 0, 0};
        double fastest = 0;
        double hardest = 0;
        for (int k = 0; k < 60 * 40; ++k) {
            PilotInput in;
            in.order = &g;
            in.coordination_dt = 0.05;
            in.seconds = k * h;
            in.dt = h;
            in.ability = ability;
            const Vec3 before = b.angular_velocity;
            pilot.advance(in, b);
            fastest = std::max(fastest, length(b.angular_velocity));
            hardest = std::max(hardest, length(b.angular_velocity - before) / h);
        }
        const Quat wanted = turned_by(g.orientation, g.angular_velocity * 40.0);
        INFO("fastest " << fastest << " rad/s, hardest " << hardest << " rad/s^2, setpoint missed by "
                        << log->max_attitude_error << " rad");
        CHECK(fastest <= ability.turn_rate);
        CHECK(fastest > 0.8 * ability.turn_rate);
        CHECK(hardest <= ability.turn_acceleration);
        CHECK(angle_between(b.orientation, wanted) < 1e-3);
        CHECK(length(b.angular_velocity - g.angular_velocity) < 1e-4);
        // Turning does not carry it away: it is the body origin that keeps its velocity.
        CHECK(length(b.velocity - Vec3{3, 0, 0}) < 0.01);
        CHECK(length(b.position - Vec3{120, 0, 0}) < 0.05);
        healthy(*log);
    }
}

TEST_CASE("jetselect docking: without an attitude in the orders nothing turns",
          "[jetselect][docking]") {
    const auto drone = provided_drone();
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(drone, log);
    Guidance g;
    g.id = 1;
    g.kind = OrderKind::Stop;
    g.fallback_brake = 1.5;
    g.acceleration_cap = 1.8;
    BodyState b;
    b.velocity = {5, 2, 0};
    b.orientation = rotation({0.3, 0.2, 0.1});
    const Quat start = b.orientation;
    for (int k = 0; k < 600; ++k) {
        PilotInput in;
        in.order = &g;
        in.coordination_dt = 0.05;
        in.seconds = k * h;
        in.dt = h;
        in.ability = docking_drone(1, {}).agent.ability;
        pilot.advance(in, b);
    }
    CHECK(length(b.velocity) < 1e-9);
    CHECK(angle_between(start, b.orientation) < 1e-9);
}

TEST_CASE("jetselect docking: a push acts on the centre of mass, whatever the attitude",
          "[jetselect][docking]") {
    JetSelectPilot pilot(provided_drone());
    BodyState b;
    b.orientation = rotation({1.0, -0.5, 0.3});
    for (int k = 0; k < 60; ++k) {
        PilotInput in;  // no order: it only drifts
        in.dt = h;
        in.push = {0.1, 0.2, -0.3};
        pilot.advance(in, b);
    }
    CHECK(length(b.velocity - Vec3{0.1, 0.2, -0.3}) < 1e-9);
    CHECK(length(b.angular_velocity) < 1e-12);
}

TEST_CASE("jetselect docking: B01 with the stand-in", "[jetselect][docking]") {
    const auto log = std::make_shared<PilotLog>();
    const DockingScene s = through_jets(scene_b01(), provided_drone(), log);
    StandinDocking standin;
    const DockingResult r = fly_docking(s, standin);
    INFO(format_docking(r, true));
    CHECK(r.passed());
    CHECK(r.check.ready_ticks > 0);
    INFO("off the path by " << log->max_approach_error << " m");
    CHECK(log->max_approach_error < 0.05);
    healthy(*log);

    // Cut off at every fifth coordination tick from entry to latch.
    StandinDocking again;
    const CutOffReport cuts = cut_off_everywhere(s, again, 1, 15.0, 5);
    INFO(format_docking_report(cuts.worst));
    CHECK(cuts.cuts > 80);
    CHECK(cuts.broken == 0);
}

TEST_CASE("jetselect docking: a seat of the cassette with the stand-in", "[jetselect][docking]") {
    const auto log = std::make_shared<PilotLog>();
    StandinDocking standin;
    const DockingResult r =
        fly_docking(through_jets(cassette_seat(), provided_drone(), log), standin);
    INFO(format_docking(r, true));
    CHECK(r.passed());
    CHECK(r.find(1)->latched > 0);
    CHECK(r.find(1)->left > r.find(1)->released);
    healthy(*log);
}

TEST_CASE("jetselect docking: B01", "[jetselect][docking][scene]") {
    // Flown to the end, and cut off at every tick from entry to latch.
    const auto log = std::make_shared<PilotLog>();
    const DockingScene s = through_jets(scene_b01(), provided_drone(), log);
    CoreCoordinator core(s.config, docking_limits(s));
    core.enable_debug();
    const CutOffReport cuts = cut_off_everywhere(s, core, 1);
    INFO(format_docking(cuts.flight, true));
    INFO(cuts.cuts << " cut-offs, least room " << cuts.least_room << " m, hulls " << cuts.least_hull
                   << " m, longest inside " << cuts.longest_inside << " s");
    CHECK(cuts.flight.passed());
    CHECK(cuts.cuts > 300);
    CHECK(cuts.broken == 0);
    healthy(*log);
}

TEST_CASE("jetselect docking: a seat of the cassette", "[jetselect][docking][scene]") {
    const auto log = std::make_shared<PilotLog>();
    const DockingResult r = fly_docking(through_jets(cassette_seat(), provided_drone(), log));
    INFO(format_docking(r, true));
    CHECK(r.passed());
    CHECK(r.find(1)->latched > 0);
    CHECK(r.find(1)->left > r.find(1)->released);
    healthy(*log);
}

TEST_CASE("jetselect docking: B02, all six through the jets", "[jetselect][docking][scene]") {
    // Assignment, contention for a seat, four dockings and four ways out, with the demands of B02.
    const auto log = std::make_shared<PilotLog>();
    const DockingResult r = fly_docking(through_jets(scene_b02(), provided_drone(), log));
    INFO(format_docking(r, true));
    CHECK(r.passed());
    CHECK(r.conflicts() == 0);
    CHECK(r.drones.size() == 6);
    healthy(*log);
}

TEST_CASE("jetselect docking: a drone that brakes harder than it accelerates",
          "[jetselect][docking][scene]") {
    // Not by the side of its body but by its motion: 1 m/s^2, and 6 against the way it goes. The way
    // out of a corridor is no braking, or not for long.
    const auto log = std::make_shared<PilotLog>();
    DockingScene s = through_jets(scene_b01(), provided_drone(), log);
    s.drones[0].agent.ability.max_acceleration = 1;
    s.drones[0].agent.ability.max_braking = 6;
    CoreCoordinator core(s.config, docking_limits(s));
    core.enable_debug();
    const CutOffReport cuts = cut_off_everywhere(s, core, 1, 15.0, 3);
    INFO(format_docking(cuts.flight, true));
    INFO(cuts.cuts << " cut-offs, " << cuts.broken << " broken, the first at " << cuts.worst_time
                   << " s, least room " << cuts.least_room << " m\n"
                   << format_docking_report(cuts.worst));
    CHECK(cuts.flight.passed());
    CHECK(cuts.cuts > 80);
    CHECK(cuts.broken == 0);
    healthy(*log);
}

TEST_CASE("jetselect docking: nozzles that brake harder one way than another",
          "[jetselect][docking][scene]") {
    // One side of the body has 3 m/s^2, the others 1: once the side it backs out with is the strong
    // one, once the side it brakes with on the way in. The Ability says so, the nozzles have half
    // as much again and no more. Cut off at every tick from entry to latch.
    for (const bool backs_hard : {true, false}) {
        Sides sides;
        sides.plus = {1, 1, backs_hard ? 1.0 : 3.0};
        sides.minus = {1, 1, backs_hard ? 3.0 : 1.0};
        const auto log = std::make_shared<PilotLog>();
        DockingScene s = through_jets(scene_b01(), lopsided_drone(sides, 1.5), log);
        flightweave::Ability& a = s.drones[0].agent.ability;
        a.max_acceleration = 1;
        a.max_braking = 3;
        a.has_axis_limits = true;
        a.axis_positive = sides.plus;
        a.axis_negative = sides.minus;
        CoreCoordinator core(s.config, docking_limits(s));
        core.enable_debug();
        const CutOffReport cuts = cut_off_everywhere(s, core, 1, 15.0, 3);
        INFO((backs_hard ? "backs out hard" : "goes in hard"));
        INFO(format_docking(cuts.flight, true));
        INFO(cuts.cuts << " cut-offs, " << cuts.broken << " broken, the first at " << cuts.worst_time
                       << " s, least room " << cuts.least_room << " m\n"
                       << format_docking_report(cuts.worst));
        CHECK(cuts.flight.passed());
        CHECK(cuts.cuts > 80);
        CHECK(cuts.broken == 0);
        CHECK(log->max_main_thrust == 0.0);
        CHECK(log->status[static_cast<std::size_t>(jetselect::Status::InvalidInput)] == 0);
        // These nozzles are tight on purpose, and turn the body as well as push it. Turning hard
        // while it brakes askew, it got up to 2 % less force than it was asked for, on 3 steps of
        // more than 120,000. What counts is above: no cut-off broke a rule.
        CHECK(log->max_shortfall < 0.03);  // m/s^2, of 0.95
        CHECK(log->thruster_saturated_ticks <= 10);
    }
}
