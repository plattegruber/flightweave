// The room a docking needs beside its owner (core/src/room.h), flown on the reference host: who
// holds a slot there is led out and comes back, everybody gets in, and who cannot be led is named.
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "flightweave_host/docking_scenes.h"

using namespace fwhost;
using flightweave::DockingCommand;
using flightweave::Entity;
using flightweave::FlightState;
using flightweave::Phase;
using flightweave::Reason;
using flightweave::Status;
using flightweave::Vec3;
using flightweave::cross;
using flightweave::length;

namespace {

constexpr Id first_escort = 50;
constexpr double degree = 3.14159265358979323846 / 180.0;

// A ball with two sockets, 127 degrees apart, a drone for each of them 65 m and 80 m away, and
// escorts that hold slots which turn with it.
struct Party {
    double ball = 10;  // m
    Vec3 spin{};
    std::vector<Vec3> slots;
    double strength = 2;  // m/s^2, of the escorts
    double speed = 14;    // m/s
    Vec3 travels{3, 0, 0};  // m/s, all of them
};

DockingScene scene_of(const Party& party) {
    DockingScene s;
    s.name = "escorts beside two dockings";
    s.vessels = {docking_ball(party.ball, party.spin, party.travels)};
    s.sockets = {socket_on_ball(1, {1, 0, 0}, party.ball),
                 socket_on_ball(2, {-0.6, 0.8, 0}, party.ball)};
    s.drones = {docking_drone(1, {-20, 60, 10}, party.travels),
                docking_drone(2, {-30, 75, -15}, party.travels)};
    for (DroneSpec& drone : s.drones) {
        flightweave::Agent& agent = drone.agent;
        agent.docking.socket = agent.id;
        agent.docking.command = DockingCommand::Approach;
    }
    flightweave::Group group;
    group.id = 70;
    group.mode = flightweave::GroupMode::Formation;
    group.style = flightweave::Style::precise();
    group.frame.anchor_kind = Entity::Contact;
    group.frame.anchor = docking_owner;
    s.groups = {group};
    for (std::size_t k = 0; k < party.slots.size(); ++k) {
        const Vec3 slot = party.slots[k];
        DroneSpec escort = docking_drone(first_escort + static_cast<Id>(k), slot,
                                         party.travels + cross(party.spin, slot));
        escort.agent.group = 70;
        escort.agent.has_slot = true;
        escort.agent.slot = slot;
        escort.agent.ability.max_acceleration = party.strength;
        escort.agent.ability.max_braking = party.strength;
        escort.agent.ability.max_speed = party.speed;
        s.drones.push_back(escort);
    }
    s.duration = 200;
    return s;
}

bool both_latched(DockingSim& sim) {
    return sim.outcome(1).latched >= 0 && sim.outcome(2).latched >= 0;
}

void must_dock(const DockingScene& scene) {
    const DockingResult result = fly_docking(scene);
    INFO(scene.name << "\n" << format_docking(result));
    CHECK(result.find(1)->latched >= 0);
    CHECK(result.find(2)->latched >= 0);
    CHECK(result.conflicts() == 0);
    CHECK(result.check.clean());
    CHECK(result.rejected_ticks == 0);
}

Vec3 beside(double distance, double angle) {
    return Vec3{std::cos(angle * degree), 0.3 * std::sin(angle * degree),
                0.954 * std::sin(angle * degree)} *
           distance;
}

std::string text(double value) { return std::to_string(value); }

// Spins about the axis across the socket axis, along it, and in between.
const Vec3 spin_axes[] = {{0, 0, 1}, {1, 0, 0}, {0.6, 0.48, 0.64}};

}  // namespace

// --- Everybody gets in ---------------------------------------------------------------------------

TEST_CASE("room: an escort near the socket axis makes room, also when it all turns",
          "[docking][room]") {
    // 10 and 20 degrees from the axis nobody got in at any spin before, and at a spin hardly
    // anybody.
    for (const double w : {0.0, 0.1}) {
        for (const double angle : {0.0, 20.0, 60.0}) {
            Party party;
            party.spin = {0, 0, w};
            party.slots = {beside(16, angle)};
            DockingScene scene = scene_of(party);
            scene.name = "w " + text(w) + " angle " + text(angle);
            scene.done = both_latched;
            must_dock(scene);
        }
    }
}

TEST_CASE("room: the 84 places of one escort", "[docking][room][slow]") {
    for (const double w : {0.0, 0.05, 0.1}) {
        for (const double distance : {14.8, 16.0, 18.0, 22.0}) {
            for (const double angle : {10.0, 20.0, 30.0, 40.0, 60.0, 90.0, 150.0}) {
                DockingScene scene = scene_b01_approach({0, 0, w}, {-20, 60, 10});
                const Vec3 slot =
                        Vec3{std::cos(angle * degree), 0, std::sin(angle * degree)} * distance;
                Party party;
                party.slots = {slot};
                const DockingScene with = scene_of(party);
                scene.groups = with.groups;
                scene.drones.push_back(with.drones.back());
                const DockingResult result = fly_docking(scene);
                INFO("w " << w << " distance " << distance << " angle " << angle << "\n"
                          << format_docking(result));
                CHECK(result.find(1)->ready >= 0);
                CHECK(result.conflicts() == 0);
                CHECK(result.check.clean());
            }
        }
    }
}

TEST_CASE("room: two escorts, a ring of six, weak ones, slots from 12 to 30 m",
          "[docking][room][slow]") {
    for (const double distance : {12.0, 16.0, 22.0, 30.0}) {
        for (const double w : {0.0, 0.06, 0.15}) {
            for (const Vec3& axis : spin_axes) {
                Party two;
                two.ball = distance < 16 ? 6 : 10;
                two.spin = axis * w;
                Party six = two;
                Party weak = two;
                two.slots = {beside(distance, 0), beside(distance, 60)};
                for (int k = 0; k < 6; ++k) {
                    const double angle = (15.0 + 60.0 * k) * degree;
                    six.slots.push_back(Vec3{std::cos(angle), 0.8 * std::sin(angle),
                                             0.6 * std::sin(angle)} *
                                        distance);
                }
                weak.strength = 0.6;
                weak.speed = 5;
                weak.slots = {beside(distance, 15)};
                const std::string what = "distance " + text(distance) + " w " + text(w) +
                                         " axis x " + text(axis.x);
                const auto fly = [&](const Party& party, const std::string& who) {
                    DockingScene scene = scene_of(party);
                    scene.name = who + ": " + what;
                    scene.done = both_latched;
                    must_dock(scene);
                };
                fly(two, "two");
                fly(six, "six");
                // One that could not hold its own slot has nothing to say here.
                if (w * w * distance <= 0.45 * weak.strength && w * distance <= 3) {
                    fly(weak, "weak");
                }
            }
        }
    }
}

TEST_CASE("room: a formation that moves by itself past the sockets", "[docking][room][slow]") {
    for (const double w : {0.0, 0.1}) {
        for (const double distance : {14.8, 18.0, 22.0}) {
            // It goes round the owner in 157 s, which itself turns or not.
            Party party;
            party.spin = {0, 0, w};
            party.slots = {beside(distance, 35)};
            DockingScene scene = scene_of(party);
            scene.name = "w " + text(w) + " distance " + text(distance);
            scene.groups[0].frame = {};
            scene.groups[0].frame.velocity = {3, 0, 0};
            scene.groups[0].frame.angular_velocity = {0, 0, 0.04};
            scene.watch = [](DockingSim& sim) {
                const double t = sim.time() + sim.coordination_dt();
                flightweave::Frame& frame = sim.groups()[0].frame;
                frame.position = Vec3{3, 0, 0} * t;
                frame.orientation = {std::cos(0.02 * t), 0, 0, std::sin(0.02 * t)};
            };
            scene.drones.back().agent.velocity =
                    Vec3{3, 0, 0} + cross(Vec3{0, 0, 0.04}, party.slots[0]);
            scene.done = both_latched;
            must_dock(scene);
        }
    }
}

// --- And comes back ------------------------------------------------------------------------------

TEST_CASE("room: it is told why, stays out between two dockings, and returns to its slot",
          "[docking][room]") {
    for (const double w : {0.0, 0.05}) {
        Party party;
        party.spin = {0, 0, w};
        party.slots = {beside(24, 10)};  // in the way in, and clear of what is docked
        DockingScene scene = scene_of(party);
        scene.duration = 150;
        scene.watch = [](DockingSim& sim) {
            const flightweave::Guidance& order = sim.order(first_escort);
            const bool led = order.reason == Reason::MakingRoom;
            if (led && !(sim.mark("led") > 0)) {
                sim.set_mark("times", (sim.mark("times") > 0 ? sim.mark("times") : 0) + 1);
            }
            sim.set_mark("led", led ? 1 : 0);
            if (led) {
                sim.expect(order.status == Status::Waiting, "led out, it is waiting");
                sim.expect((order.limiting_kind == Entity::Agent && order.limiting_id <= 2) ||
                                   (order.limiting_kind == Entity::Contact &&
                                    order.limiting_id == docking_owner),
                           "led out, it names who docks, or the owner");
            }
            sim.expect(order.status != Status::Blocked, "it is not taken for stalled");
            sim.set_mark("off", length(order.target_position -
                                       (sim.body(first_escort).position +
                                        flightweave::rotate(sim.body(first_escort).orientation,
                                                            Vec3{0, 0, 1.67}))));
        };
        const DockingResult result = fly_docking(scene);
        INFO("w " << w << "\n" << format_docking(result, true));
        CHECK(result.failures.empty());
        CHECK(result.find(1)->latched >= 0);
        CHECK(result.find(2)->latched >= 0);
        CHECK(result.mark("times") == 1);
        CHECK(result.mark("led") == 0);
        CHECK(result.mark("off") < 0.6);
        CHECK(result.conflicts() == 0);
        CHECK(result.check.clean());
    }
}

// --- Who cannot be led ---------------------------------------------------------------------------

TEST_CASE("room: who does not leave is named, and somebody else has the turn", "[docking][room]") {
    // On the staging point of socket 1, clear of the owner whatever is docked; 2 has the other side.
    Party party;
    party.slots = {{22, 0, 0}};
    party.travels = {};
    DockingScene scene = scene_of(party);
    scene.drones[1].agent.position = {-60, 40, 0};
    flightweave::Agent& other = scene.drones[2].agent;
    bool guided = false;
    SECTION("it has no goal") {
        guided = true;
        other.group = flightweave::no_id;
        other.has_slot = false;
    }
    SECTION("it is not guided") { other.state = FlightState::Uncontrolled; }
    SECTION("it has lost its authority") { other.ability.authority = 0; }
    scene.duration = 120;
    scene.watch = [](DockingSim& sim) {
        const flightweave::Guidance& order = sim.order(1);
        if (order.limiting_kind == Entity::Agent && order.limiting_id == first_escort &&
            (order.reason == Reason::OwnerCrowded || order.reason == Reason::CorridorSwept)) {
            sim.set_mark("named", 1);
        }
    };
    const DockingResult result = fly_docking(scene);
    INFO(format_docking(result, true));
    CHECK(result.mark("named") == 1);
    CHECK(result.find(2)->latched >= 0);
    // One without a goal is guided and may be brought to go aside by the drone that waits; the
    // others stay for good.
    if (guided) {
        CHECK((result.find(1)->entries == 0 ||
               result.find(1)->entered > result.find(2)->latched));
    } else {
        CHECK(result.find(1)->entries == 0);
    }
    CHECK(result.conflicts() == 0);
    CHECK(result.check.clean());
}
