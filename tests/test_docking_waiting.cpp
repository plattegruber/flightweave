// Dockings and releases that once never came about, and nobody was told what to do about it: an
// escort on its slot that was not asked to make room though the check at the corridor turned the
// drone down because of it, one that was asked and stayed, an assign() that changed its mind every
// time it was asked, and a drone that was let go and drifted away. All found by review.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "flightweave_host/docking_scenes.h"

using namespace fwhost;
using flightweave::DockingCommand;
using flightweave::Entity;
using flightweave::FlightState;
using flightweave::Group;
using flightweave::GroupMode;
using flightweave::Reason;
using flightweave::Style;

namespace {

constexpr Id escort_id = 50;

Vec3 crossed(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

struct Slot {
    double distance = 0;   // m, from the centre of the owner
    double angle = 0;      // deg, from the axis of the socket, which is +x
    double azimuth = 0;    // deg, about it, from +y towards +z
};

std::string text(Slot slot) {
    return std::to_string(slot.distance) + " m, " + std::to_string(slot.angle) + " deg, azimuth " +
           std::to_string(slot.azimuth);
}

// One escort on a slot of a formation that turns with the owner.
void add_escort(DockingScene& s, Slot slot, const Style& style) {
    const double degree = 0.017453292519943295;
    const double off = std::sin(slot.angle * degree);
    const Vec3 place = Vec3{std::cos(slot.angle * degree), off * std::cos(slot.azimuth * degree),
                            off * std::sin(slot.azimuth * degree)} *
                       slot.distance;
    const Vec3 spin = s.vessels[0].start.angular_velocity;
    DroneSpec e = docking_drone(escort_id, place, Vec3{3, 0, 0} + crossed(spin, place));
    e.agent.group = 70;
    e.agent.has_slot = true;
    e.agent.slot = place;
    e.agent.control_point = {};
    Group g;
    g.id = 70;
    g.mode = GroupMode::Formation;
    g.style = style;
    g.frame.anchor_kind = Entity::Contact;
    g.frame.anchor = docking_owner;
    s.groups = {g};
    s.drones.push_back(e);
}

// A drone in the socket on +x, that is to leave at 5 s.
DockingScene leaves(double radius, double spin) {
    DockingScene s;
    s.name = "leaves";
    s.vessels = {docking_ball(radius, {0, 0, spin})};
    s.sockets = {socket_on_ball(1, {1, 0, 0}, radius)};
    DroneSpec d = docking_drone(1, {});
    d.agent.state = FlightState::Excluded;
    d.agent.docking.socket = 1;
    s.drones = {d};
    s.scripts = {{{"called back",
                   [](DockingSim& sim) { return sim.time() >= 5; },
                   [](DockingSim& sim) { sim.withdraw(1); }}}};
    return s;
}

DockingScene comes_in(double spin) {
    DockingScene s = scene_b01_approach({0, 0, spin}, {-20, 60, 10});
    s.expect = {};
    return s;
}

}  // namespace

TEST_CASE("docking waiting: an escort anywhere near the corridor does not keep a drone out",
          "[docking][room]") {
    int flown = 0;
    std::vector<std::string> kept_out;
    for (const double spin : {0.03, 0.06, 0.09}) {
        for (double distance = 20.5; distance < 26; distance += 1) {
            for (double angle = 10; angle < 40; angle += 7.5) {
                for (double azimuth = 0; azimuth < 360; azimuth += 45) {
                    const Slot slot{distance, angle, azimuth};
                    DockingScene s = comes_in(spin);
                    add_escort(s, slot, Style::precise());
                    s.duration = 200;
                    s.done = [](DockingSim& sim) { return sim.outcome(1).ready >= 0; };
                    const DockingResult r = fly_docking(s);
                    ++flown;
                    if (!(r.drones[0].ready >= 0) || !r.check.clean() ||
                        r.drones[0].count(Reason::CorridorTaken) > 0) {
                        kept_out.push_back(std::to_string(spin) + " rad/s, " + text(slot));
                    }
                }
            }
        }
    }
    INFO("the first of them: " << (kept_out.empty() ? std::string() : kept_out.front()));
    CHECK(kept_out.empty());
    CHECK(flown == 3 * 6 * 4 * 8);
}

TEST_CASE("docking waiting: nor does it keep one in that is to leave", "[docking][room]") {
    int flown = 0;
    std::vector<std::string> kept_in;
    for (const double radius : {8.0, 10.0, 12.0}) {
        for (const double spin : {0.0, 0.05}) {
            for (double beyond = 9.5; beyond < 18; beyond += 0.5) {
                for (double angle = 5; angle < 30; angle += 2.5) {
                    for (const bool loose : {false, true}) {
                        const Slot slot{radius + beyond, angle, 30};
                        DockingScene s = leaves(radius, spin);
                        add_escort(s, slot, loose ? Style::loose() : Style::precise());
                        s.duration = 120;
                        s.done = [](DockingSim& sim) { return sim.outcome(1).released >= 0; };
                        const DockingResult r = fly_docking(s);
                        ++flown;
                        if (!(r.drones[0].released >= 0) || !r.check.clean()) {
                            kept_in.push_back(std::to_string(radius) + " m, " +
                                              std::to_string(spin) + " rad/s, " + text(slot) +
                                              (loose ? ", loose" : ""));
                        }
                    }
                }
            }
        }
    }
    INFO(kept_in.size() << ", the first of them: "
                        << (kept_in.empty() ? std::string() : kept_in.front()));
    CHECK(kept_in.empty());
    CHECK(flown == 3 * 2 * 17 * 10 * 2);
}

TEST_CASE("docking waiting: assign() asked every second does not send a drone to and fro",
          "[docking][assign]") {
    // Weak or late, and two sockets that are about as far: it was sent to the other one with every
    // answer, because only of the one it had was it known that it needs a slower way in.
    struct Pair {
        double acceleration, lag, spin;  // m/s^2, s, rad/s
    };
    const std::vector<Pair> pairs{{1.0, 0, 0.10},    {1.0, 0, 0.12},    {1.0, 0.15, 0.08},
                                  {1.0, 0.3, 0.06},  {1.5, 0.15, 0.14}, {2.0, 0.3, 0.14}};
    const Vec3 beside{0, 1, 0};
    const Vec3 behind{-1, 0, 0};
    for (const Pair& pair : pairs) {
        for (const Vec3& other : {beside, behind}) {
            DockingScene s;
            s.name = "two sockets";
            s.vessels = {docking_ball(10, {0, 0, pair.spin})};
            s.sockets = {socket_on_ball(1, {1, 0, 0}, 10), socket_on_ball(2, other, 10)};
            DroneSpec d = docking_drone(1, {-20, 60, 10});
            d.agent.ability.max_acceleration = pair.acceleration;
            d.agent.ability.max_braking = pair.acceleration;
            d.agent.ability.response_time = pair.lag;
            d.agent.docking.seeking = true;
            s.pilot.thrust_lag = pair.lag;
            s.drones = {d};
            s.duration = 200;
            s.done = [](DockingSim& sim) { return sim.outcome(1).ready >= 0; };
            int changes = 0;
            double next = 0;
            s.watch = [&](DockingSim& sim) {
                if (sim.time() + 1e-9 < next) {
                    return;
                }
                next += 1;
                const Id to = ask_assign(sim).matches[0].socket;
                if (to != sim.agent(1).docking.socket) {
                    ++changes;
                    sim.commit(1, to);
                }
            };
            const DockingResult r = fly_docking(s);
            INFO(pair.acceleration << " m/s^2, " << pair.lag << " s, " << pair.spin
                                   << " rad/s, the other at " << other.x << ' ' << other.y);
            CHECK(r.drones[0].ready >= 0);
            CHECK(changes <= 2);
            CHECK(r.check.clean());
        }
    }
}

TEST_CASE("docking waiting: a drone that was let go and has nowhere to go stays with the owner",
          "[docking]") {
    for (const double spin : {0.0, 0.1}) {
        DockingScene s = leaves(10, spin);
        s.duration = 400;
        double early = 0;
        s.watch = [&early](DockingSim& sim) {
            if (sim.time() < 100) {
                early = sim.centre_distance(1, docking_owner);
            }
        };
        double late = 0;
        double drifts = 0;
        s.done = [&](DockingSim& sim) {
            late = sim.centre_distance(1, docking_owner);
            drifts = length(sim.body(1).velocity - sim.vessel_body(docking_owner).velocity);
            return false;
        };
        const DockingResult r = fly_docking(s);
        INFO(spin << " rad/s: " << early << " m at 100 s, " << late << " m at the end");
        CHECK(r.check.clean());
        CHECK(r.drones[0].released >= 0);
        CHECK(late < 35);
        CHECK(std::fabs(late - early) < 1);
        CHECK(drifts < 0.05);
    }
}

TEST_CASE("docking waiting: a drone that stands still in the corridor says because of whom",
          "[docking]") {
    // Three bystanders with a destination near the axis. The check it goes on by does not let it
    // past them until it has turned round and come back: for up to 18 s it stood there as Valid.
    DockingScene s;
    s.name = "bystanders";
    s.vessels = {docking_ball(8.6, {})};
    Vec3 axis{0.933, -0.194, 0.302};
    axis = axis * (1.0 / length(axis));
    s.sockets = {socket_on_ball(1, axis, 8.6)};
    DroneSpec d = docking_drone(1, {49.24, -37.08, 30.67});
    d.agent.docking = {1, DockingCommand::Approach};
    s.drones = {d};
    const std::vector<Vec3> places{{47.39, 3.58, 19.68}, {18.37, 9.59, 5.68}, {45.02, -7.81, 11}};
    Id id = escort_id;
    for (const Vec3& place : places) {
        DroneSpec bystander = docking_drone(id, place);
        bystander.agent.control_point = {};
        bystander.agent.has_destination = true;
        bystander.agent.destination = place;
        s.drones.push_back(bystander);
        ++id;
    }
    s.duration = 600;
    double since = -1;
    double longest = 0;
    double unsaid = 0;
    s.watch = [&](DockingSim& sim) {
        for (std::size_t k = 0; k < places.size(); ++k) {
            sim.agent(escort_id + static_cast<Id>(k)).destination =
                    places[k] + Vec3{3, 0, 0} * sim.time();
        }
        const flightweave::Guidance& order = sim.order(1);
        const Vec3 moves = sim.body(1).velocity - sim.vessel_body(docking_owner).velocity;
        const bool stands = order.phase == flightweave::Phase::FinalApproach &&
                            sim.shoe(1, 1).depth > 0.5 && length(moves) < 0.05;
        if (!stands) {
            since = -1;
            return;
        }
        since = since < 0 ? sim.time() : since;
        longest = std::max(longest, sim.time() - since);
        const bool said = order.status == flightweave::Status::Waiting &&
                          order.reason == Reason::OwnerCrowded &&
                          order.limiting_kind == Entity::Agent;
        if (!said) {
            unsaid = std::max(unsaid, sim.time() - since);
        }
    };
    s.done = [](DockingSim& sim) { return sim.outcome(1).ready >= 0; };
    const DockingResult r = fly_docking(s);
    INFO(longest << " s it stood still, " << unsaid << " s of them without a word");
    CHECK(r.check.clean());
    CHECK(unsaid < 1.0);
}
