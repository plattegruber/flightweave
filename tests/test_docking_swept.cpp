// A drone in a socket or in its corridor, and a body on a straight, constant course that nobody
// guides and that comes over it. Every flight here once ended nearer than it may, most of them in
// contact: the drone started out, found that its way out led in front of the body, turned round and
// waited in the socket until it was hit. Outside the corridor it could have gone round.
#include <cmath>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "flightweave_host/docking_scenes.h"

using namespace fwhost;
using flightweave::DockingCommand;
using flightweave::Quat;
using flightweave::Socket;

namespace {

VesselSpec comes(double radius, Vec3 position, Vec3 velocity) {
    VesselSpec v = docking_ball(radius, {}, velocity);
    v.id = 200;
    v.start.position = position;
    return v;
}

HostStep call_back(double at) {
    return {"called back",
            [at](DockingSim& sim) { return sim.time() >= at - 1e-9; },
            [](DockingSim& sim) { sim.agent(1).docking.command = DockingCommand::Withdraw; }};
}

// The approach of B01, which never latches, and a ball.
struct Passing {
    const char* name;
    double spin;       // rad/s
    double acceleration, braking;
    double radius;
    Vec3 from;         // m
    Vec3 velocity;     // m/s; the owner has (3, 0, 0)
    double call_back;  // s; never
    double duration;   // s
};

void flies_clear(const DockingScene& scene) {
    const DockingResult r = fly_docking(scene);
    INFO(format_docking(r));
    CHECK(r.check.clean());
    CHECK(r.check.broken(DockingRule::Hull) == 0);
    CHECK(r.check.min_vessel_gap >= 1.0);
    CHECK(r.drones[0].entered >= 0);
}

DockingScene scene_of(const Passing& p) {
    DockingScene s = scene_b01_approach({0, 0, p.spin});
    s.name = p.name;
    s.drones[0].agent.ability.max_acceleration = p.acceleration;
    s.drones[0].agent.ability.max_braking = p.braking;
    s.vessels.push_back(comes(p.radius, p.from, p.velocity));
    if (p.call_back < never) {
        s.scripts = {{call_back(p.call_back)}};
    }
    s.latch_after = never;
    s.duration = p.duration;
    s.done = {};
    s.expect = {};
    return s;
}

const std::vector<Passing>& passings() {
    static const std::vector<Passing> all{
            // Without the call-back it left in time. With it: hull against hull, 1.73 m deep.
            {"called back in front of a ball", 0.10, 2, 2, 5, {-308, 36, 55}, {9, -1, -1}, 41, 79},
            // Brakes three times as hard as it accelerates, and stood 4 m off the socket: 1.37 m
            // deep.
            {"a weak drone, not called back", 0, 1, 3, 4, {63, 239, -44}, {2, -5.5, 1}, never, 63},
            {"a weak drone, 0.36 m deep", 0, 1, 2.5, 4, {73, 186, 186}, {2, -3.5, -3.5}, never, 76},
            {"a weak drone, 0.15 m left", 0, 1, 3, 2, {107, -207, -177}, {1.5, 3.5, 3}, never, 80},
            {"called back, 0.67 m left", 0.10, 2, 2, 3, {-91, -44, 27}, {5, 0.5, -0.5}, 45, 79},
            {"turning fast, called back", 0.23, 2, 2, 5, {69, -41, 255}, {2, 0.5, -5}, 49, 76},
    };
    return all;
}

// The same with an owner of any size that is turned, and turns, any way, and has a second socket.
struct Tumbling {
    const char* name;
    double owner_radius;
    Vec3 owner_velocity, owner_spin;
    Quat owner_orientation;  // to be normalised, like the axes and the other orientation
    Vec3 axis;
    Quat socket_orientation;
    double approach_speed;
    Vec3 second_axis;  // of a socket nobody goes to
    Vec3 drone_from;
    double acceleration, braking;
    double radius;
    Vec3 from, velocity;
    double call_back, commit_again;  // s
    double lag;                      // s, of the thrust, and declared
    int latency;                     // coordination periods, of the orders
};

Quat unit_quat(Quat q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

DockingScene scene_of(const Tumbling& t) {
    DockingScene s;
    s.name = t.name;
    s.vessels = {docking_ball(t.owner_radius, t.owner_spin, t.owner_velocity)};
    s.vessels[0].start.orientation = unit_quat(t.owner_orientation);
    s.vessels.push_back(comes(t.radius, t.from, t.velocity));
    Socket socket = socket_on_ball(1, t.axis, t.owner_radius);
    socket.orientation = unit_quat(t.socket_orientation);
    socket.approach_speed = t.approach_speed;
    s.sockets = {socket, socket_on_ball(2, t.second_axis, t.owner_radius)};
    DroneSpec d = docking_drone(1, t.drone_from, t.owner_velocity);
    d.agent.ability.max_speed = 6;
    d.agent.ability.max_acceleration = t.acceleration;
    d.agent.ability.max_braking = t.braking;
    d.agent.docking = {1, DockingCommand::Approach};
    if (t.call_back < never) {
        s.scripts = {{call_back(t.call_back)}};
    }
    if (t.commit_again < never) {
        const double at = t.commit_again;
        s.scripts[0].push_back({"sent in again",
                                [at](DockingSim& sim) { return sim.time() >= at; },
                                [](DockingSim& sim) { sim.commit(1, 1); }});
    }
    d.agent.ability.response_time = t.lag;
    d.agent.ability.command_latency = t.latency * 0.05;
    s.drones.push_back(d);
    s.pilot.thrust_lag = t.lag;
    s.latency = t.latency;
    s.latch_after = never;
    s.duration = 110;
    return s;
}

const std::vector<Tumbling>& tumblings() {
    static const std::vector<Tumbling> all{
            {"never called back, 1.77 m deep",
             8.64, {-0.95, -1.88, 0}, {},
             {0.377, 0.497, -0.41, 0.665},
             {0.229, 0.681, -0.696}, {0.856, 0.39, 0.02, -0.338}, 0.71, {-0.155, -0.837, 0.524},
             {-32.36, 13.58, -6.11}, 2.49, 4.81,
             2.97, {-210.56, 90.19, 222.37}, {3.1, -3.615, -4.649},
             never, never, 0, 0},
            // It closed the way out, slowly, long before it was at the socket.
            {"never called back, slowly overtaken, 0.47 m deep",
             6.81, {-0.67, -1.98, -0.9}, {-0.0161, 0.0406, 0.0279},
             {0.949, -0.044, -0.015, -0.313},
             {0.344, -0.77, 0.537}, {0.279, -0.174, -0.859, -0.391}, 0.5, {-0.462, 0.541, -0.702},
             {-8.83, -12.13, 12.57}, 1.46, 4.23,
             3.07, {61.97, -2.42, -46.21}, {-1.603, -1.806, -0.338},
             never, never, 0.183, 0},
            // It must go one way, not to and fro between out and in until the ball is there.
            {"never called back, out and in again, 0.92 m left",
             6.95, {-0.03, 0.23, -0.06}, {-0.0098, 0.0008, -0.0145},
             {0.987, -0.08, -0.106, -0.095},
             {-0.604, -0.74, 0.294}, {0.592, -0.664, 0.454, -0.05}, 0.88, {0.669, 0.731, -0.139},
             {-18.5, -16.59, 1.8}, 1.2, 4.76,
             4.75, {-52.34, -17.18, 48.4}, {0.766, 0.7, -1.116},
             never, never, 0, 2},
            // Half way out, with the ball behind it, the way was worth 1 cm less than to set out.
            {"never called back, turned round half way out, 1.89 m deep",
             7.74, {1.88, 0.94, 0.16}, {-0.0235, 0.0642, -0.0172},
             {1, 0.001, -0.008, -0.017},
             {0.644, -0.765, 0.004}, {0.667, -0.661, -0.255, 0.23}, 0.5, {-0.742, 0.574, -0.347},
             {15.65, -27.34, -3.46}, 2.36, 6.1,
             3.07, {-1.95, -27.68, 44.05}, {1.983, 1.143, -0.382},
             never, never, 0, 2},
            {"called back for two and a half seconds, 3.49 m deep",
             8.79, {-0.19, 0.23, 0.75}, {-0.1054, 0.0106, -0.0353},
             {0.347, 0.056, -0.559, -0.751},
             {-0.6, 0.242, -0.762}, {0.369, -0.243, 0.244, -0.863}, 0.5, {0.681, -0.571, 0.458},
             {20.57, -6.2, -11.04}, 2.68, 10.2,
             3.5, {283.83, 142.96, 115.62}, {-5.382, -2.533, -1.607},
             41.5, 44.1, 0, 0},
            {"called back, 0.64 m deep",
             6.12, {0.48, -0.44, -1.48}, {-0.0387, -0.0124, 0.0787},
             {0.728, -0.166, 0.665, 0.02},
             {-0.945, -0.297, -0.135}, {0.299, 0.498, 0.43, 0.692}, 0.5, {0.794, 0.552, -0.252},
             {0.9, -1.36, 26.04}, 2, 2,
             4.78, {144.4, -67.25, -139.62}, {-2.538, 0.738, 1.57},
             37.4, never, 0, 0},
    };
    return all;
}

}  // namespace

TEST_CASE("docking swept: a drone at the socket of B01 gets out of the way of a ball",
          "[docking][safety]") {
    for (const Passing& p : passings()) {
        flies_clear(scene_of(p));
    }
}

TEST_CASE("docking swept: so it does at an owner that is turned any way", "[docking][safety]") {
    for (const Tumbling& t : tumblings()) {
        flies_clear(scene_of(t));
    }
}

// Outside the corridor it can go round a body nobody guides, and that counts for a way out. It does
// not count for the guided agents on it: in this crowd two came to 0.58 m of each other by that.
TEST_CASE("docking swept: a way out is judged by all the guided agents on it",
          "[docking][safety]") {
    const DockingResult r = fly_docking(scene_crowd(720357));
    INFO(format_docking(r));
    CHECK(r.check.clean());
    CHECK(r.check.min_agent_gap >= 1.5);
}
