// What the scenes are written with: shared by docking_scenes.cpp and docking_trials.cpp, and by
// nobody else.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "flightweave_host/docking_scenes.h"

namespace fwhost::scene_tools {

using flightweave::Agent;
using flightweave::DockingCommand;
using flightweave::Entity;
using flightweave::FlightState;
using flightweave::OrderKind;
using flightweave::Phase;
using flightweave::Quat;
using flightweave::Reason;
using flightweave::Socket;
using flightweave::SocketState;
using flightweave::cross;
using flightweave::dot;
using flightweave::length;
using flightweave::rotate;

using Failures = std::vector<Failure>;

inline std::string num(double v, int digits = 2) {
    char text[48];
    std::snprintf(text, sizeof text, "%.*f", digits, v);
    return text;
}

inline void must(Failures& f, bool holds, const std::string& what) {
    if (!holds) f.push_back({"scene", what});
}

inline Vec3 unit(Vec3 v) { return v * (1.0 / length(v)); }

// The attitude that points the body's +z along `d`.
inline Quat z_along(Vec3 d) {
    const Vec3 z{0, 0, 1};
    const Vec3 n = unit(d);
    const Vec3 axis = cross(z, n);
    const double s = length(axis);
    if (s < 1e-9) return n.z > 0 ? Quat{} : Quat{0, 1, 0, 0};
    return rotation(axis * (std::atan2(s, n.z) / s));
}

inline DroneSpec committed(DroneSpec d, Id socket) {
    d.agent.docking.socket = socket;
    d.agent.docking.command = DockingCommand::Approach;
    return d;
}

inline DroneSpec latched_drone(Id id, Id socket, DockingCommand command = DockingCommand::None) {
    DroneSpec d = docking_drone(id, {});
    d.agent.state = FlightState::Excluded;
    d.agent.docking.socket = socket;
    d.agent.docking.command = command;
    return d;
}

inline void declare_latency(DockingScene& s, int ticks) {
    s.latency = ticks;
    for (DroneSpec& d : s.drones) {
        d.agent.ability.command_latency =
            static_cast<double>(ticks) / static_cast<double>(s.coordination_hz);
    }
}

inline flightweave::Group escort(Id id, Id vessel) {
    flightweave::Group g;
    g.id = id;
    g.mode = flightweave::GroupMode::Formation;
    g.frame.anchor_kind = Entity::Contact;
    g.frame.anchor = vessel;
    g.style = flightweave::Style::precise();
    return g;
}

inline void on_slot(DroneSpec& d, Id group, Vec3 slot) {
    d.agent.group = group;
    d.agent.has_slot = true;
    d.agent.slot = slot;
}

inline bool in_corridor(const DockingSim& sim, Id drone) {
    return sim.order(drone).kind == OrderKind::Approach;
}
inline bool ready(const DockingSim& sim, Id drone) {
    return sim.order(drone).phase == Phase::ReadyToLatch;
}
// At the staging point the library chooses, to within half a metre and off the axis likewise.
inline bool at_staging(DockingSim& sim, Id drone) {
    const DroneSpec& d = sim.scene().drones[sim.drone(drone)];
    const Socket& s = *sim.socket(sim.agent(drone).docking.socket);
    const flightweave::Config& config = sim.scene().config;
    const double out = keep_out(sim.scene(), s, d) - config.safety.min_surface_gap -
                       config.safety.tracking_tolerance + config.docking.staging_gap;
    const Vec3 seat = s.position - rotate(s.orientation, d.agent.control_point);
    const double b = dot(seat, s.axis);
    const double station = std::sqrt(b * b - dot(seat, seat) + out * out) - b;
    const ShoeError e = sim.shoe(drone, s.id);
    return std::abs(e.depth - station) < 0.5 && e.side < 0.5;
}
inline bool is_latched(DockingSim& sim, Id drone) {
    return sim.agent(drone).state == FlightState::Excluded;
}
// The shoe has come to within `depth` of the socket it is sent to, on the way in.
inline bool as_deep_as(DockingSim& sim, Id drone, double depth) {
    return in_corridor(sim, drone) &&
           sim.shoe(drone, sim.agent(drone).docking.socket).depth <= depth;
}

inline void must_get_ready(Failures& f, const DockingResult& r, Id drone, double within) {
    const DroneOutcome* d = r.find(drone);
    must(f, d->ready >= 0 && d->ready <= within,
         std::to_string(drone) + " gets ready within " + num(within, 0) + " s, not " +
             num(d->ready));
}
inline void must_stay_out(Failures& f, const DockingResult& r, Id drone, Reason why, double keep) {
    const DroneOutcome* d = r.find(drone);
    must(f, d->entries == 0, std::to_string(drone) + " is never let in");
    must(f, d->count(why) > 0, std::to_string(drone) + " is told " + describe(why));
    must(f, d->reason == why, std::to_string(drone) + " is still told so at the end, not " +
                                  describe(d->reason));
    must(f, d->nearest_vessel >= keep - 1e-6,
         std::to_string(drone) + " stays outside " + num(keep) + " m, not " +
             num(d->nearest_vessel));
}

inline DockingScene one_vessel(std::string name, std::string what, VesselSpec vessel) {
    DockingScene s;
    s.name = std::move(name);
    s.what = std::move(what);
    s.vessels.push_back(std::move(vessel));
    s.latch_after = never;
    return s;
}

inline CaseReport judge(const DockingScene& scene, const DockingResult& r) {
    CaseReport c;
    c.name = scene.name;
    c.text = format_docking(r);
    if (r.refused) {
        c.failures.push_back({"library", std::string("not flown: ") + describe(r.problem)});
        return c;
    }
    c.failures = r.failures;
    if (!r.check.clean()) {
        c.failures.push_back({"checker", std::to_string(r.check.violations()) + " violations: " +
                                             r.check.first.front().text});
    }
    return c;
}

inline CaseReport fly(const DockingScene& scene) { return judge(scene, fly_docking(scene)); }

// One line of the report for something the brief asks for, and a failure if it is not so.
inline void require(CaseReport& c, bool holds, const std::string& what) {
    c.text += (holds ? "  ok    " : "  FAIL  ") + what + "\n";
    if (!holds) c.failures.push_back({"brief", what});
}

// Several flights as one case.
inline CaseReport fly_all(const std::string& name, const std::vector<DockingScene>& scenes) {
    CaseReport all;
    all.name = name;
    for (const DockingScene& s : scenes) {
        CaseReport one = fly(s);
        all.text += one.text;
        for (Failure& f : one.failures) {
            all.failures.push_back({f.check, s.name + ": " + f.detail});
        }
    }
    return all;
}

inline CaseReport cut_everywhere(const DockingScene& scene, Id drone, int stride = 1,
                          CutOffReport* out = nullptr) {
    CoreCoordinator core(scene.config, docking_limits(scene));
    core.enable_debug();
    const CutOffReport cuts = cut_off_everywhere(scene, core, drone, 15.0, stride);
    if (out != nullptr) *out = cuts;
    CaseReport c = judge(scene, cuts.flight);
    char line[256];
    std::snprintf(line, sizeof line,
                  "  orders cut at %llu ticks: %llu broke a rule, %llu left the funnel, %llu "
                  "touched; least room %.4f m, hulls %.3f m, longest inside %.2f s\n",
                  static_cast<unsigned long long>(cuts.cuts),
                  static_cast<unsigned long long>(cuts.broken),
                  static_cast<unsigned long long>(cuts.left_funnel),
                  static_cast<unsigned long long>(cuts.touched), cuts.least_room, cuts.least_hull,
                  cuts.longest_inside);
    c.text += line;
    if (!cuts.flight.refused && cuts.cuts == 0) {
        c.failures.push_back({"cut-offs", "there was no order to cut off"});
    }
    if (cuts.broken > 0) {
        c.failures.push_back({"cut-offs", std::to_string(cuts.broken) + " of " +
                                              std::to_string(cuts.cuts) + ", the first at " +
                                              num(cuts.worst_time) + " s: " +
                                              cuts.worst.first.front().text});
    }
    return c;
}

}  // namespace fwhost::scene_tools
