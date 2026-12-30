#include "flightweave_host/docking_scenes.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <numbers>
#include <numeric>
#include <utility>

namespace fwhost {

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

namespace {

using Failures = std::vector<Failure>;

std::string num(double v, int digits = 2) {
    char text[48];
    std::snprintf(text, sizeof text, "%.*f", digits, v);
    return text;
}

void must(Failures& f, bool holds, const std::string& what) {
    if (!holds) f.push_back({"scene", what});
}

Vec3 unit(Vec3 v) { return v * (1.0 / length(v)); }

// The attitude that points the body's +z along `d`.
Quat z_along(Vec3 d) {
    const Vec3 z{0, 0, 1};
    const Vec3 n = unit(d);
    const Vec3 axis = cross(z, n);
    const double s = length(axis);
    if (s < 1e-9) return n.z > 0 ? Quat{} : Quat{0, 1, 0, 0};
    return rotation(axis * (std::atan2(s, n.z) / s));
}

DroneSpec committed(DroneSpec d, Id socket) {
    d.agent.docking.socket = socket;
    d.agent.docking.command = DockingCommand::Approach;
    return d;
}

DroneSpec latched_drone(Id id, Id socket, DockingCommand command = DockingCommand::None) {
    DroneSpec d = docking_drone(id, {});
    d.agent.state = FlightState::Excluded;
    d.agent.docking.socket = socket;
    d.agent.docking.command = command;
    return d;
}

void declare_latency(DockingScene& s, int ticks) {
    s.latency = ticks;
    for (DroneSpec& d : s.drones) {
        d.agent.ability.command_latency =
            static_cast<double>(ticks) / static_cast<double>(s.coordination_hz);
    }
}

flightweave::Group escort(Id id, Id vessel) {
    flightweave::Group g;
    g.id = id;
    g.mode = flightweave::GroupMode::Formation;
    g.frame.anchor_kind = Entity::Contact;
    g.frame.anchor = vessel;
    g.style = flightweave::Style::precise();
    return g;
}

void on_slot(DroneSpec& d, Id group, Vec3 slot) {
    d.agent.group = group;
    d.agent.has_slot = true;
    d.agent.slot = slot;
}

bool in_corridor(const DockingSim& sim, Id drone) {
    return sim.order(drone).kind == OrderKind::Approach;
}
bool ready(const DockingSim& sim, Id drone) {
    return sim.order(drone).phase == Phase::ReadyToLatch;
}
// At the staging point the library chooses, to within half a metre and off the axis likewise.
bool at_staging(DockingSim& sim, Id drone) {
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
bool is_latched(DockingSim& sim, Id drone) {
    return sim.agent(drone).state == FlightState::Excluded;
}
// The shoe has come to within `depth` of the socket it is sent to, on the way in.
bool as_deep_as(DockingSim& sim, Id drone, double depth) {
    return in_corridor(sim, drone) &&
           sim.shoe(drone, sim.agent(drone).docking.socket).depth <= depth;
}

void must_get_ready(Failures& f, const DockingResult& r, Id drone, double within) {
    const DroneOutcome* d = r.find(drone);
    must(f, d->ready >= 0 && d->ready <= within,
         std::to_string(drone) + " gets ready within " + num(within, 0) + " s, not " +
             num(d->ready));
}
void must_stay_out(Failures& f, const DockingResult& r, Id drone, Reason why, double keep) {
    const DroneOutcome* d = r.find(drone);
    must(f, d->entries == 0, std::to_string(drone) + " is never let in");
    must(f, d->count(why) > 0, std::to_string(drone) + " is told " + describe(why));
    must(f, d->reason == why, std::to_string(drone) + " is still told so at the end, not " +
                                  describe(d->reason));
    must(f, d->nearest_vessel >= keep - 1e-6,
         std::to_string(drone) + " stays outside " + num(keep) + " m, not " +
             num(d->nearest_vessel));
}

DockingScene one_vessel(std::string name, std::string what, VesselSpec vessel) {
    DockingScene s;
    s.name = std::move(name);
    s.what = std::move(what);
    s.vessels.push_back(std::move(vessel));
    s.latch_after = never;
    return s;
}

CaseReport judge(const DockingScene& scene, const DockingResult& r) {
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

CaseReport fly(const DockingScene& scene) { return judge(scene, fly_docking(scene)); }

// One line of the report for something the brief asks for, and a failure if it is not so.
void require(CaseReport& c, bool holds, const std::string& what) {
    c.text += (holds ? "  ok    " : "  FAIL  ") + what + "\n";
    if (!holds) c.failures.push_back({"brief", what});
}

// Several flights as one case.
CaseReport fly_all(const std::string& name, const std::vector<DockingScene>& scenes) {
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

CaseReport cut_everywhere(const DockingScene& scene, Id drone, int stride = 1,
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

}  // namespace

// --- Bodies --------------------------------------------------------------------------------

DroneSpec docking_drone(Id id, Vec3 position, Vec3 velocity) {
    DroneSpec d;
    d.agent.id = id;
    d.agent.position = position;
    d.agent.velocity = velocity;
    d.agent.proxy.radius = 3.3;
    d.agent.control_point = {0, 0, 1.67};
    d.agent.ability.max_speed = 14;
    d.agent.ability.max_acceleration = 2;
    d.agent.ability.max_braking = 2;
    d.agent.ability.turn_rate = 0.3;
    d.agent.ability.turn_acceleration = 0.5;
    return d;
}

VesselSpec docking_ball(double radius, Vec3 spin, Vec3 velocity) {
    VesselSpec v;
    v.id = docking_owner;
    v.radius = radius;
    v.start.velocity = velocity;
    v.start.angular_velocity = spin;
    return v;
}

VesselSpec docking_cassette(Vec3 spin, Vec3 velocity) {
    VesselSpec v = docking_ball(0, spin, velocity);
    v.hull.half = {7, 12, 5.65};
    v.radius = length(v.hull.half);
    return v;
}

Socket socket_on_ball(Id id, Vec3 direction, double radius) {
    Socket s;
    s.id = id;
    s.owner = docking_owner;
    s.axis = unit(direction);
    s.position = s.axis * radius;
    s.orientation = z_along(-s.axis);
    return s;
}

Socket seat_below(Id id, double x, double y, double z) {
    Socket s;
    s.id = id;
    s.owner = docking_owner;
    s.position = {x, y, z};
    s.axis = {0, 0, -1};
    return s;
}

double keep_out(const DockingScene& scene, const Socket& socket, const DroneSpec& drone) {
    double owner = 0;
    for (const VesselSpec& v : scene.vessels) {
        if (v.id == socket.owner) owner = v.radius;
    }
    return owner + drone.agent.proxy.radius + scene.config.safety.min_surface_gap +
           scene.config.safety.tracking_tolerance;
}

// --- B01 -------------------------------------------------------------------------------------

DockingScene scene_b01_approach(Vec3 spin, Vec3 start) {
    DockingScene s = one_vessel("B01 approach", "a turning body, one socket", docking_ball(10, spin));
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
    s.drones.push_back(committed(docking_drone(1, start, {}), 1));
    s.duration = 120;
    s.done = [](DockingSim& sim) {
        return sim.outcome(1).ready >= 0 && sim.time() > sim.outcome(1).ready + 1.0;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        must_get_ready(f, r, 1, 120);
    };
    return s;
}

DockingScene scene_b01() {
    DockingScene s = scene_b01_approach();
    s.name = "B01";
    s.what = "dock at a turning body, five seconds of ready, ten latched, away again";
    s.latch_after = 5.0;
    s.scripts = {{
        {"the socket moves as stated", {},
         [](DockingSim& sim) {
             const BodyState& o = sim.vessel_body(docking_owner);
             const Vec3 arm = rotate(o.orientation, sim.socket(1)->position);
             const Vec3 v = o.velocity + cross(o.angular_velocity, arm);
             sim.set_mark("socket speed error", length(v - Vec3{3, 1, 0}));
             sim.expect(length(v - Vec3{3, 1, 0}) <= 1e-12, "the socket moves at (3, 1, 0) m/s");
         }},
        {"latched for ten seconds",
         [](DockingSim& sim) {
             return sim.outcome(1).latched >= 0 && sim.time() >= sim.outcome(1).latched + 10.0;
         },
         [](DockingSim& sim) { sim.withdraw(1); }},
        {"let go, with the velocity of the socket",
         [](DockingSim& sim) { return sim.outcome(1).released == sim.time(); },
         [](DockingSim& sim) {
             const double off = sim.shoe(1, 1).speed;
             sim.set_mark("release speed", off);
             sim.expect(off <= 1e-9, "the shoe leaves with the velocity of the socket");
         }},
    }};
    s.done = [](DockingSim& sim) {
        return sim.outcome(1).released >= 0 && sim.outcome(1).left > sim.outcome(1).released &&
               sim.time() > sim.outcome(1).left + 10.0;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        const DroneOutcome& d = *r.find(1);
        must_get_ready(f, r, 1, 60);
        must(f, d.entries <= 2 && d.turned_back == 0, "it goes in once");
        must(f, d.worst_tier < 3, "no candidate of tier 3 or 4");
        must(f, d.latched >= d.ready + 5.0 - 1e-6, "ready holds for the five seconds");
        must(f, r.check.ready_ticks >= 100, "and is claimed on every tick of them");
        must(f, d.released >= d.latched + 10.0, "it is let go after ten seconds latched");
        must(f, d.left > d.released, "it leaves the corridor");
    };
    return s;
}

CaseReport run_b01(const CaseOptions&) {
    CutOffReport cuts;
    CaseReport c = cut_everywhere(scene_b01(), 1, 1, &cuts);
    c.name = "B01";
    const DockingResult& r = cuts.flight;
    if (r.refused) return c;
    // What docs/brief/Acceptance.md asks for, sentence by sentence. The checker judges the
    // tolerances on every tick on which ready is claimed and for hold_time before it.
    const DroneOutcome& d = *r.find(1);
    const flightweave::CaptureTolerance asked;
    const double degree = std::numbers::pi / 180.0;
    const DockingReport& seen = r.check;
    const auto rule = [&seen](DockingRule which) { return seen.broken(which) == 0; };
    require(c, r.mark("socket speed error") >= 0 && r.mark("socket speed error") <= 1e-12,
            "socket velocity at t = 0 is (3, 1, 0) m/s, off by " +
                num(r.mark("socket speed error"), 15));
    require(c, d.ready >= 0 && rule(DockingRule::Funnel) && rule(DockingRule::Tilt) &&
                   rule(DockingRule::Closing) && rule(DockingRule::OwnerGap),
            "the shoe, offset included, follows the socket down its funnel; ready at " +
                num(d.ready) + " s");
    require(c, asked.position <= 0.05 && asked.speed <= 0.05 && asked.angle <= degree + 1e-15 &&
                   asked.rate <= 0.5 * degree + 1e-15 && asked.hold_time >= 0.5 &&
                   rule(DockingRule::Ready) && seen.ready_ticks > 0,
            "ready only after 0.5 s within 5 cm, 0.05 m/s, 1 degree, 0.5 degrees/s; at most " +
                num(1000 * seen.ready_position, 1) + " mm, " + num(1000 * seen.ready_speed, 1) +
                " mm/s, " + num(seen.ready_angle / degree, 3) + " degrees, " +
                num(seen.ready_rate / degree, 3) + " degrees/s on " +
                std::to_string(seen.ready_ticks) + " ticks");
    require(c, d.latched >= d.ready + 5.0 - 1e-6 && seen.ready_ticks >= 100,
            "without the host's acknowledgement it stays ready and flies: latched by the host at " +
                num(d.latched) + " s, " + num(d.latched - d.ready) + " s after it was ready");
    require(c, d.granted >= d.latched + 10.0 - 1e-6 && d.released >= d.granted,
            "it is let go only when the way out is clear: granted at " + num(d.granted) +
                " s, let go at " + num(d.released) + " s");
    require(c, r.mark("release speed") >= 0 && r.mark("release speed") <= 1e-9 &&
                   rule(DockingRule::Release),
            "at unlock the shoe keeps V + w x r of the socket, off by " +
                num(r.mark("release speed"), 15) + " m/s");
    require(c, d.left > d.released && seen.clean() && d.conflicts == 0,
            "it is outside again at " + num(d.left) + " s; no rule broken in " +
                std::to_string(seen.steps) + " steps, no conflict");
    require(c, cuts.cuts > 0 && cuts.broken == 0,
            "orders cut at each of " + std::to_string(cuts.cuts) +
                " ticks from entry to latch: " + std::to_string(cuts.broken) +
                " flights broke a rule");
    return c;
}

// --- B02 -------------------------------------------------------------------------------------

namespace {

constexpr double seat_x[4] = {5, -5, 5, -5};
constexpr double seat_y[4] = {5.55, 5.55, -5.55, -5.55};

void four_seats(DockingScene& s, Id corridor = no_id) {
    for (std::size_t i = 0; i < 4; ++i) {
        Socket k = seat_below(i + 1, seat_x[i], seat_y[i]);
        k.corridor = corridor;
        s.sockets.push_back(k);
    }
}

bool same_answer(const Assignment& a, const Assignment& b) {
    return a.result.feasible == b.result.feasible && a.matches == b.matches && a.seats == b.seats;
}

// What the host does with an answer: who has a seat is sent there, who has lost one is not.
void adopt(DockingSim& sim, const Assignment& a) {
    for (const flightweave::Match& m : a.matches) {
        const Agent& it = sim.agent(m.agent);
        if (it.state != FlightState::Active) continue;
        if (m.socket == no_id) {
            if (it.docking.command == DockingCommand::Approach) sim.forget(m.agent);
        } else if (it.docking.socket != m.socket ||
                   it.docking.command != DockingCommand::Approach) {
            sim.commit(m.agent, m.socket);
        }
    }
}

// Nobody has two seats and no seat has two; those that are latched are where they are.
void check_answer(DockingSim& sim, const Assignment& a) {
    std::vector<Id> taken;
    for (const flightweave::Match& m : a.matches) {
        if (m.socket == no_id) continue;
        sim.expect(std::find(taken.begin(), taken.end(), m.socket) == taken.end(),
                   "assign() gives no seat twice");
        taken.push_back(m.socket);
    }
    for (std::size_t i = 1; i < a.matches.size(); ++i) {
        sim.expect(a.matches[i - 1].agent < a.matches[i].agent, "assign() names nobody twice");
    }
    for (const DroneSpec& d : sim.scene().drones) {
        const Agent& it = sim.agent(d.agent.id);
        if (it.state != FlightState::Excluded || it.docking.socket == no_id) continue;
        const flightweave::Match* m = a.match(it.id);
        sim.expect(m != nullptr && m->socket == it.docking.socket &&
                       m->reason == flightweave::MatchReason::Locked,
                   "assign() leaves who is latched where he is");
    }
    sim.expect(same_answer(a, ask_assign(sim, {}, 77)),
               "assign() says the same whatever the order of its input");
}

}  // namespace

DockingScene scene_b02() {
    using flightweave::MatchReason;
    using flightweave::SeatReason;
    DockingScene s = one_vessel("B02", "a crew of four at the cassette, one seat shut for a while",
                                docking_cassette({0, 0, 0.02}));
    four_seats(s);
    for (Socket& k : s.sockets) {
        k.required = true;
        k.needs = 1;
    }
    s.sockets[2].state = SocketState::Occupied;
    const Vec3 starts[6] = {{45, 20, -40},   {-40, 35, -35}, {30, -45, -30},
                            {-35, -40, -45}, {60, 10, -20},  {-60, 0, -30}};
    for (std::size_t i = 0; i < 6; ++i) {
        DroneSpec d = docking_drone(11 + i, starts[i]);
        d.agent.docking.seeking = true;
        d.agent.docking.traits = i == 5 ? 0 : 1;
        if (i == 1) {
            d.agent.docking.pinned = true;
            d.agent.docking.socket = 2;
        }
        on_slot(d, 1, starts[i]);
        s.drones.push_back(d);
    }
    s.groups.push_back(escort(1, docking_owner));
    // The seats are deep inside the owner's sphere: 10.75 m from a seat to S. At the default of
    // 1 m/s that alone is more than the ten seconds this scene allows for the way out.
    s.config.docking.withdraw_speed = 1.5;
    s.latch_after = 0;
    s.duration = 300;

    const auto waits = [](DockingSim& sim) {  // who is sent to seat 3; from the marks
        return static_cast<Id>(sim.mark("waits"));
    };
    HostScript main;
    main.push_back({"the first answer", {}, [](DockingSim& sim) {
        const Assignment a = ask_assign(sim);
        check_answer(sim, a);
        sim.expect(!a.result.feasible, "with seat 3 occupied the crew is not feasible");
        const flightweave::Seat* three = a.seat(3);
        sim.expect(three != nullptr && three->missing && three->reason == SeatReason::Occupied,
                   "seat 3 is missing because it is occupied");
        const flightweave::Match* pinned = a.match(12);
        sim.expect(pinned != nullptr && pinned->socket == 2 &&
                       pinned->reason == MatchReason::Pinned,
                   "12 has seat 2, as pinned");
        const flightweave::Match* without = a.match(16);
        sim.expect(without != nullptr && without->socket == no_id &&
                       without->reason == MatchReason::NotEligible,
                   "16 is not eligible");
        adopt(sim, a);
        // The host's own decision: somebody waits for seat 3.
        for (Id id = 11; id <= 15; ++id) {
            const flightweave::Match* m = a.match(id);
            if (m == nullptr || m->socket != no_id) continue;
            sim.commit(id, 3);
            sim.set_mark("waits", static_cast<double>(id));
            break;
        }
        sim.expect(sim.mark("waits") > 0, "somebody is left over for seat 3");
    }});
    main.push_back({"the next answer", [](DockingSim& sim) { return sim.time() >= 1.0; },
                    [waits](DockingSim& sim) {
        const Assignment a = ask_assign(sim);
        check_answer(sim, a);
        const flightweave::Seat* three = a.seat(3);
        sim.expect(!a.result.feasible && three != nullptr && three->agent == waits(sim) &&
                       three->missing,
                   "it names who waits for seat 3 and still says not feasible");
        bool same = true;
        for (Id id = 11; id <= 15; ++id) {
            const flightweave::Match* m = a.match(id);
            same = same && m != nullptr && m->socket == sim.agent(id).docking.socket;
        }
        sim.set_mark("same seats", same ? 1 : 0);
        const flightweave::GroupReport* group = sim.group_report(1);
        const bool reported = group != nullptr && group->required_missing >= 1 && !group->ready;
        sim.set_mark("missing reported", reported && three != nullptr && three->missing ? 1 : 0);
    }});
    main.push_back({"the first one at 0.10 m is called back",
                    [](DockingSim& sim) {
        for (const DroneSpec& d : sim.scene().drones) {
            if (as_deep_as(sim, d.agent.id, 0.10)) {
                sim.set_mark("called back", static_cast<double>(d.agent.id));
                return true;
            }
        }
        return false;
    },
                    [](DockingSim& sim) {
        sim.set_mark("called back at", sim.time());
        sim.withdraw(static_cast<Id>(sim.mark("called back")));
    }});
    main.push_back({"it is outside",
                    [](DockingSim& sim) {
        return sim.outcome(static_cast<Id>(sim.mark("called back"))).left >
               sim.mark("called back at");
    },
                    [](DockingSim& sim) {
        const double took = sim.time() - sim.mark("called back at");
        sim.set_mark("way out", took);
        sim.expect(took <= 10.0, "it is outside within ten seconds");
        const Id seat = sim.agent(static_cast<Id>(sim.mark("called back"))).docking.socket;
        const Assignment a = ask_assign(sim);
        check_answer(sim, a);
        const flightweave::Seat* again = a.seat(seat);
        sim.expect(again != nullptr && again->agent != no_id, "assign() fills the seat again");
        adopt(sim, a);
    }});

    HostScript opening;
    opening.push_back({"seat 3 opens", [](DockingSim& sim) { return sim.time() >= 40.0; },
                       [](DockingSim& sim) {
        sim.socket(3)->state = SocketState::Open;
        const Assignment a = ask_assign(sim);
        check_answer(sim, a);
        sim.expect(a.result.feasible, "with seat 3 open the crew is feasible");
    }});
    s.scripts = {main, opening};

    // Who waits for the seat that is shut stays outside, and is told why.
    s.watch = [waits](DockingSim& sim) {
        if (sim.time() < 39.9 && sim.mark("waits") > 0) {
            const Id id = waits(sim);
            const DroneSpec& d = sim.scene().drones[sim.drone(id)];
            const double keep = keep_out(sim.scene(), sim.scene().sockets[2], d);
            if (sim.centre_distance(id, docking_owner) < keep && sim.mark("too near") < 0) {
                sim.set_mark("too near", sim.time());
                sim.expect(false, "who waits for the shut seat stays outside");
            }
        }
        // Whenever somebody has been latched: he stays, whatever assign() says of the others.
        double latched = 0;
        for (const DroneSpec& d : sim.scene().drones) latched += is_latched(sim, d.agent.id);
        if (latched > std::max(sim.mark("latched"), 0.0)) {
            sim.set_mark("latched", latched);
            check_answer(sim, ask_assign(sim));
        }
        if (latched >= 4 && sim.mark("complete") < 0) {
            sim.set_mark("complete", sim.time());
            const Assignment a = ask_assign(sim);
            sim.expect(a.result.feasible && a.result.required_missing == 0,
                       "at the end the crew is complete");
            int without = 0;
            for (const flightweave::Match& m : a.matches) without += m.socket == no_id;
            sim.expect(without == 2, "two are left over, each with a reason");
        }
    };
    s.done = [](DockingSim& sim) {
        return sim.mark("complete") >= 0 && sim.time() > sim.mark("complete") + 10.0;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.mark("complete") >= 0, "four are latched in the end");
        const DroneOutcome* w = r.find(static_cast<Id>(std::max(r.mark("waits"), 0.0)));
        must(f, w != nullptr && w->count(Reason::SocketTaken) > 0,
             "who waits for the shut seat is told SocketTaken");
        for (const DroneOutcome& d : r.drones) {
            must(f, d.worst_tier < 3, std::to_string(d.id) + ": no candidate of tier 3 or 4");
        }
    };
    return s;
}

CaseReport run_b02(const CaseOptions&) {
    const DockingScene s = scene_b02();
    const DockingResult r = fly_docking(s);
    CaseReport c = judge(s, r);
    if (r.refused) return c;
    // The answers of assign() are asserted while it flies (sim.expect in the scene): r.failures.
    const Id waiter = static_cast<Id>(std::max(r.mark("waits"), 0.0));
    const Id called = static_cast<Id>(std::max(r.mark("called back"), 0.0));
    const DroneOutcome* w = r.find(waiter);
    const DroneOutcome* b = r.find(called);
    if (w == nullptr || b == nullptr) {
        require(c, false, "somebody waits for the shut seat, and somebody is called back");
        return c;
    }
    int latched = 0;
    for (const DroneOutcome& d : r.drones) latched += d.latched >= 0;
    const DroneOutcome& pinned = *r.find(12);
    const DroneOutcome& ineligible = *r.find(16);
    require(c, r.failures.empty(),
            "every answer of assign(): no seat twice, nobody twice, the same in any order of its "
            "input, who is latched stays");
    require(c, r.mark("same seats") > 0, "asked again after 1 s it moves nobody");
    require(c, pinned.latched >= 0 && pinned.entries == 1, "12 is pinned to seat 2 and docks there");
    require(c, ineligible.entries == 0, "16 is not eligible and gets no seat");
    require(c, r.mark("missing reported") > 0,
            "seat 3 is occupied: assign() names it as missing, and the group is reported not ready");
    require(c, r.mark("too near") < 0 && w->count(Reason::SocketTaken) > 0 &&
                   (w->entered < 0 || w->entered > 40.0),
            std::to_string(waiter) + " waits for it outside the corridor, SocketTaken on " +
                std::to_string(w->count(Reason::SocketTaken)) + " ticks");
    require(c, w->latched > 40.0,
            "seat 3 is free at 40 s: " + std::to_string(waiter) + " goes in at " +
                num(w->entered) + " s and is latched at " + num(w->latched) + " s");
    require(c, r.mark("way out") >= 0 && r.mark("way out") <= 10.0 && r.check.clean(),
            std::to_string(called) + " is called back 0.10 m before the seat at " +
                num(r.mark("called back at")) + " s, outside " + num(r.mark("way out")) +
                " s later, no rule broken");
    require(c, latched == 4 && r.mark("complete") > 0,
            "four different seats are filled at " + num(r.mark("complete")) + " s");
    require(c, r.conflicts() == 0, "no conflict on any tick");
    return c;
}

// --- The others --------------------------------------------------------------------------------

namespace {

// ---- One drone at the ball of B01.

// Something the host does when the shoe is `depth` in front of the socket.
DockingScene at_depth(std::string name, std::string what, double depth,
                      std::function<void(DockingSim&)> act, double spin = 0.1) {
    DockingScene s = scene_b01_approach({0, 0, spin}, {40, 20, 10});
    s.name = std::move(name);
    s.what = std::move(what);
    s.scripts = {{{"at " + num(depth) + " m",
                   [depth](DockingSim& sim) { return as_deep_as(sim, 1, depth); },
                   [act = std::move(act)](DockingSim& sim) {
                       sim.set_mark("at", sim.time());
                       act(sim);
                   }}}};
    s.done = {};
    s.duration = 90;
    s.expect = {};
    return s;
}

// It is out again within `within` seconds of the mark "at" and stays out.
void must_leave(DockingScene& s, double within) {
    s.done = [within](DockingSim& sim) {
        const double at = sim.mark("at");
        return at >= 0 && sim.time() > at + within + 10.0;
    };
    s.expect = [within](const DockingResult& r, Failures& f) {
        const DroneOutcome& d = *r.find(1);
        const double at = r.mark("at");
        must(f, at >= 0 && d.left > at && d.left <= at + within,
             "it is outside within " + num(within, 0) + " s, not " + num(d.left - at));
    };
}

DockingScene scene_cancel(double depth) {
    DockingScene s = at_depth("cancel at " + num(depth) + " m", "called back in the corridor", depth,
                              [](DockingSim& sim) { sim.withdraw(1); });
    must_leave(s, 10);
    return s;
}

DockingScene scene_cancel_at_staging() {
    DockingScene s = scene_b01_approach({0, 0, 0.1}, {40, 20, 10});
    s.name = "cancel at the staging point";
    s.what = "called back before it is let in: an ordinary agent, at rest with its owner";
    s.scripts = {{{"on station",
                   [](DockingSim& sim) { return at_staging(sim, 1); },
                   [](DockingSim& sim) {
                       sim.set_mark("at", sim.time());
                       sim.withdraw(1);
                   }}}};
    s.done = [](DockingSim& sim) { return sim.mark("at") >= 0 && sim.time() > sim.mark("at") + 20; };
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.find(1)->entries == 0, "it never goes in");
    };
    return s;
}

DockingScene scene_closed_and_reopened() {
    DockingScene s = at_depth("socket closed at contact", "shut in front of it, open again later",
                              0.10, [](DockingSim& sim) {
                                  sim.socket(1)->state = SocketState::Closed;
                                  sim.set_mark("shut", 1);
                              });
    s.scripts[0].push_back({"open again after 20 s",
                            [](DockingSim& sim) { return sim.time() >= sim.mark("at") + 20; },
                            [](DockingSim& sim) {
                                sim.set_mark("open", sim.time());
                                sim.expect(!in_corridor(sim, 1), "it has left the shut socket");
                                sim.socket(1)->state = SocketState::Open;
                            }});
    s.watch = [](DockingSim& sim) {
        if (sim.mark("open") >= 0 && ready(sim, 1) && sim.mark("ready again") < 0) {
            sim.set_mark("ready again", sim.time());
        }
    };
    s.done = [](DockingSim& sim) { return sim.mark("ready again") >= 0; };
    s.duration = 150;
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.mark("ready again") >= 0, "once it is open again the drone gets ready");
    };
    return s;
}

DockingScene scene_lock_early() {
    DockingScene s = at_depth("latched before it is ready", "the host closes its latch at 0.15 m",
                              0.15, [](DockingSim& sim) { sim.latch(1); });
    s.scripts[0].push_back({"withdraw after ten seconds",
                            [](DockingSim& sim) { return sim.time() >= sim.mark("at") + 10; },
                            [](DockingSim& sim) { sim.withdraw(1); }});
    s.done = [](DockingSim& sim) {
        return sim.outcome(1).released >= 0 && sim.outcome(1).left > sim.outcome(1).released &&
               sim.time() > sim.outcome(1).left + 5;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        const DroneOutcome& d = *r.find(1);
        must(f, d.released >= 0 && d.left > d.released, "it is released and leaves");
    };
    return s;
}

DockingScene scene_unlock_unasked(double spin) {
    DockingScene s = one_vessel("let go without a grant, w = " + num(spin),
                                "the host opens the latch and never asked",
                                docking_ball(10, {0, 0, spin}));
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
    s.drones.push_back(latched_drone(1, 1));
    s.duration = 40;
    s.scripts = {{{"open", [](DockingSim& sim) { return sim.time() >= 5; },
                   [](DockingSim& sim) { sim.let_go(1); }}}};
    s.expect = [](const DockingResult& r, Failures& f) {
        const DroneOutcome& d = *r.find(1);
        must(f, d.left > d.released && d.left < d.released + 10, "it is outside within ten seconds");
    };
    return s;
}

DockingScene scene_undock_with_two_waiting(double spin) {
    DockingScene s = one_vessel("undock with two waiting, w = " + num(spin),
                                "one leaves, one of the two that wait takes the socket",
                                docking_ball(10, {0, 0, spin}));
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
    s.drones = {latched_drone(1, 1), committed(docking_drone(2, {45, 20, 10}), 1),
                committed(docking_drone(3, {60, -20, 10}), 1)};
    s.duration = 200;
    s.scripts = {{{"1 is to leave", [](DockingSim& sim) { return sim.time() >= 30; },
                   [](DockingSim& sim) { sim.withdraw(1); }}}};
    s.done = [](DockingSim& sim) { return ready(sim, 2) || ready(sim, 3); };
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.find(1)->released >= 0, "1 is let go");
        must(f, r.find(2)->ready >= 0 || r.find(3)->ready >= 0, "one of the others gets ready");
    };
    return s;
}

DockingScene scene_owner_accelerates(double much, bool declared) {
    DockingScene s = scene_b01_approach({0, 0, 0.1}, {40, 20, 10});
    s.name = "owner accelerates at " + num(much) + (declared ? ", declared" : ", undeclared");
    s.what = declared ? "within what the socket allows for" : "four times what the socket allows for";
    s.vessels[0].legs.push_back({0.0, {0, much, 0}, {}});
    s.vessels[0].declares = declared;
    if (declared) s.sockets[0].motion_uncertainty = std::max(much, 0.05);
    s.duration = 90;
    if (!declared) {
        // Beyond its promise the library claims nothing but that nobody is hurt; whether it gets
        // ready is not asked.
        s.expect = {};
    }
    return s;
}

DockingScene scene_latency(int ticks) {
    DockingScene s = scene_b01();
    s.name = "latency of " + std::to_string(ticks);
    s.what = "all of B01 with orders that arrive late";
    declare_latency(s, ticks);
    return s;
}

CaseReport run_permuted() {
    DockingScene plain = scene_b02();
    plain.name = "permuted input";
    // Without assign(): four drones, four seats, both groups of arrays large enough to shuffle.
    plain.scripts.clear();
    plain.watch = {};
    plain.expect = {};
    plain.done = [](DockingSim& sim) {
        return is_latched(sim, 11) && is_latched(sim, 12) && is_latched(sim, 13) &&
               is_latched(sim, 14);
    };
    plain.duration = 200;
    plain.sockets[2].state = SocketState::Open;
    for (std::size_t i = 0; i < 4; ++i) plain.drones[i] = committed(plain.drones[i], i + 1);
    DockingScene shuffled = plain;
    shuffled.shuffle_seed = 12345;
    const DockingResult a = fly_docking(plain);
    const DockingResult b = fly_docking(shuffled);
    CaseReport c = judge(plain, a);
    if (!a.refused && (a.order_hash != b.order_hash || a.state_hash != b.state_hash)) {
        c.failures.push_back({"scene", "shuffled arrays give another flight"});
    }
    return c;
}

// The same flight with something done to it in the corridor that must change nothing.
CaseReport run_unchanged(const std::string& name, const std::function<void(DockingSim&)>& act,
                         bool to_the_bit) {
    DockingScene plain = scene_b01();
    plain.name = name;
    DockingScene touched = plain;
    touched.scripts.push_back(
        {{"at 1.5 m", [](DockingSim& sim) { return as_deep_as(sim, 1, 1.5); }, act}});
    const DockingResult a = fly_docking(plain);
    const DockingResult b = fly_docking(touched);
    CaseReport c = judge(touched, b);
    if (a.refused) return c;
    const DroneOutcome& da = *a.find(1);
    const DroneOutcome& db = *b.find(1);
    if (to_the_bit && (a.order_hash != b.order_hash || a.state_hash != b.state_hash)) {
        c.failures.push_back({"scene", "the flight is another one"});
    }
    if (std::abs(da.ready - db.ready) > 0.05 + 1e-9 || db.turned_back != 0) {
        c.failures.push_back(
            {"scene", "ready at " + num(db.ready) + " s instead of " + num(da.ready)});
    }
    return c;
}

DockingScene scene_regrouped() {
    DockingScene s = scene_b01();
    s.name = "regrouped in the corridor";
    s.what = "its group is another one from one tick to the next; the docking is not touched";
    s.groups = {escort(1, docking_owner), escort(2, docking_owner)};
    s.groups[1].style = flightweave::Style::loose();
    on_slot(s.drones[0], 1, {0, 40, 0});
    s.scripts.push_back({{"at 1.5 m", [](DockingSim& sim) { return as_deep_as(sim, 1, 1.5); },
                          [](DockingSim& sim) {
                              sim.agent(1).group = 2;
                              sim.agent(1).slot = {0, -40, 10};
                          }}});
    return s;
}

DockingScene scene_refused_spin() {
    DockingScene s = scene_b01_approach({0, 0, 0.3});
    s.name = "w = 0.30";
    s.what = "an owner that turns as fast as the drone can: refused, outside";
    s.done = {};
    s.duration = 60;
    const double keep = keep_out(s, s.sockets[0], s.drones[0]);
    s.expect = [keep](const DockingResult& r, Failures& f) {
        must_stay_out(f, r, 1, Reason::SpinTooFast, keep);
    };
    return s;
}

DockingScene scene_inward(double spin) {
    DockingScene s = scene_b01_approach({0, 0, spin});
    s.name = "5: axis inward, w = " + num(spin);
    s.what = "the axis leads through the owner";
    s.sockets[0].axis = {-1, 0, 0};
    s.done = {};
    s.duration = 60;
    const double keep = keep_out(s, s.sockets[0], s.drones[0]);
    s.expect = [keep](const DockingResult& r, Failures& f) {
        must_stay_out(f, r, 1, Reason::AxisInward, keep);
    };
    return s;
}

// The socket as the host reports it wobbles, or is moved by `move` m once the shoe is 1 m off.
DockingScene scene_jitter() {
    DockingScene s = scene_b01_approach();
    s.name = "12: a pose with rounding in it";
    s.what = "position off by 1e-15 m and the orientation's sign flipped on every other tick";
    s.watch = [](DockingSim& sim) {
        Socket& k = *sim.socket(1);
        k.position.y = sim.coordination_tick() % 2 == 0 ? 1e-15 : 0;
        const Quat q = k.orientation;
        k.orientation = {-q.w, -q.x, -q.y, -q.z};
    };
    return s;
}

DockingScene scene_moved(double part) {  // of the tolerance, 0.01 capture.position
    const double move = part * 0.01 * 0.05;
    DockingScene s = at_depth("12: moved by " + num(part) + " of the tolerance",
                              "a socket that is not where it was on entry", 1.0,
                              [move](DockingSim& sim) { sim.socket(1)->position.y += move; });
    if (part > 1) {
        must_leave(s, 15);
        // Back it goes afterwards, to where the socket is now.
        s.expect = [](const DockingResult& r, Failures& f) {
            must(f, r.find(1)->turned_back >= 1, "it is turned back");
        };
    } else {
        s.done = [](DockingSim& sim) { return ready(sim, 1); };
        s.expect = [](const DockingResult& r, Failures& f) {
            must_get_ready(f, r, 1, 90);
            must(f, r.find(1)->turned_back == 0, "it is not turned back");
        };
    }
    return s;
}

// ---- Traffic through the corridor.

DockingScene scene_swept(bool at_contact) {
    DockingScene s = one_vessel(at_contact ? "swept at contact" : "swept at entry",
                                "a vessel of 4 m crosses the corridor 10 m below the seat",
                                docking_cassette({0, 0, 0.02}));
    s.sockets.push_back(seat_below(1, 5, 5.55));
    s.drones.push_back(committed(docking_drone(1, {20, 18, -45}), 1));
    VesselSpec t;
    t.id = 20;
    t.kind = flightweave::ContactKind::Traffic;
    t.radius = 4;
    t.appears = false;
    s.vessels.push_back(t);
    s.scripts = {{{at_contact ? "at contact" : "on station",
                   [at_contact](DockingSim& sim) {
                       return at_contact ? as_deep_as(sim, 1, 0.3)
                                         : at_staging(sim, 1) && !in_corridor(sim, 1);
                   },
                   [](DockingSim& sim) {
                       // Eight seconds away, at 6 m/s against the owner. The docked body reaches
                       // to 10.62 m below its centre: 3 m of room for who is in the seat.
                       BodyState b;
                       const Vec3 seat = sim.vessel_body(docking_owner).position +
                                         rotate(sim.vessel_body(docking_owner).orientation,
                                                Vec3{5, 5.55, -7.32});
                       b.position = seat + Vec3{0, -48, -10.3};
                       b.velocity = {3, 6, 0};
                       sim.place_vessel(20, b);
                       sim.set_mark("at", sim.time());
                   }}}};
    s.duration = 120;
    s.done = [](DockingSim& sim) {
        return ready(sim, 1) && sim.mark("at") >= 0 && sim.time() > sim.mark("at") + 16;
    };
    s.expect = [at_contact](const DockingResult& r, Failures& f) {
        must_get_ready(f, r, 1, 120);
        if (!at_contact) {
            must(f, r.find(1)->entered > r.mark("at") + 6, "it waits until the vessel is through");
        }
    };
    return s;
}

// A body of 1 m comes from the side once 1 is in the corridor and stops `x` m out on its axis.
DockingScene scene_shut_in(double x, double approach_speed, bool withdraw) {
    DockingScene s = one_vessel("3c: a body stops " + num(x, 0) + " m out, " +
                                    num(approach_speed, 1) + " m/s",
                                "never nearer than 1 m to it", docking_ball(10, {}));
    s.sockets = {socket_on_ball(1, {1, 0, 0}, 10), socket_on_ball(2, {0, 0, 1}, 10)};
    for (Socket& k : s.sockets) k.corridor = 5;
    s.sockets[0].approach_speed = approach_speed;
    s.drones = {committed(docking_drone(1, {45, 10, 0}), 1), committed(docking_drone(2, {0, 10, 70}), 2)};
    VesselSpec t;
    t.id = 50;
    t.radius = 1;
    t.appears = false;
    s.vessels.push_back(t);
    const auto place = [x](DockingSim& sim, double y, double vy) {
        BodyState b;
        b.position = sim.vessel_body(docking_owner).position + Vec3{x, y, 0};
        b.velocity = {3, vy, 0};
        sim.place_vessel(50, b);
    };
    HostScript script = {
        {"1 is in", [](DockingSim& sim) { return in_corridor(sim, 1); },
         [place](DockingSim& sim) {
             sim.set_mark("at", sim.time());
             place(sim, 30, -1.5);
         }},
        {"the body stops", [](DockingSim& sim) { return sim.time() >= sim.mark("at") + 20 - 1e-6; },
         [place](DockingSim& sim) {
             place(sim, 0, 0);
             sim.set_mark("stopped", sim.time());
         }},
    };
    s.duration = 200;
    // With the way out blocked by a body nobody steers there is no certified plan, and the drone
    // reports the conflict and who it is (design-b.md, section 4.2). That, and no other conflict.
    s.conflicts_allowed = ~std::uint64_t{0};
    s.watch = [](DockingSim& sim) {
        for (const Id id : {Id{1}, Id{2}}) {
            const flightweave::Guidance& g = sim.order(id);
            const bool shut_in = id == 1 && in_corridor(sim, 1) && g.limiting_id == 50;
            if (g.status == flightweave::Status::UnavoidableConflict && !shut_in) {
                sim.set_mark("other conflicts", std::max(sim.mark("other conflicts"), 0.0) + 1);
            }
        }
    };
    if (!withdraw) {
        s.scripts = {script};
        s.done = [](DockingSim& sim) {
            return sim.mark("stopped") >= 0 &&
                   (sim.outcome(2).ready >= 0 || sim.outcome(1).ready >= 0) &&
                   sim.time() > sim.mark("stopped") + 5;
        };
        s.expect = [approach_speed](const DockingResult& r, Failures& f) {
            must(f, r.mark("other conflicts") <= 0, "no conflict but with the body in the way out");
            if (approach_speed >= 0.5) {
                must_get_ready(f, r, 1, 200);
            } else {
                must(f, r.find(1)->ready >= 0 || r.find(2)->entries > 0,
                     "1 gets ready or gives the corridor up");
            }
        };
        return s;
    }
    s.name = "3d: called back while a body stands " + num(x, 0) + " m out";
    s.what = "stays in the corridor until the way is free";
    script.push_back({"withdraw", [](DockingSim& sim) { return sim.time() > sim.mark("stopped") + 2; },
                      [](DockingSim& sim) { sim.withdraw(1); }});
    script.push_back({"the body goes away",
                      [](DockingSim& sim) { return sim.time() > sim.mark("stopped") + 60; },
                      [place](DockingSim& sim) {
                          sim.expect(in_corridor(sim, 1), "it is still in the corridor");
                          sim.set_mark("free", sim.time());
                          place(sim, 0, 1.5);
                      }});
    s.scripts = {script};
    s.done = [](DockingSim& sim) {
        return sim.mark("free") >= 0 && sim.outcome(1).left > sim.mark("free") + 1;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.mark("other conflicts") <= 0, "no conflict but with the body in the way out");
        must(f, r.find(1)->left > r.mark("free"), "it leaves when the way is free");
    };
    return s;
}

// ---- Several drones.

DockingScene scene_crew_in(bool shared, double spin) {
    DockingScene s = one_vessel(std::string("four neighbours, ") +
                                    (shared ? "one corridor" : "own corridors"),
                                "a crew of four into the cassette",
                                docking_cassette({0, 0, spin}));
    four_seats(s, shared ? 5 : no_id);
    const Vec3 starts[4] = {{20, 18, -45}, {-23, 19, -51}, {26, -20, -57}, {-29, -21, -63}};
    for (std::size_t i = 0; i < 4; ++i) {
        s.drones.push_back(committed(docking_drone(i + 1, starts[i]), i + 1));
    }
    s.latch_after = 0;
    s.duration = shared ? 360 : 200;
    s.done = [](DockingSim& sim) {
        for (Id id = 1; id <= 4; ++id) {
            if (!is_latched(sim, id)) return false;
        }
        return true;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        for (const DroneOutcome& d : r.drones) {
            must(f, d.latched >= 0, std::to_string(d.id) + " is latched");
        }
    };
    return s;
}

// Counts who has a grant on one tick, and keeps the most.
void count_grants(DockingSim& sim) {
    double granted = 0;
    for (const DroneSpec& d : sim.scene().drones) {
        granted += sim.order(d.agent.id).phase == Phase::ReadyToRelease;
    }
    sim.set_mark("granted at once", std::max(granted, sim.mark("granted at once")));
}

void all_leave(DockingScene& s) {
    s.watch = count_grants;
    s.done = [](DockingSim& sim) {
        double last = 0;
        for (const DroneSpec& d : sim.scene().drones) {
            const DroneOutcome& o = sim.outcome(d.agent.id);
            if (o.released < 0 || o.left < o.released) return false;
            last = std::max(last, o.left);
        }
        return sim.time() > last + 15;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        for (const DroneOutcome& d : r.drones) {
            must(f, d.released >= 0 && d.left > d.released,
                 std::to_string(d.id) + " is let go and leaves");
        }
    };
}

DockingScene scene_two_leave(double apart, bool shared, double spin) {
    DockingScene s = one_vessel(std::string(shared ? "1a" : "1b") + ": two leave, " +
                                    num(apart, 0) + " m apart, w = " + num(spin),
                                "both withdraw on one tick", docking_cassette({0, 0, spin}));
    for (const int k : {1, 2}) {
        Socket seat = seat_below(static_cast<Id>(k), 0, (k == 1 ? 0.5 : -0.5) * apart);
        if (shared) seat.corridor = 5;
        s.sockets.push_back(seat);
        s.drones.push_back(latched_drone(static_cast<Id>(k), static_cast<Id>(k),
                                         DockingCommand::Withdraw));
    }
    s.duration = 120;
    all_leave(s);
    const auto leave = s.expect;
    s.expect = [leave, shared](const DockingResult& r, Failures& f) {
        leave(r, f);
        const double a = std::min(r.find(1)->released, r.find(2)->released);
        const double b = std::max(r.find(1)->released, r.find(2)->released);
        const DroneOutcome& first = r.find(1)->released <= r.find(2)->released ? *r.find(1)
                                                                               : *r.find(2);
        if (shared) {
            must(f, r.mark("granted at once") <= 1, "never two granted on one tick");
            must(f, b >= first.left - 1e-6, "the second once the first has left the corridor");
        } else {
            must(f, a == b, "both at once");
        }
        must(f, r.check.min_agent_gap >= 1.5 || shared, "and 1.5 m apart, as planned");
    };
    return s;
}

DockingScene scene_crew_out(bool shared, int latency, double spin) {
    DockingScene s = one_vessel("1b: the crew leaves, " +
                                    std::string(shared ? "one corridor" : "own corridors") +
                                    ", latency " + std::to_string(latency) + ", w = " + num(spin),
                                "four withdraw on one tick", docking_cassette({0, 0, spin}));
    four_seats(s, shared ? 5 : no_id);
    for (Id id = 1; id <= 4; ++id) {
        s.drones.push_back(latched_drone(id, id, DockingCommand::Withdraw));
    }
    declare_latency(s, latency);
    s.duration = 240;
    all_leave(s);
    const auto leave = s.expect;
    s.expect = [leave, shared](const DockingResult& r, Failures& f) {
        leave(r, f);
        if (shared) must(f, r.mark("granted at once") <= 1, "never two granted on one tick");
    };
    return s;
}

DockingScene scene_grants_not_used() {
    DockingScene s = scene_crew_out(false, 0, 0.1);
    s.name = "1c: grants that are not used, used late, used by some";
    s.what = "1 at once, 2 one tick late, 3 after three seconds, 4 much later";
    s.lets_go = false;
    const auto granted = [](Id id) {
        return [id](DockingSim& sim) { return sim.order(id).phase == Phase::ReadyToRelease; };
    };
    const auto let = [](Id id) { return [id](DockingSim& sim) { sim.let_go(id); }; };
    s.scripts = {
        {{"1 has it", granted(1), let(1)}},
        {{"2 had it", granted(2), {}}, {"2 goes one tick late", {}, let(2)}},
        {{"3 has it", granted(3), {}},
         {"3 still has it, or has it again",
          [](DockingSim& sim) {
              return sim.time() > 3 && sim.order(3).phase == Phase::ReadyToRelease;
          },
          let(3)}},
        {{"4 is taken back", granted(4),
          [](DockingSim& sim) { sim.agent(4).docking.command = DockingCommand::None; }},
         {"4 asks again", [](DockingSim& sim) { return sim.time() > 25; },
          [](DockingSim& sim) {
              sim.expect(sim.order(4).phase != Phase::ReadyToRelease,
                         "a grant ends with the command");
              sim.withdraw(4);
          }},
         {"4 has it", granted(4), let(4)}},
    };
    return s;
}

DockingScene scene_weak(double most, double spin) {
    DockingScene s = one_vessel("2: 1 has " + num(most) + " m/s^2, w = " + num(spin),
                                "one that cannot stay beside its owner does not keep the next out",
                                docking_ball(10, {0, 0, spin}));
    s.sockets = {socket_on_ball(1, {1, 0, 0.35}, 10), socket_on_ball(2, {1, 0, -0.35}, 10)};
    for (Socket& k : s.sockets) k.corridor = 5;
    s.drones = {committed(docking_drone(1, {70, 20, 10}, {}), 1),
                committed(docking_drone(2, {90, -20, -10}, {}), 2)};
    s.drones[0].agent.ability.max_acceleration = most;
    s.drones[0].agent.ability.max_braking = most;
    s.duration = 180;
    s.done = [](DockingSim& sim) { return ready(sim, 2); };
    s.expect = [spin](const DockingResult& r, Failures& f) {
        must_get_ready(f, r, 2, 180);
        must(f, r.find(1)->entries == 0, "1 is not let in");
        if (spin > 0.15) {
            must(f, r.find(1)->count(Reason::SpinTooFast) > 0, "1 is told SpinTooFast");
            must(f, r.find(1)->on_station < 0, "1 never has the turn");
        }
    };
    return s;
}

DockingScene scene_pushed_about() {
    DockingScene s = one_vessel("2c: pushed off its station again and again",
                                "the turn ends turn_time after the last progress",
                                docking_ball(10, {}));
    s.sockets = {socket_on_ball(1, {1, 0, 0}, 10), socket_on_ball(2, {0, 1, 0}, 10)};
    for (Socket& k : s.sockets) k.corridor = 5;
    s.drones = {committed(docking_drone(1, {45, 10, 0}), 1), committed(docking_drone(2, {0, 70, 0}), 2)};
    s.duration = 120;
    // 0.8 m/s sideways in half a second, whenever it has come to rest on its station.
    s.watch = [](DockingSim& sim) {
        const double until = sim.mark("push until");
        if (sim.time() >= until - 1e-9) sim.push(1, {});
        const bool still = length(sim.body(1).velocity - Vec3{3, 0, 0}) < 0.3;
        if (sim.time() > 5 && sim.time() > until && !in_corridor(sim, 1) && still &&
            sim.shoe(1, 1).side < 1) {
            sim.push(1, {0, 1.6, 0});
            sim.set_mark("push until", sim.time() + 0.5);
            sim.set_mark("pushes", std::max(sim.mark("pushes"), 0.0) + 1);
            if (sim.mark("first") < 0) sim.set_mark("first", sim.time());
        }
    };
    s.done = [](DockingSim& sim) { return sim.outcome(2).entered >= 0; };
    s.expect = [](const DockingResult& r, Failures& f) {
        const double entered = r.find(2)->entered;
        must(f, r.mark("pushes") >= 2, "1 is pushed off its station");
        must(f, entered >= 0 && entered <= r.mark("first") + 45,
             "2 gets the turn and goes in soon after turn_time");
    };
    return s;
}

DockingScene scene_waiter_below() {
    DockingScene s = one_vessel("3a: one waits where another's way out ends",
                                "a deep seat below, a queue for the rim that comes from below",
                                docking_ball(15, {}));
    // The deep seat is inside the owner's sphere, but not inside its hull.
    s.vessels[0].hull.half = {4, 4, 5.65};
    s.sockets = {socket_on_ball(1, {1, 0, 0}, 15), seat_below(2, 0, 0)};
    s.drones = {latched_drone(1, 1), committed(docking_drone(2, {0, 0, -70}), 1),
                docking_drone(3, {30, 30, -50})};
    s.scripts = {{{"3 is sent below", [](DockingSim& sim) { return sim.time() > 30; },
                   [](DockingSim& sim) { sim.commit(3, 2); }}}};
    s.duration = 300;
    s.done = [](DockingSim& sim) { return ready(sim, 3); };
    s.expect = [](const DockingResult& r, Failures& f) { must_get_ready(f, r, 3, 200); };
    return s;
}

DockingScene scene_stalls_inside() {
    DockingScene s = scene_shut_in(30, 0.2, false);
    s.name = "3b: comes no nearer in the corridor";
    s.what = "Stalled, backs out, the next one gets the turn";
    s.done = [](DockingSim& sim) { return sim.outcome(2).ready >= 0; };
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.mark("other conflicts") <= 0, "no conflict but with the body in the way out");
        const DroneOutcome& d = *r.find(1);
        if (d.ready >= 0) return;  // it found a way in: nothing stalled
        must(f, d.count(Reason::Stalled) > 0, "1 is told Stalled");
        must(f, r.find(2)->ready >= 0, "2 gets the turn");
    };
    return s;
}

DockingScene scene_escort_near(double distance) {
    DockingScene s = one_vessel("4a: an escort on a slot at " + num(distance, 1) + " m",
                                "led out when somebody docks, without a jump at the commitment",
                                docking_ball(10, {}));
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
    s.groups.push_back(escort(1, docking_owner));
    s.drones = {docking_drone(1, {0, distance, 0}), docking_drone(2, {100, -40, 0})};
    on_slot(s.drones[0], 1, {0, distance, 0});
    s.scripts = {{{"2 is committed", [](DockingSim& sim) { return sim.time() > 20; },
                   [](DockingSim& sim) {
                       sim.set_mark("kind", static_cast<double>(sim.order(1).kind));
                       sim.commit(2, 1);
                   }},
                  {"and 1 does not jump", {}, [](DockingSim& sim) {
                       sim.expect(static_cast<double>(sim.order(1).kind) == sim.mark("kind"),
                                  "a commitment 100 m away changes nothing for the escort");
                   }}}};
    s.duration = 150;
    s.done = [](DockingSim& sim) { return ready(sim, 2); };
    s.expect = [distance](const DockingResult& r, Failures& f) {
        must_get_ready(f, r, 2, 150);
        if (distance < 18) {
            must(f, r.find(1)->count(Reason::MakingRoom) > 0, "1 is told MakingRoom");
        }
    };
    return s;
}

DockingScene scene_somebody_stays() {
    DockingScene s = one_vessel("4b: somebody near the owner who stays",
                                "OwnerCrowded until it leaves at 90 s", docking_ball(10, {}));
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
    s.drones = {docking_drone(1, {0, 16, 0}), committed(docking_drone(2, {50, 10, 0}), 1)};
    s.watch = [](DockingSim& sim) {
        const flightweave::Guidance& g = sim.order(2);
        if (g.reason == Reason::OwnerCrowded && g.limiting_id == 1) sim.set_mark("named", 1);
    };
    s.scripts = {{{"it leaves", [](DockingSim& sim) { return sim.time() >= 90; },
                   [](DockingSim& sim) {
                       sim.expect(sim.outcome(2).entries == 0, "2 has not been let in");
                       sim.agent(1).has_destination = true;
                       sim.agent(1).destination = {600, 400, 0};
                   }}}};
    s.duration = 200;
    s.done = [](DockingSim& sim) { return ready(sim, 2); };
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.mark("named") > 0, "2 is told OwnerCrowded, and by whom");
        must_get_ready(f, r, 2, 200);
    };
    return s;
}

DockingScene scene_passers_by() {
    DockingScene s = one_vessel("4c: three pass by while one goes in",
                                "nobody is in conflict when the owner grows", docking_ball(10, {}));
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
    s.drones.push_back(committed(docking_drone(1, {30, 5, 0}), 1));
    for (std::size_t i = 0; i < 3; ++i) {
        const double k = static_cast<double>(i);
        DroneSpec d = docking_drone(2 + i, {-120 - 15 * k, 15 + 0.4 * k, 0});
        d.agent.has_destination = true;
        d.agent.destination = {700, 15, 0};
        s.drones.push_back(d);
    }
    s.duration = 150;
    s.done = [](DockingSim& sim) { return ready(sim, 1) && sim.time() > 60; };
    s.expect = [](const DockingResult& r, Failures& f) { must_get_ready(f, r, 1, 150); };
    return s;
}

// 1 loses its pilot at 2 m and drifts out, or stays where it is until somebody sees to it.
DockingScene scene_wreck(bool drifts, bool latched) {
    DockingScene s = one_vessel(drifts ? "8a: without a pilot, drifts out"
                                       : (latched ? "8b: without a pilot, stays, is latched"
                                                  : "8b: without a pilot, stays, is towed out"),
                                "the corridor is taken for as long as it is in there",
                                docking_ball(10, {}));
    s.sockets = {socket_on_ball(1, {1, 0, 0}, 10), socket_on_ball(2, {0, 1, 0}, 10)};
    for (Socket& k : s.sockets) k.corridor = 5;
    s.drones = {committed(docking_drone(1, {45, 10, 0}), 1), committed(docking_drone(2, {0, 70, 0}), 2)};
    HostScript script = {{"1 loses its pilot at 2 m",
                          [](DockingSim& sim) { return as_deep_as(sim, 1, 2.0); },
                          [drifts](DockingSim& sim) {
                              sim.set_mark("at", sim.time());
                              sim.agent(1).state = FlightState::Uncontrolled;
                              sim.agent(1).docking = {};
                              // What stops it, and in one of the scenes sends it out again.
                              const Vec3 v = sim.body(1).velocity;
                              sim.push(1, (Vec3{drifts ? 3.6 : 3.0, 0, 0} - v));
                          }},
                         {"it is left to itself",
                          [](DockingSim& sim) { return sim.time() >= sim.mark("at") + 1 - 1e-6; },
                          [](DockingSim& sim) { sim.push(1, {}); }}};
    if (!drifts) {
        script.push_back({"after 40 s somebody sees to it",
                          [](DockingSim& sim) { return sim.time() >= sim.mark("at") + 40; },
                          [latched](DockingSim& sim) {
                              sim.expect(sim.outcome(2).entries == 0, "2 has not been let in");
                              sim.expect(sim.order(2).limiting_id == 1, "and is told who it is");
                              sim.set_mark("free", sim.time());
                              if (latched) {
                                  sim.agent(1).docking.socket = 1;
                                  sim.latch(1);
                              } else {
                                  sim.push(1, {0.5, 0, 0});
                              }
                          }});
        script.push_back({"the tow ends",
                          [](DockingSim& sim) { return sim.time() >= sim.mark("free") + 4; },
                          [](DockingSim& sim) { sim.push(1, {}); }});
    }
    s.scripts = {script};
    s.duration = 200;
    s.done = [](DockingSim& sim) { return ready(sim, 2); };
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.find(2)->ready >= 0, "2 gets ready in the end");
    };
    return s;
}

DockingScene scene_crew_ready() {
    DockingScene s = scene_crew_in(false, 0);
    s.name = "9: when is the crew ready";
    s.what = "not while seat 3 is shut, not while a member has no seat, then yes";
    s.sockets[2].state = SocketState::Occupied;
    for (Socket& k : s.sockets) k.required = true;
    s.groups.push_back(escort(1, docking_owner));
    for (DroneSpec& d : s.drones) {
        d.agent.docking.seeking = true;
        on_slot(d, 1, d.agent.position);
    }
    const auto report = [](DockingSim& sim) {
        const flightweave::GroupReport* g = sim.group_report(1);
        return g != nullptr ? *g : flightweave::GroupReport{};
    };
    s.scripts = {{
        {"three are latched",
         [](DockingSim& sim) {
             return is_latched(sim, 1) && is_latched(sim, 2) && is_latched(sim, 4) &&
                    sim.time() > std::max({sim.outcome(1).latched, sim.outcome(2).latched,
                                           sim.outcome(4).latched}) + 1;
         },
         [report](DockingSim& sim) {
             sim.expect(!report(sim).ready && report(sim).required_missing == 1,
                        "seat 3 is missing: not ready, required_missing 1");
             sim.forget(3);
             sim.set_mark("alone", sim.time());
         }},
        {"3 is on its slot without a seat",
         [](DockingSim& sim) { return sim.time() > sim.mark("alone") + 25; },
         [report](DockingSim& sim) {
             sim.expect(!report(sim).ready && report(sim).unmatched == 1,
                        "a member without a seat: not ready, unmatched 1");
             sim.socket(3)->state = SocketState::Open;
             sim.commit(3, 3);
         }},
        {"all are latched",
         [](DockingSim& sim) {
             return is_latched(sim, 3) && sim.time() > sim.outcome(3).latched + 1;
         },
         [report](DockingSim& sim) {
             sim.expect(report(sim).ready && report(sim).required_missing == 0,
                        "now the crew is ready");
             sim.set_mark("complete", sim.time());
         }},
    }};
    s.duration = 240;
    s.done = [](DockingSim& sim) { return sim.mark("complete") >= 0; };
    return s;
}

CaseReport run_second_commitment(double spin, double radius, double depth) {
    DockingScene s = scene_b01_approach({0, 0, spin});
    s.name = "10: another of " + num(radius, 1) + " m is committed at " + num(depth, 1) +
             " m, w = " + num(spin);
    s.what = "who is on its way in does not notice";
    s.drones.push_back(docking_drone(2, {-120, 60, 0}));
    if (radius > 3.3) {
        s.drones[1].agent.proxy.radius = radius;
        s.drones[1].agent.control_point = {0, 0, 4};
        s.drones[1].hull = {};
    }
    s.scripts = {{{"the second commitment",
                   [depth](DockingSim& sim) { return as_deep_as(sim, 1, depth); },
                   [](DockingSim& sim) { sim.commit(2, 1); }}}};
    DockingScene alone = s;
    alone.scripts.clear();
    const DockingResult with = fly_docking(s);
    const DockingResult without = fly_docking(alone);
    CaseReport c = judge(s, with);
    if (!with.refused && (with.find(1)->ready != without.find(1)->ready ||
                          with.find(1)->turned_back != without.find(1)->turned_back)) {
        c.failures.push_back({"scene", "1 is ready at " + num(with.find(1)->ready) +
                                           " s, and at " + num(without.find(1)->ready) +
                                           " s without the second commitment"});
    }
    return c;
}

DockingScene scene_beside(double spin) {
    DockingScene s = one_vessel("16: beside a latched one, w = " + num(spin),
                                "spheres overlap when both are in, hulls do not touch",
                                docking_cassette({0, 0, spin}));
    s.sockets = {seat_below(1, 3.5, 0), seat_below(2, -3.5, 0)};
    for (Socket& k : s.sockets) k.corridor = 5;
    s.drones = {latched_drone(1, 1), committed(docking_drone(2, {-30, 10, -50}), 2)};
    s.latch_after = 1;
    s.duration = 150;
    s.done = [](DockingSim& sim) {
        return is_latched(sim, 2) && sim.time() > sim.outcome(2).latched + 5;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        must_get_ready(f, r, 2, 150);
        must(f, r.find(2)->latched >= 0, "it is latched");
    };
    return s;
}

DockingScene scene_lost_orders(int latency, int lost, double spin) {
    DockingScene s = scene_b01_approach({0, 0, spin}, {45, 20, 10});
    s.name = "17: latency " + std::to_string(latency) + ", " + std::to_string(lost) +
             " orders in " + std::to_string(7 + lost) + " lost, w = " + num(spin);
    s.what = "in the corridor and on the way out of it";
    declare_latency(s, latency);
    s.latch_after = 1;
    s.loses = [lost](DockingSim& sim, Id id) {
        const auto period = static_cast<flightweave::Tick>(7 + lost);
        return in_corridor(sim, id) && sim.coordination_tick() % period >= 7;
    };
    s.scripts = {{{"withdraw at 120 s, or 5 s after it is latched",
                   [](DockingSim& sim) {
                       return sim.time() >= 120 ||
                              (sim.outcome(1).latched >= 0 && sim.time() > sim.outcome(1).latched + 5);
                   },
                   [](DockingSim& sim) { sim.withdraw(1); }}}};
    s.duration = 150;
    s.done = [](DockingSim& sim) {
        return sim.agent(1).docking.command == DockingCommand::Withdraw && !is_latched(sim, 1) &&
               !in_corridor(sim, 1) && sim.time() > sim.outcome(1).left + 10;
    };
    s.expect = [lost, spin, latency](const DockingResult& r, Failures& f) {
        // With one lost in eight it docks. Not asked where risk 13 says it does not.
        if (lost == 1 && (spin < 0.15 || latency == 0)) must_get_ready(f, r, 1, 120);
    };
    return s;
}

DockingScene scene_parked_near(double distance) {
    DockingScene s = one_vessel("hard: parked at " + num(distance, 0) + " m, then committed",
                                "it has to get away from the owner first", docking_ball(10, {}));
    s.sockets = {socket_on_ball(1, {1, 0, 0}, 10), socket_on_ball(2, {0, 0, 1}, 10)};
    s.groups.push_back(escort(1, docking_owner));
    s.drones.push_back(docking_drone(1, {0, distance, 0}));
    on_slot(s.drones[0], 1, {0, distance, 0});
    s.scripts = {{{"committed", [](DockingSim& sim) { return sim.time() > 20; },
                   [](DockingSim& sim) { sim.commit(1, 1); }}}};
    s.duration = 260;
    s.done = [](DockingSim& sim) { return ready(sim, 1); };
    s.expect = [](const DockingResult& r, Failures& f) { must_get_ready(f, r, 1, 260); };
    return s;
}

DockingScene scene_push_and_noise(std::uint64_t seed) {
    DockingScene s = scene_b01_approach();
    s.name = "hard: push and noise together, seed " + std::to_string(seed);
    s.what = "3 cm/s^2 from one side, and a host that measures millimetres";
    s.seed = seed;
    s.noise = {0.005, 0.005, 0.001, 0.0005};
    s.pilot.feed_forward = true;
    s.scripts = {{{"push", {}, [](DockingSim& sim) { sim.push(1, {0.01, 0.02, -0.02}); }}}};
    s.expect = [](const DockingResult& r, Failures& f) { must_get_ready(f, r, 1, 120); };
    return s;
}

CaseReport run_response(double response) {
    DockingScene s = scene_b01_approach();
    s.name = "15: begins the way out " + num(response) + " s late";
    s.drones[0].agent.ability.response_time = response;
    s.pilot.retreat_delay = response;
    if (response >= 0.5) {
        s.done = {};
        s.duration = 90;
        s.expect = [](const DockingResult& r, Failures& f) {
            must(f, r.find(1)->entries == 0, "it is not let in");
            must(f, r.find(1)->count(Reason::NoWayOut) > 0, "it is told NoWayOut");
        };
        return fly(s);
    }
    return cut_everywhere(s, 1);
}

CaseReport run_random_spins(int count) {
    CaseReport all;
    all.name = "11: random spins";
    std::uint64_t state = 11;
    const auto next = [&state] {
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(state >> 11) * 0x1.0p-53;
    };
    int entered = 0;
    for (int i = 0; i < count; ++i) {
        const Vec3 axis = unit({next() - 0.5, next() - 0.5, next() - 0.4999});
        const Vec3 spin = axis * (0.24 * next());
        const bool ball = i % 2 == 0;
        DockingScene s = scene_b01_approach(spin, {40, 20, 10});
        if (!ball) {
            s.vessels = {docking_cassette(spin)};
            s.sockets = {seat_below(1, 5, 5.55)};
            s.drones = {committed(docking_drone(1, {20, 18, -45}), 1)};
        }
        s.name = "spin " + std::to_string(i);
        s.expect = {};
        const DockingResult r = fly_docking(s);
        entered += r.find(1)->entries > 0;
        CaseReport one = judge(s, r);
        if (!one.passed()) all.text += one.text;
        for (Failure& f : one.failures) {
            all.failures.push_back({f.check, s.name + " " + num(length(spin), 3) + ": " + f.detail});
        }
    }
    all.text += "  " + std::to_string(entered) + " of " + std::to_string(count) + " were let in\n";
    return all;
}

}  // namespace

std::vector<DockingCase> docking_cases() {
    std::vector<DockingCase> cases;
    const auto add = [&cases](std::string name, std::string must_show,
                              std::function<CaseReport()> run) {
        cases.push_back({std::move(name), std::move(must_show), std::move(run)});
    };
    const auto one = [&add](const DockingScene& s) {
        add(s.name, s.what, [s] { return fly(s); });
    };
    const auto renamed = [](DockingScene s, std::string name) {
        s.name = std::move(name);
        return s;
    };

    // Section 12, scenes that break weak designs.
    for (const double w : {0.2, 0.24}) {
        one(renamed(scene_b01_approach({0, 0, w}), "w = " + num(w)));
    }
    one(scene_refused_spin());
    {
        DockingScene s = scene_b01_approach();
        s.vessels = {docking_cassette({0.13, 0, 0})};
        s.sockets = {seat_below(1, 5, 5.55)};
        s.drones = {committed(docking_drone(1, {20, 18, -45}), 1)};
        s.duration = 180;
        s.expect = [](const DockingResult& r, Failures& f) { must_get_ready(f, r, 1, 180); };
        one(renamed(s, "cassette about x at 0.13"));
        s.vessels = {docking_cassette({0.15, 0, 0})};
        s.duration = 120;
        s.expect = [](const DockingResult& r, Failures& f) {
            must(f, r.find(1)->entries == 0, "it is not let in");
            must(f, r.find(1)->count(Reason::NoWayOut) + r.find(1)->count(Reason::SpinTooFast) > 0,
                 "and is told why");
        };
        one(renamed(s, "cassette about x at 0.15"));
    }
    one(renamed(scene_b01_approach({0, 0, 0.1}, {-80, 30, 20}), "from the far side"));
    one(scene_crew_in(false, 0.02));
    one(scene_crew_in(true, 0.02));
    one(scene_swept(false));
    one(scene_swept(true));
    one(scene_cancel(0.10));
    one(scene_cancel(1.0));
    one(scene_cancel_at_staging());
    one(scene_closed_and_reopened());
    {
        DockingScene s = at_depth("socket gone at contact", "taken out of the snapshot", 0.10,
                                  [](DockingSim& sim) { sim.sockets().clear(); });
        must_leave(s, 15);
        one(s);
        s = at_depth("owner gone at contact", "its track is lost; it is still there", 0.10,
                     [](DockingSim& sim) { sim.report_vessel(docking_owner, false); });
        must_leave(s, 15);
        one(s);
    }
    one(scene_lock_early());
    add("let go without a grant", "the way out holds all the same", [] {
        return fly_all("let go without a grant", {scene_unlock_unasked(0), scene_unlock_unasked(0.1),
                                                  scene_unlock_unasked(0.2)});
    });
    add("undock with two waiting", "nobody stands in the way out", [] {
        return fly_all("undock with two waiting",
                       {scene_undock_with_two_waiting(0.1), scene_undock_with_two_waiting(0.2)});
    });
    one(scene_owner_accelerates(0.05, true));
    one(scene_owner_accelerates(0.1, true));
    one(scene_owner_accelerates(0.2, false));
    for (const int ticks : {1, 2, 3, 4}) one(scene_latency(ticks));
    add("permuted input", "the same flight to the bit", run_permuted);
    add("rebase in the corridor", "ready at the same time", [] {
        return run_unchanged("rebase in the corridor", [](DockingSim& sim) {
            sim.expect(sim.rebase({1000, -500, 20}), "the origin can be moved");
        }, false);
    });
    add("saved and restored in the corridor", "the same flight to the bit", [] {
        return run_unchanged("saved and restored in the corridor", [](DockingSim& sim) {
            sim.expect(sim.save_and_restore(), "the memory can be saved");
        }, true);
    });
    one(scene_regrouped());

    // The second review.
    for (const double w : {0.0, 0.1}) one(scene_two_leave(7, true, w));
    one(scene_two_leave(10, false, 0));
    for (const int latency : {0, 1, 2}) {
        for (const bool shared : {false, true}) {
            for (const double w : {0.02, 0.2}) one(scene_crew_out(shared, latency, w));
        }
    }
    one(scene_grants_not_used());
    for (const double w : {0.2, 0.18, 0.1}) one(scene_weak(0.5, w));
    one(scene_pushed_about());
    one(scene_waiter_below());
    one(scene_stalls_inside());
    for (const double speed : {0.5, 0.1}) {
        for (const double x : {19.0, 21.0, 22.0, 24.0, 27.0, 30.0}) {
            one(scene_shut_in(x, speed, false));
        }
    }
    one(scene_shut_in(24, 0.5, true));
    for (const double d : {14.8, 16.0, 18.0, 24.0}) one(scene_escort_near(d));
    one(scene_somebody_stays());
    one(scene_passers_by());
    for (const double w : {0.0, 0.02, 0.1}) one(scene_inward(w));
    one(scene_wreck(true, false));
    one(scene_wreck(false, true));
    one(scene_wreck(false, false));
    one(scene_crew_ready());
    for (const double w : {0.1, 0.2, 0.23}) {
        for (const auto& other : {std::pair{3.3, 0.5}, std::pair{6.0, 0.3}}) {
            const double radius = other.first;
            const double depth = other.second;
            add("10: another of " + num(radius, 1) + " m is committed, w = " + num(w),
                "who is on its way in does not notice",
                [w, radius, depth] { return run_second_commitment(w, radius, depth); });
        }
    }
    add("11: random spins", "who is let in stays in its funnel", [] { return run_random_spins(24); });
    one(scene_jitter());
    one(scene_moved(0.9));
    one(scene_moved(2.0));
    for (const double response : {0.1, 0.3, 0.45, 0.5}) {
        add("15: begins the way out " + num(response) + " s late", "0 leave the funnel, or NoWayOut",
            [response] { return run_response(response); });
    }
    for (const double w : {0.0, 0.05, 0.1}) one(scene_beside(w));
    for (const int latency : {0, 2, 4}) {
        for (const int lost : {1, 2, 3}) {
            for (const double w : {0.05, 0.2}) one(scene_lost_orders(latency, lost, w));
        }
    }
    one(scene_parked_near(15));
    one(scene_parked_near(17));
    for (std::uint64_t seed = 1; seed <= 3; ++seed) one(scene_push_and_noise(seed));
    return cases;
}

// --- The crowd -----------------------------------------------------------------------------------

DockingScene scene_crowd(std::uint64_t seed) {
    std::uint64_t state = seed * 7919 + 13;
    const auto next = [&state] {
        state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return static_cast<double>((z ^ (z >> 31)) >> 11) * 0x1.0p-53;
    };
    const auto between = [&next](double a, double b) { return a + (b - a) * next(); };
    const auto direction = [&between] {
        for (;;) {
            const Vec3 v{between(-1, 1), between(-1, 1), between(-1, 1)};
            if (length(v) > 0.1 && length(v) <= 1) return unit(v);
        }
    };
    const auto count = [&next](int most) { return 1 + static_cast<int>(next() * most); };

    DockingScene s;
    s.name = "crowd " + std::to_string(seed);
    s.what = "drawn from the seed";
    s.seed = seed + 1;
    const int vessels = count(2);
    Id id = 1;
    for (int v = 0; v < vessels; ++v) {
        VesselSpec b = docking_ball(between(7, 14), {});
        b.id = static_cast<Id>(100 + v);
        b.start.position = {v * 70.0, between(-10, 10), between(-10, 10)};
        // One after the other: the operands of one expression are drawn in no fixed order.
        const double rate = next() < 0.2 ? 0.0 : between(0, 0.16);
        b.start.angular_velocity = direction() * rate;
        std::vector<Vec3> axes;
        const auto sockets = static_cast<std::size_t>(count(4));
        for (int k = 0; k < 200 && axes.size() < sockets; ++k) {
            const Vec3 d = direction();
            // Far enough apart that two docked spheres keep the gap.
            const bool room = std::none_of(axes.begin(), axes.end(), [&](Vec3 e) {
                return length(e - d) * (b.radius + 1.67) < 8.5;
            });
            if (room) axes.push_back(d);
        }
        const bool shared = next() < 0.3;
        for (const Vec3& d : axes) {
            Socket k = socket_on_ball(id++, d, b.radius);
            k.owner = b.id;
            if (shared) k.corridor = static_cast<Id>(500 + v);
            s.sockets.push_back(k);
        }
        s.vessels.push_back(b);
    }
    std::vector<Id> free;
    for (const Socket& k : s.sockets) free.push_back(k.id);
    for (std::size_t i = free.size(); i > 1; --i) {
        std::swap(free[i - 1], free[static_cast<std::size_t>(next() * static_cast<double>(i))]);
    }
    const int drones = count(static_cast<int>(free.size()));

    struct Plan {
        double cancel, again, undock, back;
        bool forgets;
    };
    std::vector<Plan> plans;
    for (int i = 0; i < drones; ++i) {
        DroneSpec d;
        for (int k = 0; k < 500; ++k) {
            d = docking_drone(static_cast<Id>(i + 1),
                              {between(-60, 130), between(-60, 60), between(-50, 50)});
            const bool room =
                std::none_of(s.vessels.begin(), s.vessels.end(),
                             [&](const VesselSpec& v) {
                                 return length(d.agent.position - v.start.position) < v.radius + 18;
                             }) &&
                std::none_of(s.drones.begin(), s.drones.end(), [&](const DroneSpec& e) {
                    return length(d.agent.position - e.agent.position) < 12;
                });
            if (room) break;
        }
        d.agent.priority = static_cast<std::int32_t>(next() * 3);
        s.drones.push_back(committed(d, free[static_cast<std::size_t>(i)]));
        plans.push_back({next() < 0.3 ? between(15, 70) : never, between(5, 30),
                         next() < 0.4 ? between(5, 20) : never, between(15, 30), next() < 0.35});
    }
    declare_latency(s, static_cast<int>(next() * 3));
    if (next() < 0.5) {
        s.pilot.thrust_lag = 0.1;
        for (DroneSpec& d : s.drones) d.agent.ability.response_time = 0.1;
    }
    if (next() < 0.5) {
        s.noise = {0.01, 0.01, 0.0017, 0.0009};
        s.pilot.feed_forward = true;
    }
    const Vec3 push = next() < 0.5 ? direction() * 0.03 : Vec3{};
    s.latch_after = 0;
    s.duration = 330;

    // Each drone is called back once, or let go again once, and sent in anew.
    for (std::size_t i = 0; i < plans.size(); ++i) {
        const Plan p = plans[i];
        const Id drone = i + 1;
        const Id socket = free[i];
        const std::string key = std::to_string(drone);
        s.scripts.push_back({{"push " + key, {},
                              [drone, push](DockingSim& sim) { sim.push(drone, push); }}});
        if (p.cancel < never) {
            s.scripts.push_back(
                {{"call back " + key,
                  [p](DockingSim& sim) { return sim.time() > p.cancel; },
                  [p, drone, key](DockingSim& sim) {
                      if (is_latched(sim, drone)) return;
                      sim.set_mark("again " + key, sim.time() + p.again);
                      sim.agent(drone).docking.command =
                          p.forgets ? DockingCommand::None : DockingCommand::Withdraw;
                  }},
                 {"send again " + key,
                  [key](DockingSim& sim) { return sim.time() > sim.mark("again " + key); },
                  [drone, socket](DockingSim& sim) {
                      if (!is_latched(sim, drone)) sim.commit(drone, socket);
                  }}});
        }
    }
    // Only what has been latched can be let go, so this is no script: it may never come to it.
    s.watch = [plans, free](DockingSim& sim) {
        for (std::size_t i = 0; i < plans.size(); ++i) {
            const Id drone = i + 1;
            const std::string key = "undocked " + std::to_string(drone);
            if (plans[i].undock == never) continue;
            const double at = sim.mark(key);
            if (at < 0 && is_latched(sim, drone) &&
                sim.time() > sim.outcome(drone).latched + plans[i].undock) {
                sim.withdraw(drone);
                sim.set_mark(key, sim.time());
            } else if (at >= 0 && !is_latched(sim, drone) &&
                       sim.time() > sim.outcome(drone).released + plans[i].back &&
                       sim.agent(drone).docking.command == DockingCommand::Withdraw) {
                sim.commit(drone, free[i]);
            }
        }
    };
    s.done = [plans](DockingSim& sim) {
        if (sim.time() < 75) return false;
        for (std::size_t i = 0; i < plans.size(); ++i) {
            const bool pending = plans[i].undock < never &&
                                 sim.mark("undocked " + std::to_string(i + 1)) < 0;
            if (!is_latched(sim, i + 1) || pending) return false;
        }
        return true;
    };
    return s;
}

CaseReport run_crowd(std::uint64_t first, int count) {
    CaseReport all;
    all.name = "crowd";
    int drones = 0;
    int docked = 0;
    int in_conflict = 0;
    std::uint64_t conflict_ticks = 0;
    double nearest = flightweave::infinity;
    for (int k = 0; k < count; ++k) {
        const DockingScene s = scene_crowd(first + static_cast<std::uint64_t>(k));
        const DockingResult r = fly_docking(s);
        CaseReport one = judge(s, r);
        for (const DroneOutcome& d : r.drones) {
            ++drones;
            docked += d.state == FlightState::Excluded;
        }
        in_conflict += r.conflicts() > 0;
        conflict_ticks += r.conflicts();
        nearest = std::min(nearest, r.check.min_agent_gap);
        if (!one.passed()) all.text += one.text;
        for (Failure& f : one.failures) all.failures.push_back({f.check, s.name + ": " + f.detail});
    }
    char line[256];
    std::snprintf(line, sizeof line,
                  "  %d flights, %d of %d drones latched at the end, least gap of two %.2f m, %d "
                  "flights with %llu conflict ticks\n",
                  count, docked, drones, nearest, in_conflict,
                  static_cast<unsigned long long>(conflict_ticks));
    all.text += line;
    return all;
}

}  // namespace fwhost
