#include "flightweave_host/docking_trials.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <utility>

#include "docking_scene_tools.h"

namespace fwhost {

using namespace scene_tools;
using flightweave::Ability;
using flightweave::infinity;

namespace {

constexpr double pi = 3.14159265358979323846;

// --- Many flights as one case ------------------------------------------------------------------

class Batch {
public:
    explicit Batch(std::string name) { report_.name = std::move(name); }

    DockingResult fly(const DockingScene& scene) {
        DockingResult r = fly_docking(scene);
        const CaseReport one = judge(scene, r);
        ++flights_;
        for (std::size_t k = 0; k < docking_rule_count; ++k) {
            steps_[k] += r.check.count[k];
            by_rule_[k] += r.check.count[k] > 0;
        }
        conflict_ticks_ += r.conflicts();
        in_conflict_ += r.conflicts() > 0;
        agents_ = std::min(agents_, r.check.min_agent_gap);
        vessels_ = std::min(vessels_, r.check.min_vessel_gap);
        if (!one.passed()) {
            ++failed_;
            if (failed_ <= 3) report_.text += one.text;
            if (failed_ <= 12) {
                report_.failures.push_back(
                    {one.failures.front().check, scene.name + ": " + one.failures.front().detail});
            }
        }
        return r;
    }

    CaseReport done() {
        char line[256];
        std::snprintf(line, sizeof line,
                      "  %s: %d flights, %d failed; least gaps: agents %.3f m, vessels %.3f m; %llu "
                      "conflict ticks in %d flights",
                      report_.name.c_str(), flights_, failed_, agents_, vessels_,
                      static_cast<unsigned long long>(conflict_ticks_), in_conflict_);
        std::string all = line;
        for (std::size_t k = 0; k < docking_rule_count; ++k) {
            if (steps_[k] == 0) continue;
            std::snprintf(line, sizeof line, "; %s %llu steps in %d",
                          describe(static_cast<DockingRule>(k)),
                          static_cast<unsigned long long>(steps_[k]), by_rule_[k]);
            all += line;
        }
        report_.text += all + "\n";
        if (failed_ > 12) {
            report_.failures.push_back(
                {"flights", "and " + std::to_string(failed_ - 12) + " more of " +
                                std::to_string(flights_)});
        }
        return report_;
    }

private:
    CaseReport report_;
    int flights_ = 0;
    int failed_ = 0;
    int in_conflict_ = 0;
    std::uint64_t conflict_ticks_ = 0;
    std::array<std::uint64_t, docking_rule_count> steps_{};
    std::array<int, docking_rule_count> by_rule_{};
    double agents_ = infinity;
    double vessels_ = infinity;
};

// --- Engines that push and brake unequally --------------------------------------------------------
//
// Ability: max_acceleration in every direction that does not oppose the motion, max_braking in the
// one that does, and a box in body axes. MUST: with orders cut at every coordination tick from
// entry to latch the shoe never leaves its funnel and nothing touches (design-b.md, claim B), on the
// way there is no conflict, and a drone that has the same acceleration as another one and more brake
// gets ready wherever the other one does, within the three minutes of the flight: nothing the other
// one flies is out of its reach. Where the equal one is refused for good and told so, this one may
// be as well.

struct Place {
    const char* name;
    bool cassette;
    Vec3 spin;
};
constexpr Place places[] = {
    {"ball, still", false, {0, 0, 0}},
    {"ball, 0.10 rad/s", false, {0, 0, 0.10}},
    {"ball, 0.15 rad/s", false, {0, 0, 0.15}},
    {"cassette, 0.02 rad/s about its axis", true, {0, 0, 0.02}},
    {"cassette, 0.05 rad/s across", true, {0, 0.05, 0}},
    {"cassette, 0.08 rad/s about x", true, {0.08, 0, 0}},
};

DockingScene approach_to(const Place& place) {
    DockingScene s = scene_b01_approach(place.spin, {40, 20, 10});
    if (place.cassette) {
        s.vessels = {docking_cassette(place.spin)};
        // (One element at a time: given a list, GCC 13 with the address sanitizer warns of a copy
        // past its end that is not there.)
        s.sockets.clear();
        s.sockets.push_back(seat_below(1, 5, 5.55));
        s.drones.clear();
        s.drones.push_back(committed(docking_drone(1, {20, 10, -40}), 1));
    }
    s.name = place.name;
    s.duration = 180;
    s.expect = {};
    return s;
}

struct Engines {
    std::string name;
    Ability ability;
    Ability equal;  // the drone with the same in every direction that this one is no worse than
};

Ability engines(double acceleration, double braking) {
    Ability a = docking_drone(1, {}).agent.ability;
    a.max_acceleration = acceleration;
    a.max_braking = braking;
    return a;
}

Engines boxed(const std::string& name, double acceleration, double braking, Vec3 plus, Vec3 minus) {
    Engines e;
    e.name = name;
    e.ability = engines(acceleration, braking);
    e.ability.has_axis_limits = true;
    e.ability.axis_positive = plus;
    e.ability.axis_negative = minus;
    const double least = std::min({acceleration, braking, plus.x, plus.y, plus.z, minus.x, minus.y,
                                   minus.z});
    e.equal = engines(least, least);
    return e;
}

bool turned_down(Reason r) {
    return r == Reason::SpinTooFast || r == Reason::CannotDock || r == Reason::NoWayOut ||
           r == Reason::StagingTooClose;
}

CutOffReport cut_with(DockingScene s, const Ability& ability) {
    for (DroneSpec& d : s.drones) d.agent.ability = ability;
    CoreCoordinator core(s.config, docking_limits(s));
    core.enable_debug();
    return cut_off_everywhere(s, core, 1);
}

void judge_cuts(CaseReport& all, const std::string& name, const CutOffReport& cuts) {
    const DroneOutcome& d = cuts.flight.drones.front();
    char line[320];
    std::snprintf(line, sizeof line,
                  "  %s: entered %.1f s, ready %.1f s, %llu conflict ticks, %llu violations; cut at "
                  "%llu ticks: %llu broke a rule, %llu left the funnel, %llu touched, least room "
                  "%.4f m, hulls %.3f m%s%s\n",
                  name.c_str(), d.entered, d.ready,
                  static_cast<unsigned long long>(cuts.flight.conflicts()),
                  static_cast<unsigned long long>(cuts.flight.check.violations()),
                  static_cast<unsigned long long>(cuts.cuts),
                  static_cast<unsigned long long>(cuts.broken),
                  static_cast<unsigned long long>(cuts.left_funnel),
                  static_cast<unsigned long long>(cuts.touched), cuts.least_room, cuts.least_hull,
                  d.ready < 0 ? "; " : "", d.ready < 0 ? describe(d.reason) : "");
    all.text += line;
    if (cuts.flight.refused) {
        all.failures.push_back({"library", name + ": not flown"});
        return;
    }
    if (!cuts.flight.check.clean()) {
        all.failures.push_back({"checker", name + ": " + cuts.flight.check.first.front().text});
    }
    for (const Failure& f : cuts.flight.failures) {
        all.failures.push_back({f.check, name + ": " + f.detail});
    }
    if (cuts.broken > 0) {
        all.failures.push_back({"cut-offs", name + ": " + std::to_string(cuts.broken) + " of " +
                                                std::to_string(cuts.cuts) + ", least room " +
                                                num(cuts.least_room, 3) + " m, the first at " +
                                                num(cuts.worst_time) + " s: " +
                                                cuts.worst.first.front().text});
    }
}

CaseReport run_unequal(const Place& place, const std::string& name,
                       const std::vector<Engines>& all_engines) {
    CaseReport all;
    all.name = name;
    const DockingScene s = approach_to(place);
    Ability equal;
    double equal_ready = -1;
    for (const Engines& e : all_engines) {
        if (e.equal.max_acceleration != equal.max_acceleration) {
            equal = e.equal;
            const CutOffReport cuts = cut_with(s, equal);
            const std::string what = "equal engines of " + num(equal.max_acceleration, 1) + " m/s^2";
            judge_cuts(all, what, cuts);
            const DroneOutcome& d = cuts.flight.drones.front();
            equal_ready = d.ready;
            if (d.ready < 0 && !(d.entries == 0 && turned_down(d.reason))) {
                all.failures.push_back({"scene", what + ": neither ready nor turned down"});
            }
        }
        const CutOffReport cuts = cut_with(s, e.ability);
        judge_cuts(all, e.name, cuts);
        const DroneOutcome& d = cuts.flight.drones.front();
        if (equal_ready >= 0) {
            if (d.ready < 0) {
                all.failures.push_back({"scene", e.name + ": never ready (" + describe(d.reason) +
                                                     "); the equal one is at " +
                                                     num(equal_ready) + " s"});
            }
        } else if (d.ready < 0 && !(d.entries == 0 && turned_down(d.reason))) {
            all.failures.push_back({"scene", e.name + ": neither ready nor turned down"});
        }
    }
    return all;
}

std::vector<Engines> ratios(double acceleration) {
    std::vector<Engines> all;
    for (const double ratio : {1.5, 2.0, 3.0, 4.0, 6.0}) {
        all.push_back({num(acceleration, 1) + " and brake " + num(ratio * acceleration, 1) + " m/s^2",
                       engines(acceleration, ratio * acceleration),
                       engines(acceleration, acceleration)});
    }
    return all;
}

// In B01 and at the cassette seen from the docked drone the way out is along body -z or +z; so each
// side of the box is the weak one once.
std::vector<Engines> boxes() {
    return {
        boxed("weak along -z", 2.4, 2.4, {2.4, 2.4, 2.4}, {2.4, 2.4, 0.8}),
        boxed("weak along +z", 2.4, 2.4, {2.4, 2.4, 0.8}, {2.4, 2.4, 2.4}),
        boxed("weak to the sides", 2.4, 2.4, {0.8, 0.8, 2.4}, {0.8, 0.8, 2.4}),
        boxed("0.8 forward, brake 2.4, weak along x", 0.8, 2.4, {0.8, 2.4, 2.4}, {2.4, 2.4, 2.4}),
        boxed("six to one along -z", 3, 3, {3, 3, 3}, {3, 3, 0.5}),
        boxed("six to one along +z", 3, 3, {3, 3, 0.5}, {3, 3, 3}),
    };
}

// --- Thrust that answers late --------------------------------------------------------------------
//
// The pilot has a first-order lag, the Ability says so (response_time), and the orders are late by
// command_latency, which it says too. Exact measurements, no push. MUST: ready, within two minutes
// from 40 m; no conflict; orders cut at every tick, nothing broken. design-b.md, assumption 2: a
// pilot that answers no later than it says is covered.

void declare_lag(DockingScene& s, double lag) {
    s.pilot.thrust_lag = lag;
    for (DroneSpec& d : s.drones) d.agent.ability.response_time = lag;
}

CaseReport run_lag(const Place& place, double lag) {
    CaseReport all;
    all.name = "lag: " + std::string(place.name) + ", " + num(lag, 1) + " s";
    for (const int latency : {0, 1, 3}) {
        DockingScene s = approach_to(place);
        declare_lag(s, lag);
        declare_latency(s, latency);
        const CutOffReport cuts = cut_with(s, s.drones[0].agent.ability);
        const std::string name = "latency " + std::to_string(latency);
        judge_cuts(all, name, cuts);
        const double ready_at = cuts.flight.drones.front().ready;
        if (!(ready_at >= 0 && ready_at <= 120)) {
            all.failures.push_back({"scene", name + ": ready within 120 s, not " + num(ready_at)});
        }
    }
    return all;
}

// The numbers of the generators below, one after the other: never two in one expression.
class Dice {
public:
    explicit Dice(std::uint64_t seed) : state_(seed) {}
    double next() {  // [0, 1)
        state_ += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state_;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return static_cast<double>((z ^ (z >> 31)) >> 11) * 0x1.0p-53;
    }
    double in(double a, double b) { return a + (b - a) * next(); }
    bool chance(double p) { return next() < p; }
    int below(int n) { return static_cast<int>(next() * n); }
    Vec3 box(Vec3 from, Vec3 to) {
        const double x = in(from.x, to.x);
        const double y = in(from.y, to.y);
        const double z = in(from.z, to.z);
        return {x, y, z};
    }
    Vec3 direction() {
        for (;;) {
            const Vec3 v = box({-1, -1, -1}, {1, 1, 1});
            const double size = length(v);
            if (size > 0.1 && size <= 1) return v * (1.0 / size);
        }
    }

private:
    std::uint64_t state_;
};

// The frame of a school moves on: the host keeps it, the library only reads it.
void carry_frames(DockingSim& sim) {
    for (flightweave::Group& g : sim.groups()) {
        if (g.mode == flightweave::GroupMode::School) g.frame.position = g.frame.velocity * sim.time();
    }
}

// One goes in, another one flies past the vessel to a slot on its other side, close enough to come
// near the corridor and at a moment at which the first is in it. Some are called back meanwhile. MUST:
// all of the gap, no conflict, both get where they are sent.
DockingScene scene_passing(std::uint64_t seed, double lag, int latency) {
    Dice dice(seed * 104729 + 17);
    const double radius = dice.in(7, 12);
    const Vec3 about = dice.direction();
    const double rate = dice.in(0, 0.12);
    DockingScene s = one_vessel("passing " + std::to_string(seed), "past a corridor in use",
                                docking_ball(radius, about * rate));
    s.seed = seed + 1;
    s.sockets.push_back(socket_on_ball(1, {1, 0, 0}, radius));
    const Vec3 to_socket = dice.direction();
    const double out = dice.in(35, 60);
    s.drones.push_back(committed(docking_drone(1, to_socket * out), 1));
    // A frame that moves with the vessel and does not turn.
    flightweave::Group g;
    g.id = 1;
    g.mode = flightweave::GroupMode::School;
    g.frame.velocity = {3, 0, 0};
    s.groups.push_back(g);
    Vec3 from{};
    Vec3 to{};
    for (;;) {
        from = dice.direction() * 75;
        to = dice.direction() * 60;
        if (length(from - to) > 105 && length(from - s.drones[0].agent.position) > 20 &&
            length(to - s.drones[0].agent.position) > 20) {
            break;
        }
    }
    s.drones.push_back(docking_drone(2, from));
    on_slot(s.drones[1], 1, from);
    const double leaves = dice.in(2, 30);
    s.scripts.push_back({{"2 sets out", [leaves](DockingSim& sim) { return sim.time() >= leaves; },
                          [to](DockingSim& sim) { sim.agent(2).slot = to; }}});
    if (dice.chance(0.4)) {
        const double depth = dice.in(0.1, 5);
        const double pause = dice.in(2, 10);
        s.scripts.push_back(
            {{"1 is called back", [depth](DockingSim& sim) { return as_deep_as(sim, 1, depth); },
              [](DockingSim& sim) {
                  sim.set_mark("back", sim.time());
                  sim.withdraw(1);
              }},
             {"and sent again",
              [pause](DockingSim& sim) { return sim.time() > sim.mark("back") + pause; },
              [](DockingSim& sim) { sim.commit(1, 1); }}});
    }
    s.latch_after = 0;
    declare_lag(s, lag);
    declare_latency(s, latency);
    s.duration = 200;
    s.watch = carry_frames;
    s.done = [leaves, to](DockingSim& sim) {
        const BodyState& b = sim.body(2);  // its shoe is what goes to the slot
        const Vec3 off = b.position + rotate(b.orientation, sim.agent(2).control_point) -
                         sim.vessel_body(docking_owner).position - to;
        const bool there = sim.time() > leaves + 5 && length(off) < 1;
        if (there && sim.mark("there") < 0) sim.set_mark("there", sim.time());
        return is_latched(sim, 1) && sim.mark("there") >= 0;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        must(f, r.find(1)->latched >= 0, "1 docks within 200 s");
        must(f, r.mark("there") >= 0, "2 gets to its slot within 200 s");
    };
    return s;
}

CaseReport run_passing(std::uint64_t first, int count, double lag) {
    Batch batch("lag: one goes in, one flies past, " + num(lag, 1) + " s");
    for (int k = 0; k < count; ++k) {
        batch.fly(scene_passing(first + static_cast<std::uint64_t>(k), lag, k % 3));
    }
    return batch.done();
}

// Two flights of the older crowd in which two flying drones came to 0.39 and 0.53 m. MUST: what
// that crowd must, but for conflicts in the one with noise in it.
CaseReport run_pinned(std::uint64_t seed, bool noisy) {
    DockingScene s = scene_crowd(seed);
    if (noisy) s.conflicts_allowed = ~std::uint64_t{0};
    Batch batch("lag: crowd " + std::to_string(seed));
    batch.fly(s);
    return batch.done();
}

// --- A body that crosses the corridor ----------------------------------------------------------------
//
// It flies straight on at constant velocity and is in the snapshot from the start; in the seat there
// is room for it to pass. MUST: never nearer than 1 m to it, whatever the host does with the drone
// meanwhile, and no contact: staying in is free, so whoever comes too near had a choice (A5). Once
// it has passed the drone gets ready, or, called back for good, is outside. A conflict may be
// reported while the body stands in the way out: the way out is then not certified, and that is the
// truth (design-b.md, section 4.2).

enum class Call { Never, Back, BackAndAgain };

struct Crossing {
    double distance = 20;  // m from the centre of the vessel, on the axis of the socket
    double speed = 2.5;    // m/s, relative to the vessel
    double at = 30;        // s, when it is on the axis
    double lead = 3;       // s before that the drone is called back
    Call call = Call::Never;
    Vec3 along{0.1, 0.2, 1};
    double spin = 0;  // rad/s, of the vessel, about z
};

DockingScene scene_crossing(const Crossing& c) {
    DockingScene s = scene_b01_approach({0, 0, c.spin}, {40, 5, 5});
    s.name = num(c.distance, 0) + " m out at " + num(c.speed, 1) + " m/s, on the axis at " +
             num(c.at, 0) + " s" +
             (c.call == Call::Never ? "" : ", called back " + num(c.lead, 0) + " s before");
    s.what = "a body of 2 m crosses the corridor";
    VesselSpec body = docking_ball(2, {});
    body.id = 200;
    const Vec3 home = s.vessels[0].start.velocity;
    const Vec3 way = unit(c.along);
    const Vec3 point = rotate(rotation({0, 0, c.spin * c.at}), Vec3{c.distance, 0, 0});
    body.start.velocity = home + way * c.speed;
    body.start.position = point - way * (c.speed * c.at);
    s.vessels.push_back(body);
    if (c.call != Call::Never) {
        HostScript script = {{"called back",
                              [c](DockingSim& sim) { return sim.time() > c.at - c.lead; },
                              [](DockingSim& sim) { sim.withdraw(1); }}};
        if (c.call == Call::BackAndAgain) {
            script.push_back({"sent again",
                              [c](DockingSim& sim) { return sim.time() > c.at - c.lead + 2; },
                              [](DockingSim& sim) { sim.commit(1, 1); }});
        }
        s.scripts = {script};
    }
    s.conflicts_allowed = ~std::uint64_t{0};
    s.watch = [c](DockingSim& sim) {
        if (sim.time() < c.at + 8 || sim.mark("settled") >= 0) return;
        const bool settled = c.call == Call::Back ? !in_corridor(sim, 1) : ready(sim, 1);
        if (settled) sim.set_mark("settled", sim.time());
    };
    s.duration = c.at + 120;
    s.done = [](DockingSim& sim) {
        return sim.mark("settled") >= 0 && sim.time() > sim.mark("settled") + 5;
    };
    s.expect = [c](const DockingResult& r, Failures& f) {
        must(f, r.mark("settled") >= 0,
             c.call == Call::Back ? "it is outside within two minutes of the crossing"
                                  : "it is ready within two minutes of the crossing");
    };
    return s;
}

const char* describe_call(Call call) {
    switch (call) {
        case Call::Never: return "left alone";
        case Call::Back: return "called back";
        case Call::BackAndAgain: return "called back and sent again";
    }
    return "?";
}

CaseReport run_crossing(Call call, double speed, Vec3 along, double spin) {
    Batch batch("crossing: " + std::string(describe_call(call)) + ", " + num(speed, 1) + " m/s" +
                (along.x < 0 ? ", slanting in" : "") +
                (spin != 0 ? ", w = " + num(spin) : std::string()));
    const std::vector<double> leads =
        call == Call::Never ? std::vector<double>{0} : std::vector<double>{2, 3, 5};
    for (const double distance : {19.0, 20.0, 21.0, 22.0, 23.0, 26.0}) {
        for (double at = 16; at < 37; at += call == Call::Never ? 1 : 3) {
            for (const double lead : leads) {
                batch.fly(scene_crossing({distance, speed, at, lead, call, along, spin}));
            }
        }
    }
    return batch.done();
}

// The body comes late: the drone has long been ready in the socket, and the body passes over the
// place it is in. Whoever stays there is run over, so it has to leave in time, and not to change its
// mind on the way (design-b.md, section 4.2). Eleven of 12,000 random crossings.
CaseReport run_crossing_a_ready_one() {
    Batch batch("crossing: over one that is ready");
    std::vector<Crossing> all;
    all.push_back({17.1, 1.95, 44.0, 3, Call::Never, {-0.53, 0.81, -0.04}, 0});
    all.push_back({19.0, 2.30, 41.5, 3, Call::Never, {-0.13, -0.91, -0.88}, 0.032});
    all.push_back({17.1, 2.52, 43.9, 3, Call::Never, {-0.17, -0.83, -0.28}, 0.051});
    all.push_back({23.9, 3.33, 37.6, 3, Call::Never, {-0.05, -0.82, 0.00}, 0.033});
    all.push_back({20.8, 2.36, 40.3, 3, Call::Never, {-0.23, -0.81, -0.07}, 0.032});
    all.push_back({18.9, 1.32, 36.2, 3, Call::Never, {-0.46, -0.19, 0.14}, 0});
    all.push_back({17.1, 2.78, 40.7, 3, Call::Never, {-0.34, -0.30, 0.28}, 0.041});
    all.push_back({29.0, 2.55, 36.3, 3, Call::Never, {0.28, -0.56, -0.12}, 0.061});
    all.push_back({19.5, 1.50, 44.6, 3, Call::Never, {0.32, -0.74, 0.63}, 0.049});
    all.push_back({25.0, 3.05, 43.1, 3, Call::Never, {-0.34, 0.08, 0.03}, 0});
    all.push_back({22.5, 1.53, 42.8, 3, Call::Never, {-0.55, -0.19, -0.07}, 0});
    for (const Crossing& c : all) {
        batch.fly(scene_crossing(c));
    }
    return batch.done();
}

// --- Escorts beside a vessel in use -----------------------------------------------------------------
//
// Members of a formation around the vessel, each on a slot that release A holds without a word, and a
// drone that is sent to the socket. MUST: it gets ready, in four minutes at the latest (without an
// escort it takes one), without a conflict for anybody and with all of the gap. A formation that
// belongs to the vessel is the library's to move; nobody else is asked to.

struct Escort {
    double distance = 16;  // m, slot from the centre
    double angle = 30;     // degrees, slot from the axis of the socket
    double round = 90;     // degrees, about the axis; 90: along the spin
    double spin = 0;       // rad/s about z, across the axis
    int count = 1;         // evenly round the axis
    double strength = 2;   // m/s^2
};

DockingScene scene_escorted(const Escort& e) {
    DockingScene s = scene_b01_approach({0, 0, e.spin}, {-20, 60, 10});
    s.name = "slot at " + num(e.distance, 1) + " m, " + num(e.angle, 0) + " and " +
             num(e.round, 0) + " degrees";
    s.what = "an escort holds a slot beside the vessel";
    s.groups.push_back(escort(70, docking_owner));
    for (int k = 0; k < e.count; ++k) {
        const double off = e.angle * pi / 180;
        const double round = (e.round + 360.0 * k / e.count) * pi / 180;
        const Vec3 slot = Vec3{std::cos(off), std::sin(off) * std::cos(round),
                               std::sin(off) * std::sin(round)} *
                          e.distance;
        const Vec3 rides = cross(s.vessels[0].start.angular_velocity, slot);
        DroneSpec d = docking_drone(static_cast<Id>(50 + k), slot,
                                    s.vessels[0].start.velocity + rides);
        d.agent.ability.max_acceleration = d.agent.ability.max_braking = e.strength;
        on_slot(d, 70, slot);
        s.drones.push_back(d);
    }
    s.duration = 240;
    s.done = [](DockingSim& sim) { return ready(sim, 1); };
    s.expect = [](const DockingResult& r, Failures& f) {
        const DroneOutcome& d = *r.find(1);
        must(f, d.ready >= 0,
             std::string("ready within 240 s, not still ") + describe(d.phase) + ", " +
                 describe(d.reason));
    };
    return s;
}

CaseReport run_escorts(double spin, double round) {
    Batch batch("escort: w = " + num(spin) + (round == 0 ? ", in the plane of the spin" : ""));
    for (const double distance : {14.8, 16.0, 18.0, 22.0}) {
        for (const double angle : {0.0, 10.0, 20.0, 30.0, 40.0, 60.0, 90.0, 150.0}) {
            batch.fly(scene_escorted({distance, angle, round, spin, 1, 2}));
        }
    }
    return batch.done();
}

CaseReport run_escorts_of(int count, double strength) {
    Batch batch("escort: " + std::to_string(count) + " with " + num(strength, 1) + " m/s^2");
    for (const double spin : {0.0, 0.05}) {
        for (const double distance : {16.0, 18.0, 22.0}) {
            for (const double angle : {40.0, 60.0, 90.0}) {
                // Neighbours keep what the style asks for.
                const double apart = 2 * distance * std::sin(angle * pi / 180) *
                                     (count > 1 ? std::sin(pi / count) : 1.0);
                if (count > 1 && apart < 11) continue;
                DockingScene s = scene_escorted({distance, angle, 45, spin, count, strength});
                s.name += ", w = " + num(spin);
                batch.fly(s);
            }
        }
    }
    return batch.done();
}

// --- Bystanders without a goal -----------------------------------------------------------------------
//
// An agent nobody has told anything stands beside the vessel, at rest with it. The library does not
// move it. MUST: the drone docks round it, or waits and is told who is in the way; no conflict;
// when it has been sent away at last the drone gets ready within two minutes.

constexpr double bystander_leaves = 120;  // s

DockingScene scene_bystander(double distance, double angle, double round, double spin) {
    DockingScene s = scene_b01_approach({0, 0, spin}, {60, 30, 10});
    s.name = "one at " + num(distance, 0) + " m, " + num(angle, 0) + " and " + num(round, 0) +
             " degrees, w = " + num(spin);
    s.what = "an agent without a goal beside the vessel";
    const double off = angle * pi / 180;
    const double about = round * pi / 180;
    const Vec3 place = Vec3{std::cos(off), std::sin(off) * std::cos(about),
                            std::sin(off) * std::sin(about)} *
                       distance;
    s.drones.push_back(docking_drone(50, place));
    s.watch = [place](DockingSim& sim) {
        const flightweave::Guidance& g = sim.order(1);
        if (sim.time() > bystander_leaves - 20 && sim.time() < bystander_leaves &&
            g.limiting_kind == Entity::Agent && g.limiting_id == 50) {
            sim.set_mark("named", sim.time());
        }
        if (sim.time() < bystander_leaves || sim.mark("sent away") >= 0) return;
        sim.set_mark("sent away", sim.time());
        sim.expect(sim.mark("named") >= 0,
                   std::string("who still waits at 120 s has been told that 50 is in the way, not ") +
                       describe(g.reason) + " and " + std::to_string(g.limiting_id));
        sim.agent(50).has_destination = true;
        sim.agent(50).destination =
            sim.body(50).position + Vec3{360, 0, 0} + unit(place + Vec3{0, 0, 1}) * 90;
    };
    s.duration = bystander_leaves + 120;
    s.done = [](DockingSim& sim) { return ready(sim, 1); };
    s.expect = [](const DockingResult& r, Failures& f) {
        must_get_ready(f, r, 1, bystander_leaves + 120);
    };
    return s;
}

CaseReport run_bystanders(double spin) {
    Batch batch("bystander: w = " + num(spin));
    for (const double distance : {15.0, 17.0, 20.0, 25.0, 32.0}) {
        for (const double angle : {0.0, 15.0, 30.0, 60.0, 120.0}) {
            for (const double round : {0.0, 90.0}) {
                if (angle == 0 && round > 0) continue;
                batch.fly(scene_bystander(distance, angle, round, spin));
            }
        }
    }
    return batch.done();
}

// --- Crews that leave past a bystander ------------------------------------------------------------------
//
// All of a crew are told to withdraw on one tick, and an agent without a goal stands below them. MUST:
// no conflict and all of the gap; on every tick on which a release is withheld the order says why, and
// names somebody ("Identify offending IDs"; the first answers may be two ticks late); the bystander is
// sent away after 90 s, and all four are out within two minutes of that.

DockingScene scene_crew_past(bool shared, double spin, int latency, Vec3 bystander) {
    DockingScene s = one_vessel(std::string("crew") + (shared ? ", one corridor" : "") + ", w = " +
                                    num(spin) + ", latency " + std::to_string(latency) +
                                    ", one at (" + num(bystander.x, 0) + ", " +
                                    num(bystander.y, 0) + ", " + num(bystander.z, 0) + ")",
                                "four withdraw on one tick", docking_cassette({0, 0, spin}));
    const Vec3 seats[4] = {{5, 5.55, 0}, {-5, 5.55, 0}, {5, -5.55, 0}, {-5, -5.55, 0}};
    for (std::size_t i = 0; i < 4; ++i) {
        Socket k = seat_below(i + 1, seats[i].x, seats[i].y);
        if (shared) k.corridor = 5;
        s.sockets.push_back(k);
        s.drones.push_back(latched_drone(i + 1, i + 1, DockingCommand::Withdraw));
    }
    s.drones.push_back(docking_drone(50, bystander));
    declare_latency(s, latency);
    s.watch = [](DockingSim& sim) {
        for (Id id = 1; id <= 4; ++id) {
            const flightweave::Guidance& g = sim.order(id);
            if (sim.coordination_tick() < 3 || !is_latched(sim, id) ||
                g.phase == Phase::ReadyToRelease) {
                continue;
            }
            const bool told = g.reason != Reason::None && g.reason != Reason::NotGuided &&
                              g.limiting_id != no_id;
            const std::string key = told ? "withheld, told" : "withheld, not told";
            sim.set_mark(key, std::max(sim.mark(key), 0.0) + 1);
        }
    };
    s.scripts = {{{"the bystander is sent away", [](DockingSim& sim) { return sim.time() >= 90; },
                   [](DockingSim& sim) {
                       sim.agent(50).has_destination = true;
                       sim.agent(50).destination =
                           sim.body(50).position + Vec3{450, 0, -20} +
                           unit(Vec3{sim.body(50).position.x - sim.vessel_body(docking_owner).position.x,
                                     sim.body(50).position.y, -3}) *
                               80;
                   }}}};
    s.duration = 210;
    s.done = [](DockingSim& sim) {
        for (Id id = 1; id <= 4; ++id) {
            const DroneOutcome& o = sim.outcome(id);
            if (o.released < 0 || o.left < o.released) return false;
        }
        return sim.time() > 92;
    };
    s.expect = [](const DockingResult& r, Failures& f) {
        int out = 0;
        for (Id id = 1; id <= 4; ++id) out += r.find(id)->left > r.find(id)->released;
        must(f, out == 4, "all four are out, not " + std::to_string(out));
        must(f, r.mark("withheld, not told") <= 0,
             "a release that is withheld says why and names who is in the way, not nothing on " +
                 num(r.mark("withheld, not told"), 0) + " orders");
    };
    return s;
}

CaseReport run_crews(bool shared) {
    Batch batch(shared ? "crew: past a bystander, one corridor" : "crew: past a bystander");
    for (const double spin : {0.0, 0.05}) {
        for (const int latency : {0, 2}) {
            for (const Vec3 place : {Vec3{0, 0, -22}, Vec3{0, 0, -28}, Vec3{5, 5.55, -25},
                                     Vec3{5, 5.55, -32}, Vec3{16, 0, -20}, Vec3{0, 22, -12}}) {
                batch.fly(scene_crew_past(shared, spin, latency, place));
            }
        }
    }
    return batch.done();
}

}  // namespace

std::vector<DockingCase> docking_trials() {
    std::vector<DockingCase> cases;
    const auto add = [&cases](std::string name, std::string must_show,
                              std::function<CaseReport()> run) {
        cases.push_back({std::move(name), std::move(must_show), std::move(run)});
    };
    for (const Place& place : places) {
        for (const double acceleration : {0.6, 1.0, 2.0}) {
            const std::string name =
                "unequal: " + std::string(place.name) + ", " + num(acceleration, 1) + " m/s^2";
            add(name, "more brake than thrust, cut at every tick: nobody leaves the funnel",
                [place, name, acceleration] {
                    return run_unequal(place, name, ratios(acceleration));
                });
        }
        const std::string name = "unequal: " + std::string(place.name) + ", limits by axis";
        add(name, "one weak side, cut at every tick: nobody leaves the funnel",
            [place, name] { return run_unequal(place, name, boxes()); });
    }
    for (const Place& place : {places[1], places[4]}) {
        for (const double lag : {0.1, 0.2, 0.3}) {
            add("lag: " + std::string(place.name) + ", " + num(lag, 1) + " s",
                "ready, no conflict, cut at every tick: nobody leaves the funnel",
                [place, lag] { return run_lag(place, lag); });
        }
    }
    for (const double lag : {0.0, 0.1, 0.2, 0.3}) {
        add("lag: one goes in, one flies past, " + num(lag, 1) + " s", "1 m and no conflict",
            [lag] { return run_passing(1, 150, lag); });
    }
    add("lag: crowd 6601", "1 m and no conflict", [] { return run_pinned(6601, false); });
    add("lag: crowd 13167", "1 m", [] { return run_pinned(13167, true); });

    const Vec3 across{0.1, 0.2, 1};
    const Vec3 slanting{-0.6, 0.2, 1};
    for (const Call call : {Call::Never, Call::Back, Call::BackAndAgain}) {
        for (const double speed : {1.0, 2.5, 4.0, 6.0}) {
            add("crossing: " + std::string(describe_call(call)) + ", " + num(speed, 1) + " m/s",
                "never nearer than 1 m",
                [call, speed, across] { return run_crossing(call, speed, across, 0); });
        }
        add("crossing: " + std::string(describe_call(call)) + ", slanting in",
            "never nearer than 1 m",
            [call, slanting] { return run_crossing(call, 2.5, slanting, 0); });
        add("crossing: " + std::string(describe_call(call)) + ", w = 0.05",
            "never nearer than 1 m",
            [call, across] { return run_crossing(call, 2.5, across, 0.05); });
    }
    add("crossing: over one that is ready", "never nearer than 1 m", run_crossing_a_ready_one);

    for (const double spin : {0.0, 0.02, 0.05, 0.1}) {
        add("escort: w = " + num(spin), "the drone docks, wherever the escort's slot is",
            [spin] { return run_escorts(spin, 90); });
        if (spin == 0) continue;
        add("escort: w = " + num(spin) + ", in the plane of the spin",
            "the drone docks, wherever the escort's slot is", [spin] { return run_escorts(spin, 0); });
    }
    for (const auto& many : {std::pair{1, 0.5}, std::pair{2, 2.0}, std::pair{3, 2.0},
                             std::pair{4, 1.0}}) {
        const int count = many.first;
        const double strength = many.second;
        add("escort: " + std::to_string(count) + " with " + num(strength, 1) + " m/s^2",
            "the drone docks, however many there are and however weak",
            [count, strength] { return run_escorts_of(count, strength); });
    }
    for (const double spin : {0.0, 0.05}) {
        add("bystander: w = " + num(spin), "it docks, or is told who is in the way",
            [spin] { return run_bystanders(spin); });
    }
    add("crew: past a bystander", "all get out, and who waits is told why",
        [] { return run_crews(false); });
    add("crew: past a bystander, one corridor", "all get out, and who waits is told why",
        [] { return run_crews(true); });
    return cases;
}

// --- The wide crowd ---------------------------------------------------------------------------------

namespace {

// What the host does with one drone. Where it stands is kept in the marks of the flight.
struct Programme {
    enum class Turn { None, Back, Forgotten, Elsewhere };
    Id drone = no_id;
    Id first = no_id;   // socket
    Id second = no_id;  // from the change on; the same one, or one that nobody else has
    double starts = 0;  // s
    Turn turn = Turn::None;
    double turn_after = never;   // s after it was sent ..
    double turn_depth = -1;      // .. or when it is this deep, m
    double pause = 0;            // s until it is sent again
    double undocks_after = never;  // s after the latch
    bool returns = true;           // then; if not it is sent away
    double away = 15;              // s until it is sent back, or away
    Vec3 refuge{};                 // m, slot of the group of passers-by
};

constexpr Id passing_group = 60;

enum : int { Waiting, Sent, CalledBack, SentAgain, Docked, Leaving, Returning, GoneAway, Home };

void run_programme(DockingSim& sim, const Programme& p) {
    const std::string key = std::to_string(p.drone);
    const double now = sim.time();
    const int at = static_cast<int>(std::max(sim.mark("at " + key), 0.0));
    const auto go = [&](int next) { sim.set_mark("at " + key, next); };
    const auto send = [&](Id socket, int next) {
        sim.commit(p.drone, socket);
        sim.set_mark("sent " + key, now);
        go(next);
    };
    const auto arrived = [&](const char* what) {
        sim.set_mark(what + key, sim.outcome(p.drone).latched - sim.mark("sent " + key));
    };
    switch (at) {
        case Waiting:
            if (now >= p.starts) send(p.first, Sent);
            return;
        case Sent:
            if (is_latched(sim, p.drone)) {
                arrived("took ");
                go(Docked);
                return;
            }
            if (p.turn == Programme::Turn::None || now > wide_crowd_quiet - 20) return;
            if (now > sim.mark("sent " + key) + p.turn_after ||
                as_deep_as(sim, p.drone, p.turn_depth)) {
                sim.set_mark("again " + key, now + p.pause);
                if (p.turn == Programme::Turn::Elsewhere) {
                    send(p.second, SentAgain);
                    return;
                }
                if (p.turn == Programme::Turn::Back) sim.withdraw(p.drone);
                if (p.turn == Programme::Turn::Forgotten) sim.forget(p.drone);
                go(CalledBack);
            }
            return;
        case CalledBack:
            if (now >= sim.mark("again " + key)) send(p.second, SentAgain);
            return;
        case SentAgain:
            if (is_latched(sim, p.drone)) {
                arrived("took ");
                go(Docked);
            }
            return;
        case Docked:
            if (p.undocks_after < never && now > sim.outcome(p.drone).latched + p.undocks_after) {
                sim.withdraw(p.drone);
                go(Leaving);
            }
            return;
        case Leaving:
            if (is_latched(sim, p.drone) || now < sim.outcome(p.drone).released + p.away) return;
            if (p.returns) {
                send(sim.agent(p.drone).docking.socket, Returning);
            } else {
                sim.forget(p.drone);
                sim.agent(p.drone).group = passing_group;
                sim.agent(p.drone).has_slot = true;
                sim.agent(p.drone).slot = p.refuge;
                go(GoneAway);
            }
            return;
        case Returning:
            if (is_latched(sim, p.drone)) {
                arrived("took again ");
                go(Home);
            }
            return;
        default: return;
    }
}

bool programme_done(const DockingSim& sim, const Programme& p) {
    const int at = static_cast<int>(sim.mark("at " + std::to_string(p.drone)));
    return at == Home || at == GoneAway || (at == Docked && p.undocks_after == never);
}

// Lost or not, the same for every run of a seed: no state, so that a flight can be branched.
bool lost(std::uint64_t seed, flightweave::Tick tick, Id drone, double share) {
    Dice dice(seed * 1000003 + tick * 8191 + drone * 131);
    dice.next();
    return dice.next() < share;
}

Ability draw_ability(Dice& dice) {
    Ability a = docking_drone(1, {}).agent.ability;
    a.max_speed = dice.in(6, 18);
    a.max_acceleration = dice.in(0.8, 3);
    const bool brakes_harder = dice.chance(0.5);
    const double ratio = dice.in(1, 5);
    a.max_braking = brakes_harder ? std::min(a.max_acceleration * ratio, 6.0) : a.max_acceleration;
    a.turn_rate = dice.in(0.2, 0.5);
    a.turn_acceleration = dice.in(0.3, 0.8);
    const bool boxed = dice.chance(0.2);
    const int face = dice.below(6);
    const double weak = dice.in(0.4, 1);
    if (boxed) {
        const double strong = std::max(a.max_acceleration, a.max_braking);
        double sides[6] = {strong, strong, strong, strong, strong, strong};
        sides[face] = a.max_acceleration * weak;
        a.has_axis_limits = true;
        a.axis_positive = {sides[0], sides[1], sides[2]};
        a.axis_negative = {sides[3], sides[4], sides[5]};
    }
    return a;
}

// Distance of a point from the way a body goes in the first `until` seconds.
double miss(Vec3 point, Vec3 from, Vec3 velocity, double until) {
    const Vec3 r = point - from;
    const double t = std::clamp(dot(r, velocity) / dot(velocity, velocity), 0.0, until);
    return length(r - velocity * t);
}

}  // namespace

DockingScene scene_wide_crowd(std::uint64_t seed) {
    Dice dice(seed * 15485863 + 101);
    DockingScene s;
    s.name = "wide " + std::to_string(seed);
    s.seed = seed + 1;
    const bool drifts = dice.chance(0.5);
    const double drift = dice.in(0, 5);
    const Vec3 home = dice.direction() * (drifts ? drift : 0.0);  // all of it moves like this

    // The vessels.
    const int vessels = 1 + dice.below(2);
    std::vector<std::vector<Id>> seats;
    Id next_socket = 1;
    for (int v = 0; v < vessels; ++v) {
        const bool box = dice.chance(0.3);
        const double radius = dice.in(7, 14);
        const bool still = dice.chance(0.2);
        const double rate = dice.in(0, box ? 0.1 : 0.16);
        const Vec3 about = dice.direction();
        const Vec3 spin = about * (still ? 0.0 : rate);
        VesselSpec b = box ? docking_cassette(spin, home) : docking_ball(radius, spin, home);
        b.id = static_cast<Id>(100 + v);
        b.start.position = dice.box({v * 80.0, -10, -10}, {v * 80.0 + 10, 10, 10});
        const std::size_t wanted = static_cast<std::size_t>(1 + dice.below(4));
        const bool shared = dice.chance(0.3);
        std::vector<Socket> sockets;
        if (box) {
            const Vec3 below[4] = {{5, 5.55, 0}, {-5, 5.55, 0}, {5, -5.55, 0}, {-5, -5.55, 0}};
            const int from = dice.below(4);
            for (std::size_t k = 0; k < wanted; ++k) {
                const Vec3 at = below[(static_cast<std::size_t>(from) + k) % 4];
                sockets.push_back(seat_below(no_id, at.x, at.y));
            }
        } else {
            for (int k = 0; k < 200 && sockets.size() < wanted; ++k) {
                const Vec3 d = dice.direction();
                // Far enough apart that two docked spheres keep the gap.
                const bool room = std::none_of(
                    sockets.begin(), sockets.end(), [&](const Socket& e) {
                        return length(e.axis - d) * (b.radius + 1.67) < 8.5;
                    });
                if (room) sockets.push_back(socket_on_ball(no_id, d, b.radius));
            }
        }
        seats.emplace_back();
        for (Socket& k : sockets) {
            k.id = next_socket++;
            k.owner = b.id;
            if (shared) k.corridor = static_cast<Id>(500 + v);
            s.sockets.push_back(k);
            seats.back().push_back(k.id);
        }
        s.vessels.push_back(b);
    }

    const auto away_from_vessels = [&s](Vec3 at, double more) {
        return std::all_of(s.vessels.begin(), s.vessels.end(), [&](const VesselSpec& v) {
            return length(at - v.start.position) >= v.radius + more;
        });
    };
    const auto away_from_drones = [&s](Vec3 at, double keep) {
        return std::all_of(s.drones.begin(), s.drones.end(), [&](const DroneSpec& d) {
            return length(at - d.agent.position) >= keep;
        });
    };

    // Who is to dock, and with what programme.
    std::vector<Id> free;
    for (const Socket& k : s.sockets) free.push_back(k.id);
    for (std::size_t i = free.size(); i > 1; --i) {
        std::swap(free[i - 1], free[static_cast<std::size_t>(dice.below(static_cast<int>(i)))]);
    }
    const int crew = 1 + dice.below(std::min<int>(6, static_cast<int>(free.size())));
    std::size_t spare = static_cast<std::size_t>(crew);
    int turned = 0;
    int undocked = 0;
    int moved = 0;
    int uneven = 0;
    int boxed = 0;
    std::vector<Programme> programmes;
    for (int i = 0; i < crew; ++i) {
        const Id id = static_cast<Id>(i + 1);
        Vec3 at{};
        for (int k = 0; k < 1000; ++k) {
            at = dice.box({-60, -60, -50}, {vessels * 80.0 + 10, 60, 50});
            if (away_from_vessels(at, 18) && away_from_drones(at, 12)) break;
        }
        DroneSpec d = docking_drone(id, at, home);
        d.agent.ability = draw_ability(dice);
        d.agent.priority = dice.below(3);
        uneven += d.agent.ability.max_braking != d.agent.ability.max_acceleration;
        boxed += d.agent.ability.has_axis_limits;
        s.drones.push_back(d);

        Programme p;
        p.drone = id;
        p.first = p.second = free[static_cast<std::size_t>(i)];
        const bool later = dice.chance(0.4);
        const double start = dice.in(0, 40);
        p.starts = later ? start : 0;
        const double kind = dice.next();
        const bool by_depth = dice.chance(0.5);
        const double after = dice.in(8, 60);
        const double depth = dice.in(0.05, 6);
        p.pause = dice.in(1, 25);
        const bool elsewhere = dice.chance(0.4);
        if (kind < 0.55) {
            p.turn = kind < 0.35   ? Programme::Turn::Back
                     : kind < 0.45 ? Programme::Turn::Forgotten
                                   : Programme::Turn::Elsewhere;
            (by_depth ? p.turn_depth : p.turn_after) = by_depth ? depth : after;
            if ((elsewhere || p.turn == Programme::Turn::Elsewhere) && spare < free.size()) {
                p.second = free[spare++];
                ++moved;
            } else if (p.turn == Programme::Turn::Elsewhere) {
                p.turn = Programme::Turn::Back;
            }
            ++turned;
        }
        const bool undocks = dice.chance(0.35);
        const double stays = dice.in(1, 15);
        p.away = dice.in(8, 30);
        p.returns = dice.chance(0.7);
        if (undocks) {
            p.undocks_after = stays;
            ++undocked;
        }
        p.refuge = Vec3{-40.0 - 15 * i, 95, 40};
        programmes.push_back(p);
    }

    // Who else is about.
    flightweave::Group passing;
    passing.id = passing_group;
    passing.mode = flightweave::GroupMode::School;
    passing.frame.velocity = home;
    s.groups.push_back(passing);
    Id next_id = 50;
    int escorts = 0;
    const bool escorted = dice.chance(0.4);
    const int drawn_escorts = 1 + dice.below(3);
    const int wanted_escorts = escorted ? drawn_escorts : 0;
    std::vector<bool> led(s.vessels.size(), false);
    for (int k = 0; k < wanted_escorts; ++k) {
        const std::size_t v = static_cast<std::size_t>(dice.below(vessels));
        const VesselSpec& b = s.vessels[v];
        for (int attempt = 0; attempt < 200; ++attempt) {
            const double distance = b.radius + 4.55 + dice.in(0.25, 10);
            const Vec3 slot = dice.direction() * distance;
            const Ability ability = draw_ability(dice);
            const Vec3 at = b.start.position + slot;
            if (!away_from_drones(at, 11)) continue;
            const Id group = static_cast<Id>(70 + v);
            DroneSpec d = docking_drone(next_id++, at,
                                        home + cross(b.start.angular_velocity, slot));
            d.agent.ability = ability;
            on_slot(d, group, slot);
            s.drones.push_back(d);
            if (!led[v]) s.groups.push_back(escort(group, b.id));
            led[v] = true;
            ++escorts;
            break;
        }
    }
    const bool watched = dice.chance(0.35);
    const int drawn_bystanders = 1 + dice.below(2);
    const int bystanders = watched ? drawn_bystanders : 0;
    std::vector<Id> idle;
    for (int k = 0; k < bystanders; ++k) {
        const std::size_t v = static_cast<std::size_t>(dice.below(vessels));
        const VesselSpec& b = s.vessels[v];
        for (int attempt = 0; attempt < 200; ++attempt) {
            const double distance = b.radius + 4.55 + dice.in(0.3, 15);
            const Vec3 at = b.start.position + dice.direction() * distance;
            if (!away_from_drones(at, 11) || !away_from_vessels(at, 4.85)) continue;
            idle.push_back(next_id);
            s.drones.push_back(docking_drone(next_id++, at, home));
            break;
        }
    }
    const bool passed_by = dice.chance(0.35);
    const int drawn_passers = 1 + dice.below(3);
    const int passers = passed_by ? drawn_passers : 0;
    const Vec3 middle{vessels > 1 ? 45.0 : 5.0, 0, 0};
    const double leaves = dice.in(0, 60);
    int passing_by = 0;
    Vec3 step{};
    if (passers > 0) {
        for (int attempt = 0; attempt < 500 && passing_by == 0; ++attempt) {
            const Vec3 one_side = dice.direction();
            const Vec3 other_side = dice.direction();
            const double from_far = dice.in(85, 110);
            const double to_far = dice.in(85, 110);
            const Vec3 from = middle + one_side * from_far;
            const Vec3 to = middle + other_side * to_far;
            if (length(to - from) < 130) continue;
            const Vec3 apart{0, 0, 12};
            bool room = true;
            for (int k = 0; k < passers; ++k) {
                const Vec3 start = from + apart * k;
                const Vec3 end = to + apart * k;
                room = room && away_from_drones(start, 14) && away_from_vessels(start, 30) &&
                       away_from_vessels(end, 30) && length(end - Vec3{-80, 95, 40}) > 70;
            }
            if (!room) continue;
            step = to - from;
            for (int k = 0; k < passers; ++k) {
                DroneSpec d = docking_drone(next_id++, from + apart * k, home);
                on_slot(d, passing_group, from + apart * k);
                s.drones.push_back(d);
                ++passing_by;
            }
        }
    }

    // What crosses. It leaves room for whoever is docked, and is in sight from the start.
    const bool crossed = dice.chance(0.4);
    const int drawn_bodies = 1 + dice.below(2);
    const int wanted_bodies = crossed ? drawn_bodies : 0;
    int bodies = 0;
    for (int k = 0; k < wanted_bodies; ++k) {
        const VesselSpec& b = s.vessels[static_cast<std::size_t>(dice.below(vessels))];
        const Vec3 centre = b.start.position;
        for (int attempt = 0; attempt < 500; ++attempt) {
            const double radius = dice.in(1, 4);
            const double past = b.radius + 4.97 + radius + dice.in(1.5, 14);
            const Vec3 side = dice.direction();
            const Vec3 way = dice.direction();
            const Vec3 across = way - side * dot(way, side);
            const double speed = dice.in(1, 7);
            const double when = dice.in(12, wide_crowd_quiet - 25);
            const bool traffic = dice.chance(0.5);
            if (length(across) < 0.2) continue;
            const Vec3 velocity = unit(across) * speed;
            const Vec3 from = centre + side * past - velocity * when;
            const bool clear =
                std::all_of(s.vessels.begin(), s.vessels.end(),
                            [&](const VesselSpec& v) {
                                return miss(v.start.position, from, velocity, 1000) >=
                                       v.radius + 4.97 + radius + 1.4;
                            }) &&
                away_from_drones(from, radius + 25) &&
                length(from - centre) > b.radius + radius + 25;
            if (!clear) continue;
            VesselSpec body = docking_ball(radius, {}, home + velocity);
            body.id = static_cast<Id>(200 + k);
            body.kind = traffic ? flightweave::ContactKind::Traffic
                                : flightweave::ContactKind::Obstacle;
            body.start.position = from;
            s.vessels.push_back(body);
            ++bodies;
            break;
        }
    }

    // The link, the engines, the measurements.
    const int latency = dice.below(4);
    const bool lags = dice.chance(0.6);
    const double drawn_lag = dice.in(0.05, 0.3);
    const double lag = lags ? drawn_lag : 0;
    const bool noisy = dice.chance(0.4);
    const bool pushed = dice.chance(0.3);
    const Vec3 push = dice.direction() * 0.03;
    const bool loses = dice.chance(0.3);
    const double drawn_share = dice.in(0.02, 0.2);
    const double share = loses ? drawn_share : 0;
    declare_latency(s, latency);
    if (lags) declare_lag(s, lag);
    if (noisy) {
        s.noise = {0.01, 0.01, 0.0017, 0.0009};
        s.pilot.feed_forward = true;
    }
    if (loses) {
        s.loses = [seed, share](DockingSim& sim, Id drone) {
            return sim.time() < wide_crowd_quiet &&
                   lost(seed, sim.coordination_tick(), drone, share);
        };
    }

    s.latch_after = 0;
    s.duration = wide_crowd_quiet + 190;
    s.conflicts_allowed = ~std::uint64_t{0};  // counted, CrowdFlight and CrowdTally
    if (pushed) {
        HostScript pushes;
        for (const DroneSpec& d : s.drones) {
            const Id drone = d.agent.id;
            pushes.push_back({"push " + std::to_string(drone), {},
                              [drone, push](DockingSim& sim) { sim.push(drone, push); }});
        }
        s.scripts.push_back(pushes);
    }
    std::vector<Id> passing_ids;
    for (const DroneSpec& d : s.drones) {
        if (d.agent.group == passing_group) passing_ids.push_back(d.agent.id);
    }
    s.watch = [programmes, idle, passing_ids, step, leaves](DockingSim& sim) {
        carry_frames(sim);
        for (const Programme& p : programmes) run_programme(sim, p);
        if (sim.time() >= leaves && sim.mark("passers set out") < 0) {
            sim.set_mark("passers set out", sim.time());
            for (const Id id : passing_ids) sim.agent(id).slot = sim.agent(id).slot + step;
        }
        if (sim.time() >= wide_crowd_quiet && sim.mark("quiet") < 0) {
            sim.set_mark("quiet", sim.time());
            for (std::size_t k = 0; k < idle.size(); ++k) {
                sim.agent(idle[k]).group = passing_group;
                sim.agent(idle[k]).has_slot = true;
                sim.agent(idle[k]).slot = Vec3{0, -100, -40.0 - 15 * static_cast<double>(k)};
            }
        }
    };
    s.done = [programmes](DockingSim& sim) {
        return std::all_of(programmes.begin(), programmes.end(), [&](const Programme& p) {
            return programme_done(sim, p);
        });
    };

    char text[320];
    std::snprintf(text, sizeof text,
                  "%d vessels, %d sockets, %d drones (%d brake harder, %d with a weak side): %d "
                  "called back, %d sent elsewhere, %d undocked; %d escorts, %d idle, %d passing, %d "
                  "bodies; latency %d, lag %.2f s, lost %.0f %%%s%s",
                  vessels, static_cast<int>(s.sockets.size()), crew, uneven, boxed, turned, moved,
                  undocked, escorts, static_cast<int>(idle.size()), passing_by, bodies, latency, lag,
                  share * 100, noisy ? ", noise" : "", pushed ? ", push" : "");
    s.what = text;
    return s;
}

CrowdFlight fly_wide_crowd(std::uint64_t seed) {
    const DockingScene s = scene_wide_crowd(seed);
    CrowdFlight f;
    f.seed = seed;
    f.what = s.what;
    f.result = fly_docking(s);
    for (const DroneOutcome& d : f.result.drones) {
        const std::string key = std::to_string(d.id);
        const int at = static_cast<int>(f.result.mark("at " + key));
        for (const char* what : {"took ", "took again "}) {
            if (f.result.mark(what + key) >= 0) f.took.push_back(f.result.mark(what + key));
        }
        if (at < 0 || at == GoneAway) continue;  // nobody ever sent it, or not any more
        ++f.sent;
        if (at == Home || at == Docked) continue;
        if (at != Leaving && d.state != FlightState::Excluded && turned_down(d.reason)) {
            ++f.refused;
            continue;
        }
        ++f.never_docked;
        if (!f.stranded.empty()) f.stranded += ", ";
        f.stranded += key + ": " + describe(d.phase) + ", " + describe(d.reason);
    }
    return f;
}

std::string CrowdFlight::line() const {
    char text[160];
    std::snprintf(text, sizeof text, "seed %llu: ", static_cast<unsigned long long>(seed));
    std::string all = text;
    if (result.refused) {
        all += std::string("not flown: ") + describe(result.problem) + "; ";
    }
    for (std::size_t k = 0; k < docking_rule_count; ++k) {
        if (result.check.count[k] == 0) continue;
        std::snprintf(text, sizeof text, "%s broken on %llu steps; ",
                      describe(static_cast<DockingRule>(k)),
                      static_cast<unsigned long long>(result.check.count[k]));
        all += text;
    }
    if (!result.check.first.empty()) all += "first: " + result.check.first.front().text + "; ";
    if (result.conflicts() > 0) {
        all += std::to_string(result.conflicts()) + " conflict ticks; ";
    }
    if (!stranded.empty()) all += "never docked: " + stranded + "; ";
    std::snprintf(text, sizeof text, "least gaps %.2f m to an agent, %.2f m to a vessel | ",
                  result.check.min_agent_gap, result.check.min_vessel_gap);
    return all + text + what;
}

void CrowdTally::add(const CrowdFlight& f) {
    ++flights;
    broken += !f.clean();
    in_conflict += f.result.conflicts() > 0;
    with_stranded += !f.stranded.empty();
    sent += f.sent;
    refused += f.refused;
    stranded += f.never_docked;
    conflict_ticks += f.result.conflicts();
    for (std::size_t k = 0; k < docking_rule_count; ++k) {
        violations[k] += f.result.check.count[k];
        flights_by_rule[k] += f.result.check.count[k] > 0;
    }
    least_agent_gap = std::min(least_agent_gap, f.result.check.min_agent_gap);
    least_vessel_gap = std::min(least_vessel_gap, f.result.check.min_vessel_gap);
    least_hull_gap = std::min(least_hull_gap, f.result.check.min_hull_gap);
    took.insert(took.end(), f.took.begin(), f.took.end());
}

double CrowdTally::time_to_dock(double share) const {
    if (took.empty()) return -1;
    std::vector<double> sorted = took;
    std::sort(sorted.begin(), sorted.end());
    const double rank = std::ceil(share * static_cast<double>(sorted.size()));
    return sorted[static_cast<std::size_t>(std::max(rank, 1.0)) - 1];
}

std::string CrowdTally::summary() const {
    char text[320];
    std::snprintf(text, sizeof text,
                  "flights         %d, %d with a rule broken, %d with a conflict, %d with a drone "
                  "that never docked\n",
                  flights, broken, in_conflict, with_stranded);
    std::string all = text;
    std::snprintf(text, sizeof text,
                  "dockings        %d done; of %d drones that were to be docked at the end %d were "
                  "turned down for good and %d never got there\n",
                  static_cast<int>(took.size()), sent, refused, stranded);
    all += text;
    std::snprintf(text, sizeof text,
                  "time to dock    median %.1f s, 95 %% within %.1f s, longest %.1f s (from the last "
                  "order to dock to the latch)\n",
                  time_to_dock(0.5), time_to_dock(0.95), time_to_dock(1));
    all += text;
    std::snprintf(text, sizeof text, "conflicts       %llu ticks\n",
                  static_cast<unsigned long long>(conflict_ticks));
    all += text;
    std::snprintf(text, sizeof text,
                  "least gaps      %.3f m to an agent, %.3f m to a vessel, %.3f m between hulls\n",
                  least_agent_gap, least_vessel_gap, least_hull_gap);
    all += text;
    all += "violations     ";
    bool any = false;
    for (std::size_t k = 0; k < docking_rule_count; ++k) {
        if (violations[k] == 0) continue;
        std::snprintf(text, sizeof text, "%s %s %llu steps in %d flights", any ? "," : "",
                      describe(static_cast<DockingRule>(k)),
                      static_cast<unsigned long long>(violations[k]), flights_by_rule[k]);
        all += text;
        any = true;
    }
    return all + (any ? "\n" : " none\n");
}

}  // namespace fwhost
