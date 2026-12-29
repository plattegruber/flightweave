#include "flightweave_host/cases.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <memory>
#include <sstream>
#include <utility>

#include "flightweave/flightweave.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/intercept.h"
#include "flightweave_host/mission.h"
#include "flightweave_host/simulator.h"
#include "flightweave_host/trace.h"

namespace fwhost {

namespace {

using flightweave::Guidance;
using flightweave::length;
using flightweave::OrderKind;
using flightweave::Problem;
using flightweave::Status;
using flightweave::TickStatus;

std::string num(double value, int digits = 3) {
    if (std::isnan(value)) return "nan";
    if (std::isinf(value)) return value > 0 ? "inf" : "-inf";
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.*f", digits, value);
    return buffer;
}

std::string sci(double value) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.3e", value);
    return buffer;
}

std::string id_text(Id id) { return id == no_id ? "-" : std::to_string(id); }

std::string hex(std::uint64_t value) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%016llx", static_cast<unsigned long long>(value));
    return buffer;
}

std::string vec(Vec3 v, int digits = 3) {
    return "(" + num(v.x, digits) + ", " + num(v.y, digits) + ", " + num(v.z, digits) + ")";
}

std::string pad(std::string text, std::size_t width) {
    if (text.size() < width) text.append(width - text.size(), ' ');
    return text;
}

// The report under construction: text for a reader, and the assertions that failed.
class Report {
public:
    explicit Report(std::string name) { report_.name = std::move(name); }

    void line(const std::string& text = {}) { report_.text += text + "\n"; }
    void heading(const std::string& text) { line("=== " + text + " ==="); }

    // One assertion: printed either way, a failure when it does not hold.
    bool require(bool holds, const std::string& check, const std::string& detail) {
        line(std::string(holds ? "  ok    " : "  FAIL  ") + "[" + check + "] " + detail);
        if (!holds) report_.failures.push_back({check, detail});
        return holds;
    }

    // The summary of one run, and its failures as failures of the case.
    void run(const std::string& label, const Summary& summary) {
        line("--- " + label + " ---");
        report_.text += format_summary(summary);
        for (const Failure& failure : summary.failures) {
            report_.failures.push_back({failure.check, label + ": " + failure.detail});
        }
        line();
    }

    CaseReport finish() {
        line(std::string("case            ") + report_.name + ": " +
             (report_.failures.empty() ? "PASS" : "FAIL") + " (" +
             std::to_string(report_.failures.size()) + " failed assertion(s))");
        return std::move(report_);
    }

private:
    CaseReport report_;
};

// --- Flying ----------------------------------------------------------------------------

struct Flown {
    Scenario scenario;
    Recording recording;
    ClearanceReport clearance;
    Summary summary;
    std::vector<flightweave::AgentDebug> debug;
    std::uint64_t hash = 0;
};

void finish_flight(Flown& flown, const Simulator& simulator, const CoreCoordinator& coordinator,
                   double wall, bool debug) {
    flown.recording = simulator.recording();
    flown.clearance = check_clearance(flown.scenario, flown.recording);
    flown.summary = evaluate(flown.scenario, flown.recording, flown.clearance);
    flown.summary.coordinator = coordinator.name();
    flown.summary.wall_seconds = wall;
    for (const CoordinationRecord& record : flown.recording.coordination) {
        if (record.committed) continue;
        flown.summary.notes.push_back(
            std::string("first rejected tick ") + std::to_string(record.tick) + ": " +
            flightweave::describe(record.status) + ", " + flightweave::describe(record.problem));
        break;
    }
    if (debug) flown.debug = coordinator.debug_log();
    flown.hash = simulator.state_hash();
}

// `scenario` to its end with flightweave::step. `prepare`, if given, is called with the
// simulator before it runs to the end (to fly part of the way and do something there).
Flown fly(const Scenario& scenario, const SimOptions& options = {}, int render_hz = 0,
          bool debug = false, const std::function<void(Simulator&)>& prepare = {}) {
    Flown flown;
    flown.scenario = scenario;
    CoreCoordinator coordinator(scenario_config(scenario), scenario_limits(scenario));
    if (debug) coordinator.enable_debug();
    Simulator simulator(scenario, coordinator, options);
    const auto started = std::chrono::steady_clock::now();
    if (prepare) prepare(simulator);
    if (render_hz > 0) {
        run_render_loop(simulator, render_hz);
    } else {
        simulator.run();
    }
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    finish_flight(flown, simulator, coordinator, wall, debug);
    return flown;
}

void write_trace(const CaseOptions& options, const std::string& name, const Flown& flown,
                 Report& report) {
    if (options.output_dir.empty()) return;
    std::error_code ignored;
    std::filesystem::create_directories(options.output_dir, ignored);
    const std::string path = options.output_dir + "/" + name + ".csv";
    TraceOptions trace;
    trace.every = 3;
    if (write_trace_file(path, flown.scenario, flown.recording, flown.clearance, trace)) {
        report.line("trace           " + path);
    } else {
        report.line("trace           cannot write " + path);
    }
}

std::size_t index_of(const Recording& recording, Id id) {
    for (std::size_t k = 0; k < recording.ids.size(); ++k) {
        if (recording.ids[k] == id) return k;
    }
    return recording.ids.size();
}

const AgentOutcome* outcome_of(const Summary& summary, Id id) {
    for (const AgentOutcome& outcome : summary.agents) {
        if (outcome.id == id) return &outcome;
    }
    return nullptr;
}

std::uint64_t count_of(const Summary& summary, Status status) {
    return summary.status_counts[static_cast<std::size_t>(status)];
}

// Two runs of the same thing must be the same run: state hashes at every physics tick and
// the command of every agent at every coordination tick.
bool same_run(Report& report, const std::string& what, const Recording& a, const Recording& b) {
    const Divergence state = first_divergence(a, b);
    const CommandDivergence commands = first_command_divergence(a, b);
    std::string detail = what + ": " + std::to_string(state.compared) + " physics ticks and " +
                         std::to_string(commands.compared) + " coordination ticks compared, ";
    if (state.diverged) {
        detail += "FIRST DIVERGENT TICK " + std::to_string(state.tick) + " (state hash)";
    }
    if (commands.diverged) {
        detail += std::string(state.diverged ? "; " : "") + "FIRST DIVERGENT COMMAND at physics tick " +
                  std::to_string(commands.physics_tick) + " (coordination tick " +
                  std::to_string(commands.tick) + ", agent " + id_text(commands.agent) + ")";
    }
    // A run restored from a save begins later; both must end at the same tick.
    const bool same = !state.diverged && !commands.diverged && state.compared > 0 &&
                      commands.compared > 0 && a.frames.back().tick == b.frames.back().tick;
    if (same) detail += "state hashes and per-id commands identical";
    if (!state.diverged && !commands.diverged && !same) detail += "the runs differ in length";
    return report.require(same, "determinism", detail);
}

// Largest distance of any agent from its finish after it first completed a hold there: an
// agent that has arrived must not be pushed off its berth by one that arrives later.
struct Excursion {
    double distance = 0;
    Id agent = no_id;
    double time = 0;
};
Excursion holding_excursion(const Flown& flown) {
    Excursion worst;
    const Recording& r = flown.recording;
    const FinishSpec& finish = flown.scenario.finish;
    for (std::size_t i = 0; i < flown.scenario.agents.size(); ++i) {
        const AgentSpec& spec = flown.scenario.agents[i];
        if (!spec.controlled) continue;
        double inside_since = -1;
        bool held = false;
        for (const Frame& frame : r.frames) {
            const double distance = length(frame.agents[i].position - spec.finish);
            const bool inside = distance <= finish.position_tolerance &&
                                length(frame.agents[i].velocity) < finish.speed_tolerance;
            if (!held) {
                if (!inside) {
                    inside_since = -1;
                } else if (inside_since < 0) {
                    inside_since = frame.time;
                }
                held = inside_since >= 0 && frame.time - inside_since >= finish.hold - 1e-9;
            } else if (distance > worst.distance) {
                worst = {distance, spec.id, frame.time};
            }
        }
    }
    return worst;
}

// --- A02 -------------------------------------------------------------------------------

// What one member did in one run, from its realised path.
struct MemberStudy {
    bool arrived = false;
    double arrival = 0;
    double peak_speed = 0;
    double mean_speed = 0;
    double peak_acceleration = 0;
    double path = 0;
    double min_gap = 0;
    std::string min_gap_with;
    double min_gap_time = 0;
    double selected_speed = 0;  // largest cruise speed the library chose for it
    double brake_time = 0;      // when it last flew at 98 % of its own peak speed or faster
    double brake_distance = 0;  // m from its berth at that moment
    double largest_lead = 0;    // m: how much further from its berth than the school's median
};

MemberStudy study_member(const Flown& flown, Id id) {
    MemberStudy m;
    if (const AgentOutcome* outcome = outcome_of(flown.summary, id)) {
        m.arrived = outcome->arrived;
        m.arrival = outcome->arrival_time;
        m.peak_speed = outcome->peak_speed;
        m.mean_speed = outcome->mean_moving_speed;
        m.peak_acceleration = outcome->peak_acceleration;
        m.path = outcome->path_length;
        m.min_gap = outcome->min_gap;
        m.min_gap_with = std::string(describe(outcome->min_gap_kind)) + " " + id_text(outcome->min_gap_other);
        m.min_gap_time = outcome->min_gap_time;
    }
    for (const flightweave::AgentDebug& d : flown.debug) {
        if (d.id == id) m.selected_speed = std::max(m.selected_speed, d.cruise_speed);
    }
    const std::size_t k = index_of(flown.recording, id);
    if (k == flown.recording.ids.size()) return m;
    const Vec3 finish = flown.scenario.agents[k].finish;
    for (const Frame& frame : flown.recording.frames) {
        if (length(frame.agents[k].velocity) >= 0.98 * m.peak_speed) {
            m.brake_time = frame.time;
            m.brake_distance = length(frame.agents[k].position - finish);
        }
        // How far it trails: its distance to go against the median of the others'.
        std::vector<double> others;
        for (std::size_t j = 0; j < frame.agents.size(); ++j) {
            if (j == k || !flown.scenario.agents[j].controlled) continue;
            others.push_back(length(frame.agents[j].position - flown.scenario.agents[j].finish));
        }
        if (others.empty()) continue;
        std::nth_element(others.begin(), others.begin() + static_cast<std::ptrdiff_t>(others.size() / 2),
                         others.end());
        const double behind = length(frame.agents[k].position - finish) - others[others.size() / 2];
        m.largest_lead = std::max(m.largest_lead, behind);
    }
    return m;
}

double latest_other_arrival(const Summary& summary, Id except) {
    double latest = 0;
    for (const AgentOutcome& outcome : summary.agents) {
        if (outcome.id != except && outcome.controlled && outcome.arrived) {
            latest = std::max(latest, outcome.arrival_time);
        }
    }
    return latest;
}

std::uint64_t high_tier_ticks(const Flown& flown) {
    std::uint64_t count = 0;
    for (const flightweave::AgentDebug& d : flown.debug) {
        if (d.tier >= 3) ++count;
    }
    return count;
}

// The change of the intruder's appearance time that brings it closest to ONE agent's
// recorded path: for every recorded position, when the intruder would have to appear to be
// abeam of it at that instant and how far off its track the position lies.
struct Aimed {
    bool found = false;
    double shift = 0;  // s, whole physics ticks
    GapRecord swept;   // the intruder with that shift swept through that agent's recorded path
};

// The intruder, as `scenario` schedules it, swept through the recorded path of agent k.
GapRecord sweep_intruder_past(const Scenario& scenario, const Recording& baseline, std::size_t k) {
    GapRecord record;
    const double radii = scenario.agents[k].radius + scenario.intruder.radius;
    for (std::size_t f = 1; f < baseline.frames.size(); ++f) {
        const Frame& begin = baseline.frames[f - 1];
        const Frame& end = baseline.frames[f];
        const IntruderState before = intruder_at(scenario, begin.time);
        const IntruderState after = intruder_at(scenario, end.time);
        if (!before.present || !after.present) continue;
        const SweptDistance swept = swept_min_distance(
            begin.agents[k].position - before.position, begin.agents[k].velocity - before.velocity,
            end.agents[k].position - after.position, end.agents[k].velocity - after.velocity,
            end.time - begin.time);
        if (swept.distance - radii < record.gap) {
            record.gap = swept.distance - radii;
            record.first = baseline.ids[k];
            record.other_kind = BodyKind::Intruder;
            record.other = scenario.intruder.id;
            record.tick = end.tick;
            record.time = begin.time + swept.fraction * (end.time - begin.time);
        }
    }
    return record;
}

Aimed aim_intruder_at(const Scenario& scenario, const Recording& baseline, Id id) {
    Aimed aimed;
    const std::size_t k = index_of(baseline, id);
    const IntruderSpec& intruder = scenario.intruder;
    const double speed2 = flightweave::dot(intruder.velocity, intruder.velocity);
    if (k == baseline.ids.size() || !(speed2 > 0)) return aimed;
    double best = flightweave::infinity;
    for (const Frame& frame : baseline.frames) {
        const Vec3 d = frame.agents[k].position - intruder.position;
        const double along = flightweave::dot(d, intruder.velocity) / speed2;  // s after it appears
        const double appears = frame.time - along;
        if (along < 0 || appears < 0) continue;
        const double off = length(d - intruder.velocity * along);
        if (off < best) {
            best = off;
            const double ticks = std::round((appears - intruder.appears) * baseline.physics_hz);
            aimed.shift = ticks / baseline.physics_hz;
            aimed.found = true;
        }
    }
    if (aimed.found) {
        aimed.swept = sweep_intruder_past(with_crossing(scenario, true, aimed.shift), baseline, k);
    }
    return aimed;
}

// Smallest swept gap between one agent and the intruder in a run that had it.
GapRecord gap_to_intruder(const Flown& flown, Id id) {
    GapRecord record;
    const std::size_t k = index_of(flown.recording, id);
    if (k == flown.recording.ids.size()) return record;
    const Vec3 v = flown.scenario.intruder.velocity;
    const double radii = flown.scenario.agents[k].radius + flown.scenario.intruder.radius;
    for (std::size_t f = 1; f < flown.recording.frames.size(); ++f) {
        const Frame& begin = flown.recording.frames[f - 1];
        const Frame& end = flown.recording.frames[f];
        if (!begin.intruder_present || !end.intruder_present) continue;
        const SweptDistance swept = swept_min_distance(
            begin.agents[k].position - begin.intruder_position, begin.agents[k].velocity - v,
            end.agents[k].position - end.intruder_position, end.agents[k].velocity - v,
            end.time - begin.time);
        if (swept.distance - radii < record.gap) {
            record.gap = swept.distance - radii;
            record.first = id;
            record.other_kind = BodyKind::Intruder;
            record.other = flown.scenario.intruder.id;
            record.tick = end.tick;
            record.time = begin.time + swept.fraction * (end.time - begin.time);
        }
    }
    return record;
}

void compare_member(Report& report, const std::string& variant, Id id, double limit,
                    const Flown& reference, const Flown& weak) {
    const MemberStudy a = study_member(reference, id);
    const MemberStudy b = study_member(weak, id);
    report.line("--- agent " + id_text(id) + ", " + variant + ": at " + num(limit, 2) +
                " m/s^2 against the same run at full ability ---");
    const auto row = [&report](const std::string& name, const std::string& full,
                               const std::string& limited) {
        report.line("  " + pad(name, 44) + pad(full, 22) + limited);
    };
    row("", "full ability (A01)", "limited (A02)");
    row("selected cruise speed, largest, m/s", num(a.selected_speed), num(b.selected_speed));
    row("realised peak speed, m/s", num(a.peak_speed), num(b.peak_speed));
    row("realised mean speed while moving, m/s", num(a.mean_speed), num(b.mean_speed));
    row("realised peak acceleration, m/s^2", num(a.peak_acceleration), num(b.peak_acceleration));
    row("last at 98 % of its peak speed, s", num(a.brake_time), num(b.brake_time));
    row("  distance from its berth then, m", num(a.brake_distance), num(b.brake_distance));
    row("arrival (hold complete), s", a.arrived ? num(a.arrival) : "never",
        b.arrived ? num(b.arrival) : "never");
    row("latest arrival of the other 29, s", num(latest_other_arrival(reference.summary, id)),
        num(latest_other_arrival(weak.summary, id)));
    row("furthest behind the school's median, m", num(a.largest_lead), num(b.largest_lead));
    row("path length, m", num(a.path), num(b.path));
    row("smallest swept gap, m", num(a.min_gap) + " (" + a.min_gap_with + ")",
        num(b.min_gap) + " (" + b.min_gap_with + ", t=" + num(b.min_gap_time) + " s)");
    row("school's smallest swept gap, m", num(reference.summary.min_gap.gap),
        num(weak.summary.min_gap.gap));

    const std::string who = variant + ", agent " + id_text(id);
    report.require(b.peak_acceleration <= limit * (1.0 + 1e-6) + 1e-9, "a02 limits",
                   who + " never exceeded " + num(limit, 2) + " m/s^2: realised peak " +
                       num(b.peak_acceleration, 4));
    report.require(b.selected_speed < a.selected_speed && b.peak_speed < a.peak_speed,
                   "a02 slower",
                   who + " flies slower: selected " + num(b.selected_speed) + " against " +
                       num(a.selected_speed) + " m/s, realised peak " + num(b.peak_speed) + " against " +
                       num(a.peak_speed) + " m/s");
    report.require(b.brake_distance > a.brake_distance, "a02 brakes earlier",
                   who + " begins to slow " + num(b.brake_distance) + " m from its berth, against " +
                       num(a.brake_distance) + " m at full ability");
    report.require(b.arrived && b.arrival > a.arrival &&
                       b.arrival > latest_other_arrival(weak.summary, id),
                   "a02 falls behind",
                   who + " arrives at " + (b.arrived ? num(b.arrival) : std::string("never")) +
                       " s, after the rest of the school (" +
                       num(latest_other_arrival(weak.summary, id)) + " s) and after its own " +
                       num(a.arrival) + " s at full ability");
    report.require(b.min_gap >= weak.scenario.min_surface_gap, "a02 safely",
                   who + " keeps " + num(b.min_gap) + " m at least (required " +
                       num(weak.scenario.min_surface_gap) + " m)");
    const Summary& s = weak.summary;
    report.require(s.blocked_time == 0 && s.host_assist_ticks == 0 &&
                       count_of(s, Status::UnavoidableConflict) == 0 &&
                       count_of(s, Status::Blocked) == 0,
                   "a02 no rescue",
                   variant + ": nobody Blocked (" + num(s.blocked_time) + " agent-s), no host assistance (" +
                       std::to_string(s.host_assist_ticks) + " ticks), no unavoidable conflict (" +
                       std::to_string(count_of(s, Status::UnavoidableConflict)) + "); waiting " +
                       num(s.waiting_time) + " agent-s");
    const std::uint64_t tiers = high_tier_ticks(weak);
    report.require(tiers == 0, "a02 tiers",
                   variant + ": " + std::to_string(tiers) +
                       " agent-ticks decided in tier 3 or 4 (none is the design's claim)");
    const Excursion excursion = holding_excursion(weak);
    report.require(excursion.distance <= weak.scenario.finish.position_tolerance, "a02 holders",
                   variant + ": no agent that had arrived was displaced: the furthest any got from its "
                             "berth afterwards is " + num(excursion.distance, 4) + " m (agent " +
                       id_text(excursion.agent) + ", t=" + num(excursion.time) + " s; tolerance " +
                       num(weak.scenario.finish.position_tolerance) + " m)");
    report.line();
}

// --- A03 -------------------------------------------------------------------------------

struct Closest {
    double distance = flightweave::infinity;  // m, between centres, at a physics tick
    double time = 0;
    Vec3 miss{};  // second minus first, at that tick
};

Closest closest_approach(const Recording& r, std::size_t a, std::size_t b) {
    Closest c;
    for (const Frame& frame : r.frames) {
        const Vec3 d = frame.agents[b].position - frame.agents[a].position;
        if (length(d) < c.distance) c = {length(d), frame.time, d};
    }
    return c;
}

// How the two sides of an exactly symmetric encounter come to do different things.
void describe_symmetry(Report& report, const Flown& flown) {
    const Recording& r = flown.recording;
    if (r.ids.size() != 2) return;
    const Vec3 axis = flightweave::normalized(flown.scenario.agents[0].start_velocity);
    const auto lateral = [axis](Vec3 v) { return v - flightweave::dot(v, axis) * axis; };
    for (std::size_t i = 0; i < 2; ++i) {
        if (!flown.scenario.agents[i].controlled) continue;
        for (const CoordinationRecord& record : r.coordination) {
            const OrderRecord& order = record.orders[i];
            if (!order.present || !order.fresh || length(lateral(order.acceleration)) < 1e-9) continue;
            report.line("  agent " + id_text(r.ids[i]) + " is first ordered sideways at t=" +
                        num(static_cast<double>(record.physics_tick) / r.physics_hz) + " s (coordination tick " +
                        std::to_string(record.tick) + "): lateral acceleration " +
                        vec(lateral(order.acceleration)) + " m/s^2, reason \"" +
                        flightweave::describe(order.reason) + "\", limited by " +
                        (order.limiting_id == no_id ? std::string("nothing") : "id " + id_text(order.limiting_id)));
            break;
        }
    }
    const Closest c = closest_approach(r, 0, 1);
    double mirror = 0;
    const Vec3 start_sum = flown.scenario.agents[0].start + flown.scenario.agents[1].start;
    std::array<double, 2> widest{0, 0};
    for (const Frame& frame : r.frames) {
        mirror = std::max(mirror, length(frame.agents[0].position + frame.agents[1].position - start_sum));
        for (std::size_t i = 0; i < 2; ++i) {
            widest[i] = std::max(widest[i],
                                 length(lateral(frame.agents[i].position - flown.scenario.agents[i].start)));
        }
    }
    report.line("  closest approach of the centres " + num(c.distance) + " m at t=" + num(c.time) +
                " s; miss vector (second minus first) " + vec(c.miss) + " m, of which sideways " +
                vec(lateral(c.miss)) + " m");
    report.line("  furthest from its own straight line: agent " + id_text(r.ids[0]) + " " +
                num(widest[0]) + " m, agent " + id_text(r.ids[1]) + " " + num(widest[1]) + " m");
    report.line("  mirror error, largest |p1 + p2| over the run: " + num(mirror) +
                " m (0 would be a point-symmetric pair of paths)");
}

Scenario swapped_ids(Scenario scenario) {
    if (scenario.agents.size() == 2) std::swap(scenario.agents[0].id, scenario.agents[1].id);
    return scenario;
}

// --- A05 -------------------------------------------------------------------------------

SnapshotBuffers copy_of(const SnapshotBuffers& source) {
    SnapshotBuffers copy = source;
    copy.snapshot.agents = copy.agents;
    copy.snapshot.groups = copy.groups;
    copy.snapshot.contacts = copy.contacts;
    return copy;
}

Guidance sentinel_order() {
    Guidance g;
    g.id = 0xDEADBEEFu;
    g.kind = OrderKind::Stop;
    g.fallback_brake = 123.456;
    return g;
}

// One call of flightweave::step on storage of its own, from a copy of a Memory.
struct Bench {
    flightweave::Result result{};
    std::vector<Guidance> output;
    bool next_equals_previous = false;
    bool output_untouched = false;
};

Bench bench_step(const flightweave::Snapshot& snapshot, const flightweave::Config& config,
                 const flightweave::Memory& previous, const flightweave::Limits& limits, bool bind,
                 std::size_t output_slots) {
    Bench bench;
    std::vector<std::byte> storage(flightweave::workspace_bytes(limits));
    flightweave::Workspace workspace;
    if (bind) static_cast<void>(workspace.bind(storage, limits));
    auto next = std::make_unique<flightweave::Memory>();
    bench.output.assign(output_slots, sentinel_order());
    bench.result = flightweave::step(snapshot, config, previous, *next, workspace, bench.output);
    bench.next_equals_previous = *next == previous;
    bench.output_untouched = true;
    const std::uint64_t sentinel = order_hash(sentinel_order());
    for (const Guidance& g : bench.output) {
        if (order_hash(g) != sentinel) bench.output_untouched = false;
    }
    return bench;
}

const Guidance* order_for(const Bench& bench, Id id) {
    for (std::size_t k = 0; k < bench.result.guidance_count && k < bench.output.size(); ++k) {
        if (bench.output[k].id == id) return &bench.output[k];
    }
    return nullptr;
}

// Every agent of the snapshot has exactly one order, finite and within its cap.
bool complete_and_finite(const Bench& bench, const SnapshotBuffers& buffers, std::string& why) {
    if (bench.result.guidance_count != buffers.agents.size()) {
        why = std::to_string(bench.result.guidance_count) + " orders for " +
              std::to_string(buffers.agents.size()) + " agents";
        return false;
    }
    for (const flightweave::Agent& agent : buffers.agents) {
        const Guidance* g = order_for(bench, agent.id);
        if (g == nullptr) {
            why = "agent " + id_text(agent.id) + " has no order";
            return false;
        }
        if (!order_is_finite(*g) || length(g->acceleration) > g->acceleration_cap * (1 + 1e-9) + 1e-12) {
            why = "the order of agent " + id_text(agent.id) + " is not finite and within its cap";
            return false;
        }
    }
    return true;
}

// Largest distance between the same agent at the same tick in two recordings, after taking
// `offset` out of the second.
struct PathDifference {
    double distance = 0;
    Id agent = no_id;
    double time = 0;
    bool comparable = false;
};
PathDifference path_difference(const Recording& a, const Recording& b, Vec3 offset) {
    PathDifference worst;
    worst.comparable = a.frames.size() == b.frames.size() && a.ids == b.ids && !a.frames.empty();
    const std::size_t frames = std::min(a.frames.size(), b.frames.size());
    for (std::size_t f = 0; f < frames; ++f) {
        for (std::size_t i = 0; i < a.ids.size() && i < b.frames[f].agents.size(); ++i) {
            const double d =
                length(b.frames[f].agents[i].position - offset - a.frames[f].agents[i].position);
            if (d > worst.distance) worst = {d, a.ids[i], a.frames[f].time, worst.comparable};
        }
    }
    return worst;
}

}  // namespace

// --- A02 ---------------------------------------------------------------------------------

CaseReport run_a02(const Scenario& school, const CaseOptions& options) {
    Report report("A02 weaker member");
    const Id weak_id = 107;
    const double limit = 0.5;
    const double deadline = 150.0;
    bool found = false;
    Scenario weak = with_deadline(with_ability(school, weak_id, limit, limit, &found), deadline);
    weak.name += " (agent 107 limited to 0.5 m/s^2, deadline 150 s)";
    report.heading("A02: the A01 school with agent 107 at 0.5 m/s^2 of acceleration and braking, "
                   "150 s deadline");
    if (!report.require(found && school.has_intruder, "a02 scenario",
                        "the scenario has agent 107 and the optional crossing")) {
        return report.finish();
    }

    // Baseline: no crossing.
    const Flown reference = fly(with_crossing(school, false), {}, 0, true);
    const Flown limited = fly(with_crossing(weak, false), {}, 0, true);
    report.run("A01 baseline, every agent at full ability (the comparison)", reference.summary);
    report.run("A02 baseline, agent 107 limited", limited.summary);
    write_trace(options, "a02_baseline_full", reference, report);
    write_trace(options, "a02_baseline_limited", limited, report);
    compare_member(report, "baseline", weak_id, limit, reference, limited);

    // Crossing: the intruder on its nominal schedule, and, should that schedule pass clear
    // of the paths the limited school flies when left alone, shifted to meet them.
    const InterceptAnalysis analysis = analyze_intercept(weak, limited.recording);
    report.line("--- intruder swept through the paths of the A02 baseline ---");
    report.line("nominal schedule  min gap " + num(analysis.nominal.gap) + " m (agent " +
                id_text(analysis.nominal.first) + ", t=" + num(analysis.nominal.time) + " s); required " +
                num(analysis.required_gap) + " m: " +
                (analysis.nominal_intercepts
                     ? "the baseline would have been hit, so the crossing run exercises avoidance"
                     : "the baseline would have passed clear"));
    double shift = 0;
    if (!analysis.nominal_intercepts && analysis.shift_found) {
        shift = analysis.shift;
        report.line("intercepting shift " + num(shift, 4) + " s: min gap " + num(analysis.shifted.gap) +
                    " m; the crossing is flown with this shift so that it means something");
    }
    report.require(analysis.nominal_intercepts || analysis.shift_found, "a02 crossing",
                   "the intruder meets the paths the school would have flown without it");
    report.line();
    const Flown reference_crossing = fly(with_crossing(school, true, shift), {}, 0, true);
    const Flown limited_crossing = fly(with_crossing(weak, true, shift), {}, 0, true);
    report.run("A01 crossing, every agent at full ability (the comparison)", reference_crossing.summary);
    report.run("A02 crossing, agent 107 limited", limited_crossing.summary);
    write_trace(options, "a02_crossing_limited", limited_crossing, report);
    compare_member(report, "crossing", weak_id, limit, reference_crossing, limited_crossing);

    // The school meets the intruder long before its slow member gets there. So once more,
    // with the intruder's schedule moved until it is abeam of agent 107 where the path that
    // agent flies when left alone comes nearest its track: the weak member, at 0.5 m/s^2,
    // with the crossing vessel beside it. Only the schedule is moved, never the track, so
    // how near that is is the scenario's doing and is reported as found.
    const Aimed aimed = aim_intruder_at(weak, limited.recording, weak_id);
    report.line("--- the intruder timed to meet agent 107 ---");
    if (report.require(aimed.found, "a02 crossing",
                       "appearance moved by " + num(aimed.shift, 4) + " s: swept through the path agent "
                       "107 flies in the A02 baseline the intruder comes to " + num(aimed.swept.gap) +
                           " m of it at t=" + num(aimed.swept.time) + " s (required " +
                           num(weak.min_surface_gap) + " m; " +
                           (aimed.swept.gap < weak.min_surface_gap
                                ? "that path would have been hit"
                                : "its track does not cross that path any closer, whatever the schedule") +
                           ")")) {
        report.line();
        const Flown aimed_run = fly(with_crossing(weak, true, aimed.shift), {}, 0, true);
        report.run("A02 crossing, intruder timed to meet agent 107", aimed_run.summary);
        write_trace(options, "a02_crossing_timed_for_107", aimed_run, report);
        const GapRecord gap = gap_to_intruder(aimed_run, weak_id);
        const MemberStudy m = study_member(aimed_run, weak_id);
        const Summary& s = aimed_run.summary;
        report.require(gap.gap >= weak.min_surface_gap && m.arrived &&
                           m.peak_acceleration <= limit * (1.0 + 1e-6) + 1e-9,
                       "a02 crossing",
                       "timed to meet agent 107: it keeps " + num(gap.gap) + " m from the intruder (t=" +
                           num(gap.time) + " s) within " + num(m.peak_acceleration, 4) +
                           " m/s^2 and arrives at " + (m.arrived ? num(m.arrival) : std::string("never")) + " s");
        report.require(s.blocked_time == 0 && s.host_assist_ticks == 0 &&
                           count_of(s, Status::UnavoidableConflict) == 0 && high_tier_ticks(aimed_run) == 0,
                       "a02 no rescue",
                       "timed to meet agent 107: nobody Blocked, no host assistance, no unavoidable conflict, " +
                           std::to_string(high_tier_ticks(aimed_run)) + " agent-ticks in tier 3 or 4; waiting " +
                           num(s.waiting_time) + " agent-s");
        const Excursion excursion = holding_excursion(aimed_run);
        report.require(excursion.distance <= weak.finish.position_tolerance, "a02 holders",
                       "timed to meet agent 107: the furthest any agent got from its berth after arriving is " +
                           num(excursion.distance, 4) + " m (agent " + id_text(excursion.agent) + ")");
    }
    report.line();
    return report.finish();
}

// --- A03 ---------------------------------------------------------------------------------

CaseReport run_a03(const CaseOptions& options) {
    Report report("A03 encounters");
    report.heading("A03: head-on exchange at (-80,0,0) / (+80,0,0), +-8 m/s, radius 3.3 m, limits "
                   "14 m/s and 2 m/s^2");

    struct Scene {
        std::string key;
        std::string label;
        Scenario scenario;
    };
    const auto permuted = [](Scenario s, std::array<int, 3> source, const char* suffix) {
        s = with_axes_permuted(std::move(s), source);
        s.name += suffix;
        return s;
    };
    std::vector<Scene> scenes;
    scenes.push_back({"head_on", "head-on along X, both cooperating (exact symmetry)", head_on_pair()});
    scenes.push_back({"ballistic", "head-on along X, second body ballistic and not participating",
                      head_on_ballistic()});
    scenes.push_back({"vertical", "axes permuted (x,y,z) <- (y,z,x): head-on along Z, vertical",
                      head_on_vertical(false)});
    scenes.push_back({"third", "axes permuted (x,y,z) <- (z,x,y): head-on along Y, the third permutation",
                      permuted(head_on_pair(), {2, 0, 1}, ", along Y")});
    scenes.push_back({"vertical_ballistic", "head-on along Z, second body ballistic",
                      head_on_vertical(true)});
    scenes.push_back({"third_ballistic", "head-on along Y, second body ballistic",
                      permuted(head_on_ballistic(), {2, 0, 1}, ", along Y")});

    std::vector<std::string> table;
    Flown head_on_flight;
    for (const Scene& scene : scenes) {
        report.heading(scene.label);
        const Flown flown = fly(scene.scenario);
        report.run(scene.key, flown.summary);
        write_trace(options, "a03_" + scene.key, flown, report);
        if (scene.key == "head_on") head_on_flight = flown;

        // Clearance and progress for each controlled agent.
        for (std::size_t i = 0; i < scene.scenario.agents.size(); ++i) {
            const AgentSpec& spec = scene.scenario.agents[i];
            const AgentOutcome* outcome = outcome_of(flown.summary, spec.id);
            if (!spec.controlled || outcome == nullptr) continue;
            // What the same agent needs for the same leg with nobody in its way.
            Scenario alone = scene.scenario;
            // assign, not `= {spec}`: GCC 13 at -O3 with -fsanitize=address reports a false
            // -Warray-bounds on the one-element initializer list, and warnings are errors.
            alone.agents.assign(1, spec);
            const Flown solo = fly(alone);
            const AgentOutcome* unimpeded = outcome_of(solo.summary, spec.id);
            const double solo_time = unimpeded != nullptr && unimpeded->arrived ? unimpeded->arrival_time : 0;
            report.require(outcome->min_gap >= scene.scenario.min_surface_gap, "a03 clearance",
                           scene.key + ": agent " + id_text(spec.id) + " keeps " + num(outcome->min_gap) +
                               " m at least (required " + num(scene.scenario.min_surface_gap) + " m)");
            report.require(outcome->arrived && outcome->arrival_time <= spec.deadline &&
                               outcome->blocked_time == 0,
                           "a03 progress",
                           scene.key + ": agent " + id_text(spec.id) + " reaches its finish and holds it at " +
                               (outcome->arrived ? num(outcome->arrival_time) : std::string("never")) +
                               " s (alone: " + num(solo_time) + " s; deadline " + num(spec.deadline) +
                               " s), blocked " + num(outcome->blocked_time) + " s, waiting " +
                               num(outcome->waiting_time) + " s");
        }
        report.require(flown.summary.host_assist_ticks == 0 &&
                           count_of(flown.summary, Status::UnavoidableConflict) == 0,
                       "a03 no rescue",
                       scene.key + ": no host assistance asked, no unavoidable conflict reported");

        // Deterministic: the same run again, and with the input arrays shuffled every tick.
        const Flown again = fly(scene.scenario);
        same_run(report, scene.key + ", flown twice", flown.recording, again.recording);
        SimOptions shuffled;
        shuffled.snapshot.shuffle_seed = 0x5EED;
        const Flown mixed = fly(scene.scenario, shuffled);
        same_run(report, scene.key + ", input arrays shuffled every tick", flown.recording, mixed.recording);

        report.line("how the encounter is resolved:");
        describe_symmetry(report, flown);
        const Closest c = closest_approach(flown.recording, 0, 1);
        table.push_back("  " + pad(scene.key, 20) + pad(num(flown.summary.min_gap.gap), 10) +
                        pad(num(c.time), 10) + pad(num(flown.summary.arrival_time), 12) +
                        hex(flown.hash));
        report.line();
    }

    // What breaks the symmetry: exchange the two ids and fly again. If the choice belongs
    // to the id (decision order and the id's own lateral axis), agent 1 flies the mirror
    // image, along the approach axis, of what it flew before.
    {
        report.heading("symmetry: the head-on pair with the two ids exchanged");
        const Flown swapped = fly(swapped_ids(head_on_pair()));
        report.run("head_on, ids exchanged", swapped.summary);
        report.line("how the encounter is resolved with the ids exchanged:");
        describe_symmetry(report, swapped);
        const Recording& a = head_on_flight.recording;
        const Recording& b = swapped.recording;
        double worst = 0;
        const std::size_t frames = std::min(a.frames.size(), b.frames.size());
        for (std::size_t f = 0; f < frames && a.ids.size() == 2 && b.ids.size() == 2; ++f) {
            for (std::size_t i = 0; i < 2; ++i) {
                const std::size_t k = index_of(b, a.ids[i]);
                Vec3 mirrored = b.frames[f].agents[k].position;
                mirrored.x = -mirrored.x;
                worst = std::max(worst, length(mirrored - a.frames[f].agents[i].position));
            }
        }
        report.line("  each id's path with the ids exchanged, mirrored along X, against its path before: "
                    "largest difference " + num(worst) + " m over " + std::to_string(frames) +
                    " ticks (runs of " + std::to_string(a.frames.size()) + " and " +
                    std::to_string(b.frames.size()) + " ticks)");
        report.line("  The geometry is exactly symmetric; the decision is not. Agents decide in ascending");
        report.line("  id within a tick and the second sees the first one's published plan, so the lower id");
        report.line("  is ordered sideways first wherever it starts; each steers along its own lateral axis,");
        report.line("  a function of (seed, id) and of no world axis. The first sideways order of the lower");
        report.line("  id is the same in both runs; what follows is not the mirror image, as measured above.");
        report.require(swapped.summary.passed(), "a03 symmetry",
                       "the pair with exchanged ids also passes clear and arrives");
        report.line();
    }

    report.line("--- the avoidable encounters side by side ---");
    report.line("  " + pad("scene", 20) + pad("min gap", 10) + pad("at t", 10) + pad("arrived", 12) +
                "state hash");
    for (const std::string& row : table) report.line(row);
    report.line("  (the permuted scenes are not mirror images of the first: no world axis enters a");
    report.line("   decision, but the lateral axis of an id does, and it is not permuted with the scene)");
    report.line();

    // The unavoidable one: +-5 m, closing at 16 m/s, surfaces already 3.4 m apart.
    {
        report.heading("deliberately unavoidable: (-5,0,0) / (+5,0,0), +-8 m/s");
        const Scenario scenario = head_on_unavoidable();
        const Flown flown = fly(scenario);
        report.run("unavoidable", flown.summary);
        write_trace(options, "a03_unavoidable", flown, report);
        report.line("  min swept gap " + num(flown.summary.min_gap.gap) + " m at t=" +
                    num(flown.summary.min_gap.time) +
                    " s: reported, and excluded from the collision-free metric as the brief says");
        const Recording& r = flown.recording;
        const bool has_first = !r.coordination.empty() && r.coordination.front().tick == 0 &&
                               r.coordination.front().committed;
        report.require(has_first, "a03 unavoidable", "the first decision (coordination tick 0) committed");
        for (std::size_t i = 0; has_first && i < scenario.agents.size(); ++i) {
            if (!scenario.agents[i].controlled) continue;
            const OrderRecord& order = r.coordination.front().orders[i];
            const double cap_limit = std::max(scenario.agents[i].ability.max_acceleration,
                                              scenario.agents[i].ability.max_braking);
            const bool bounded = order.present && order.fresh && order.finite &&
                                 order.kind != OrderKind::None &&
                                 length(order.acceleration) <= order.acceleration_cap * (1 + 1e-9) &&
                                 order.acceleration_cap <= cap_limit * (1 + 1e-9);
            report.require(order.present && order.status == Status::UnavoidableConflict && bounded &&
                               order.host_assist && std::isfinite(order.time_to_violation) &&
                               order.time_to_violation >= 0,
                           "a03 unavoidable",
                           "agent " + id_text(r.ids[i]) + ", FIRST decision: status \"" +
                               flightweave::describe(order.status) + "\", reason \"" +
                               flightweave::describe(order.reason) + "\", order " +
                               flightweave::describe(order.kind) + " with acceleration " +
                               vec(order.acceleration) + " m/s^2 (|a| " + num(length(order.acceleration), 4) +
                               ", cap " + num(order.acceleration_cap, 4) + "), time to violation " +
                               num(order.time_to_violation) + " s, host assistance " +
                               (order.host_assist ? "asked" : "NOT asked"));
        }
        const Flown again = fly(scenario);
        same_run(report, "unavoidable, flown twice", flown.recording, again.recording);

        // Not part of the brief, but worth knowing: left to run, does the recovery order end
        // the conflict and do both get where they were going?
        Scenario longer = with_deadline(scenario, 60.0);
        longer.max_duration = 60.0;
        const Flown recovery = fly(longer);
        report.line("--- the same scene left to run for 60 s: is the recovery order a recovery? ---");
        report.line("  status counts:" + [&recovery] {
            std::string text;
            for (std::size_t i = 0; i < status_count; ++i) {
                if (recovery.summary.status_counts[i] == 0) continue;
                text += std::string(" ") + flightweave::describe(static_cast<Status>(i)) + "=" +
                        std::to_string(recovery.summary.status_counts[i]);
            }
            return text;
        }());
        bool recovered = recovery.summary.blocked_time == 0;
        for (const AgentOutcome& outcome : recovery.summary.agents) {
            recovered = recovered && outcome.arrived;
            report.line("  agent " + id_text(outcome.id) + ": " +
                        (outcome.arrived ? "at its finish and holding from " + num(outcome.arrival_time) + " s"
                                         : "not at its finish (" + num(outcome.final_distance) + " m away)") +
                        "; blocked " + num(outcome.blocked_time) + " s, waiting " +
                        num(outcome.waiting_time) + " s");
        }
        report.require(recovered && count_of(recovery.summary, Status::UnavoidableConflict) ==
                                        count_of(flown.summary, Status::UnavoidableConflict),
                       "a03 unavoidable",
                       "the recovery orders end the conflict: it is reported on " +
                           std::to_string(count_of(recovery.summary, Status::UnavoidableConflict)) +
                           " agent-ticks and never again, nobody is called Blocked on the way back, and "
                           "both reach their finish");
        report.line();
    }
    return report.finish();
}

// --- A04 ---------------------------------------------------------------------------------

CaseReport run_a04(const CaseOptions& options) {
    Report report("A04 membership and moving home");
    const Mission mission = a04_mission();
    report.heading("A04: six escorts (201..206) on a moving leader, four sent to a moving target, a "
                   "same-tick exchange, the target turns, recall to the leader, a second swarm "
                   "(301..306) through the formation");
    const MissionRecording flown = fly_mission(mission);
    const MissionSummary summary = evaluate_mission(mission, flown);
    report.line("--- the mission ---");
    report.line(format_mission_summary(summary));
    for (const Failure& failure : summary.failures) {
        report.require(false, failure.check, failure.detail);
    }
    if (!options.output_dir.empty()) {
        std::error_code ignored;
        std::filesystem::create_directories(options.output_dir, ignored);
        const std::string absolute = options.output_dir + "/a04_mission.csv";
        const std::string relative = options.output_dir + "/a04_mission_leader_frame.csv";
        const bool ok = write_mission_trace(absolute, mission, flown, 3) &&
                        write_mission_trace(relative, mission, flown, 3, 0);
        report.line(std::string("trace           ") + (ok ? "" : "cannot write ") + absolute + ", " + relative);
    }

    report.require(summary.rejected_ticks == 0 && summary.orders_received == summary.orders_expected &&
                       summary.orders_expected ==
                           summary.coordination_ticks * mission.agents.size(),
                   "a04 orders",
                   "exactly one order per active agent on every tick: " +
                       std::to_string(summary.orders_received) + " orders, " +
                       std::to_string(mission.agents.size()) + " agents x " +
                       std::to_string(summary.coordination_ticks) + " ticks, ids ascending and stable");
    report.require(summary.same_tick_swaps >= 1, "a04 membership",
                   "a join and a leave of one group in the same tick happened (" +
                       std::to_string(summary.same_tick_swaps) + " such tick), and the " +
                       std::to_string(summary.changes.size()) +
                       " changes were reported exactly as the host's plan made them");
    report.require(summary.blocked_time == 0 && summary.host_assist_ticks == 0 &&
                       summary.status_counts[static_cast<std::size_t>(Status::UnavoidableConflict)] == 0,
                   "a04 no rescue",
                   "nobody Blocked, no host assistance, no unavoidable conflict; waiting " +
                       num(summary.waiting_time) + " agent-s");

    // Cross-group traffic: the two swarms keep clear of each other, they did have to (flown
    // apart, their paths cross), and the orders say whom they kept clear of.
    const GapRecord between = min_gap_between(mission, flown, a04_is_escort, a04_is_second_swarm);
    report.require(between.gap >= mission.min_surface_gap, "a04 cross-group",
                   "smallest swept gap between an escort and the second swarm " + num(between.gap) +
                       " m (agent " + id_text(between.first) + " vs agent " + id_text(between.other) +
                       ", t=" + num(between.time) + " s); required " + num(mission.min_surface_gap) + " m");
    const Mission escorts = mission_subset(mission, a04_is_escort);
    const Mission swarm = mission_subset(mission, a04_is_second_swarm);
    const MissionRecording escorts_alone = fly_mission(escorts);
    const MissionRecording swarm_alone = fly_mission(swarm);
    const GapRecord apart = cross_sweep(escorts, escorts_alone, swarm, swarm_alone);
    report.require(apart.gap < mission.min_surface_gap, "a04 cross-group",
                   "the encounter is real: flown without seeing each other, the two swarms would have "
                   "come to " + num(apart.gap) + " m (agent " + id_text(apart.first) + " vs agent " +
                       id_text(apart.other) + ", t=" + num(apart.time) + " s)");
    bool escort_saw_swarm = false;
    bool swarm_saw_escort = false;
    for (const MissionTick& tick : flown.ticks) {
        for (const Guidance& g : tick.output) {
            if (g.limiting_kind != flightweave::Entity::Agent) continue;
            if (a04_is_escort(g.id) && a04_is_second_swarm(g.limiting_id)) escort_saw_swarm = true;
            if (a04_is_second_swarm(g.id) && a04_is_escort(g.limiting_id)) swarm_saw_escort = true;
        }
    }
    report.require(summary.cross_group_limited > 0 && (escort_saw_swarm || swarm_saw_escort),
                   "a04 cross-group",
                   "orders name a member of another group as what limits them on " +
                       std::to_string(summary.cross_group_limited) + " agent-ticks (an escort limited by "
                       "the second swarm: " + (escort_saw_swarm ? "yes" : "no") +
                       "; the second swarm limited by an escort: " + (swarm_saw_escort ? "yes" : "no") + ")");

    // No pose jump: no agent moved further in a step than its speed allows (evaluated above
    // as `continuity`), in numbers.
    report.require(summary.largest_step <= summary.peak_speed / mission.physics_hz * (1 + 1e-6) + 1e-9,
                   "a04 no pose jump",
                   "largest displacement in one physics step " + num(summary.largest_step, 4) +
                       " m at a peak speed of " + num(summary.peak_speed, 4) + " m/s (" +
                       num(summary.peak_speed / mission.physics_hz, 4) + " m per step)");

    // The moving home: at the end every escort is on its station on the leader, at the
    // leader's velocity in the reference frame, under a Hold anchored to the leader.
    const Vec3 leader_velocity = mission.tracks[0].legs.back().velocity;
    bool home = true;
    double slowest = flightweave::infinity;
    for (const StationOutcome& o : summary.stations) {
        if (o.check.label != "home, at the end") continue;
        slowest = std::min(slowest, o.absolute_speed);
        home = home && o.on_station && o.order == OrderKind::Hold &&
               o.anchor_kind == flightweave::Entity::Contact && o.anchor == mission.tracks[0].contact &&
               std::fabs(o.absolute_speed - length(leader_velocity)) < mission.station.speed_tolerance &&
               o.order_velocity_error <= 1e-9 && o.rest_velocity_error <= 1e-9;
    }
    report.require(home && slowest > 1.0, "a04 moving home",
                   "all six escorts end on their stations on the leader, holding relative to it (Hold "
                   "anchored to contact " + id_text(mission.tracks[0].contact) + ", target and rest "
                   "velocity the leader's " + vec(leader_velocity) + " m/s); slowest of them in the "
                   "reference frame " + num(slowest, 4) + " m/s, not zero");

    // Deterministic, also for the tick with a join and a leave: the same mission with the
    // snapshot arrays shuffled differently every tick, and flown again.
    MissionOptions shuffled;
    shuffled.shuffle_seed = 0x5EED;
    const MissionDivergence mixed = first_divergence(flown, fly_mission(mission, shuffled));
    report.require(!mixed.diverged && mixed.compared == flown.ticks.size(), "a04 determinism",
                   "input arrays shuffled every tick: " + std::to_string(mixed.compared) +
                       " coordination ticks compared, " +
                       (mixed.diverged ? "FIRST DIVERGENT TICK " + std::to_string(mixed.tick)
                                       : std::string("commands and Memory hashes identical")));
    const MissionDivergence again = first_divergence(flown, fly_mission(mission));
    report.require(!again.diverged && again.compared == flown.ticks.size(), "a04 determinism",
                   "flown twice: " + std::to_string(again.compared) + " coordination ticks compared, " +
                       (again.diverged ? "FIRST DIVERGENT TICK " + std::to_string(again.tick)
                                       : std::string("commands and Memory hashes identical")));
    report.line();
    return report.finish();
}

// --- A05 ---------------------------------------------------------------------------------

CaseReport run_a05(const Scenario& school_with_crossing, const CaseOptions& options) {
    Report report("A05 replay and bad inputs");
    const Scenario school = with_crossing(school_with_crossing, false);
    const double save_at = 12.0;
    report.heading("A05: the A01 baseline, saved at 12 s and replayed, shuffled, at three render "
                   "rates, with the origin moved, and fed bad inputs");

    Flown reference = fly(school);
    write_trace(options, "a05_reference", reference, report);

    // --- save at 12 s, restore into a second host, fly both to the end
    {
        CoreCoordinator first(scenario_config(school), scenario_limits(school));
        CoreCoordinator second(scenario_config(school), scenario_limits(school));
        Simulator original(school, first);
        Simulator restored(school, second);
        original.run_until(save_at);
        const Checkpoint checkpoint = original.save();
        const std::uint64_t saved_tick = original.physics_tick();
        original.run();
        const bool ok = restored.restore(checkpoint);
        if (ok) restored.run();
        const Divergence state = first_divergence(original.recording(), restored.recording());
        const CommandDivergence commands =
            first_command_divergence(original.recording(), restored.recording());
        Summary::Replay& replay = reference.summary.replay;
        replay.checked = true;
        replay.saved_at = save_at;
        replay.ticks_compared = state.compared;
        replay.diverged = !ok || state.diverged || commands.diverged;
        if (state.diverged) replay.first_divergent_tick = state.tick;
        if (commands.diverged && (!state.diverged || commands.physics_tick < state.tick)) {
            replay.first_divergent_tick = commands.physics_tick;
            replay.first_divergent_agent = commands.agent;
        }
        report.run("A01 baseline (the reference run)", reference.summary);
        report.line("--- replay ---");
        report.require(ok, "a05 replay",
                       "saved at " + num(save_at) + " s (physics tick " + std::to_string(saved_tick) +
                           ") and restored into a second host");
        if (ok) {
            same_run(report, "restored run against the run it was saved from", original.recording(),
                     restored.recording());
            same_run(report, "the run that was saved against the reference run", reference.recording,
                     original.recording());
            report.require(restored.state_hash() == reference.hash, "a05 replay",
                           "final state hash of the restored run " + hex(restored.state_hash()) +
                               ", of the reference run " + hex(reference.hash));
        }
        report.line();
    }

    // --- shuffled input arrays, and render loops
    {
        report.line("--- input order and frame rate ---");
        SimOptions shuffled;
        shuffled.snapshot.shuffle_seed = 0x5EED;
        const Flown mixed = fly(school, shuffled);
        same_run(report, "agent, group and contact arrays shuffled every tick", reference.recording,
                 mixed.recording);
        for (const int hz : {24, 60, 144}) {
            const Flown rendered = fly(school, {}, hz);
            same_run(report, "driven from a " + std::to_string(hz) + " Hz render loop",
                     reference.recording, rendered.recording);
        }
        report.line();
    }

    // --- the reference origin moved
    {
        const Vec3 shift = a05_origin_shift;
        report.line("--- reference origin moved by " + vec(shift, 0) + " m ---");
        const Flown moved = fly(with_origin_shift(school, shift));
        report.run("the whole run flown in the moved frame", moved.summary);
        const PathDifference from_start = path_difference(reference.recording, moved.recording, shift);
        report.require(from_start.comparable && from_start.distance <= a05_shift_tolerance,
                       "a05 origin shift",
                       "frame moved before the run: largest difference between the relative paths " +
                           sci(from_start.distance) + " m (agent " + id_text(from_start.agent) + ", t=" +
                           num(from_start.time) + " s) over " + std::to_string(moved.recording.frames.size()) +
                           " ticks; tolerance " + sci(a05_shift_tolerance) + " m");

        bool rebased = false;
        const Flown mid = fly(school, {}, 0, false, [&](Simulator& simulator) {
            simulator.run_until(save_at);
            // FrameShift: new position = old position - translation.
            rebased = simulator.rebase(-shift);
        });
        report.run("origin moved at 12 s with rebase(), recorded in the original frame", mid.summary);
        const PathDifference in_flight = path_difference(reference.recording, mid.recording, {});
        report.require(rebased && mid.summary.rejected_ticks == 0, "a05 origin shift",
                       "rebase at " + num(save_at) + " s: Memory, bodies, berths, obstacles and orders moved "
                       "together, and no tick was rejected afterwards");
        report.require(in_flight.comparable && in_flight.distance <= a05_shift_tolerance,
                       "a05 origin shift",
                       "frame moved in flight: largest difference between the relative paths " +
                           sci(in_flight.distance) + " m (agent " + id_text(in_flight.agent) + ", t=" +
                           num(in_flight.time) + " s); tolerance " + sci(a05_shift_tolerance) + " m");
        report.line();
    }

    // --- bad inputs
    report.line("--- bad inputs, given to the library in the middle of the flight (t = 12 s) ---");
    {
        CoreCoordinator coordinator(scenario_config(school), scenario_limits(school));
        Simulator simulator(school, coordinator);
        simulator.run_until(save_at);
        WorldState world;
        world.time = simulator.time();
        world.bodies = simulator.bodies();
        const flightweave::Tick tick =
            static_cast<flightweave::Tick>(simulator.recording().coordination.size());
        const double dt = simulator.coordination_dt();
        SnapshotBuffers clean;
        build_snapshot(school, world, tick, dt, {}, clean);
        const flightweave::Config config = scenario_config(school);
        const flightweave::Limits limits = scenario_limits(school);
        const std::size_t count = clean.agents.size();
        const double nan = std::nan("");

        // Rejected by the live coordinator: nothing may be left behind.
        struct Rejected {
            std::string name;
            std::function<void(SnapshotBuffers&)> damage;
            std::vector<Problem> expected;
        };
        const std::vector<Rejected> rejected = {
            {"duplicate ids (two agents with one id)",
             [](SnapshotBuffers& b) { b.agents[1].id = b.agents[0].id; }, {Problem::DuplicateId}},
            {"invalid dt: zero", [](SnapshotBuffers& b) { b.snapshot.clock.dt = 0; },
             {Problem::DtNotPositive}},
            {"invalid dt: negative", [](SnapshotBuffers& b) { b.snapshot.clock.dt = -0.05; },
             {Problem::DtNotPositive}},
            {"invalid dt: NaN", [nan](SnapshotBuffers& b) { b.snapshot.clock.dt = nan; },
             {Problem::NotFinite, Problem::DtNotPositive}},
            {"invalid dt: not the dt of the run", [](SnapshotBuffers& b) { b.snapshot.clock.dt = 0.04; },
             {Problem::DtChanged}},
            {"non-finite data: NaN in an agent's position",
             [nan](SnapshotBuffers& b) { b.agents[3].position.y = nan; }, {Problem::NotFinite}},
            {"non-finite data: infinite velocity",
             [](SnapshotBuffers& b) { b.agents[5].velocity.x = flightweave::infinity; },
             {Problem::NotFinite}},
            {"non-finite data: NaN in an obstacle's position",
             [nan](SnapshotBuffers& b) {
                 if (!b.contacts.empty()) b.contacts[0].position.z = nan;
             },
             {Problem::NotFinite}},
            {"non-finite data: NaN in the group's frame",
             [nan](SnapshotBuffers& b) { b.groups[0].frame.position.x = nan; }, {Problem::NotFinite}},
            {"a frame the Memory was never rebased to",
             [](SnapshotBuffers& b) { b.snapshot.clock.frame_revision = 1; }, {Problem::FrameMismatch}},
        };
        const std::uint64_t memory_before = flightweave::hash(coordinator.memory());
        const std::uint64_t state_before = coordinator.state_hash();
        for (const Rejected& c : rejected) {
            SnapshotBuffers bad = copy_of(clean);
            c.damage(bad);
            const TickOutput out = coordinator.step(bad.snapshot);
            const bool named = std::find(c.expected.begin(), c.expected.end(), out.result.problem) !=
                               c.expected.end();
            report.require(!out.committed && out.orders.empty() && named &&
                               out.result.status == TickStatus::InvalidInput &&
                               flightweave::hash(coordinator.memory()) == memory_before &&
                               coordinator.state_hash() == state_before,
                           "a05 bad input",
                           c.name + ": " + (out.committed ? "COMMITTED" : "rejected") + ", " +
                               flightweave::describe(out.result.status) + " / " +
                               flightweave::describe(out.result.problem) + ", no orders, Memory hash " +
                               (flightweave::hash(coordinator.memory()) == memory_before ? "unchanged"
                                                                                         : "CHANGED"));
        }

        // Too little room: rejected with what would have sufficed, never truncated.
        const flightweave::Memory& live = coordinator.memory();
        {
            flightweave::Limits small = limits;
            small.agents = 8;
            const Bench bench = bench_step(clean.snapshot, config, live, small, true, count);
            report.require(!bench.result.committed &&
                               bench.result.status == TickStatus::CapacityExceeded &&
                               bench.result.required.agents >= count && bench.next_equals_previous &&
                               bench.output_untouched,
                           "a05 bad input",
                           "insufficient workspace (bound for 8 agents, " + std::to_string(count) +
                               " in the snapshot): " + flightweave::describe(bench.result.status) + " / " +
                               flightweave::describe(bench.result.problem) + ", required agents " +
                               std::to_string(bench.result.required.agents) + ", " +
                               std::to_string(bench.result.required_workspace_bytes) +
                               " bytes; next == previous, output untouched, nobody dropped");
        }
        {
            const Bench bench = bench_step(clean.snapshot, config, live, limits, false, count);
            report.require(!bench.result.committed &&
                               bench.result.status == TickStatus::CapacityExceeded &&
                               bench.next_equals_previous && bench.output_untouched,
                           "a05 bad input",
                           std::string("insufficient workspace (not bound at all): ") +
                               flightweave::describe(bench.result.status) + " / " +
                               flightweave::describe(bench.result.problem) +
                               "; next == previous, output untouched");
        }
        {
            const Bench bench = bench_step(clean.snapshot, config, live, limits, true, count - 1);
            report.require(!bench.result.committed &&
                               bench.result.status == TickStatus::CapacityExceeded &&
                               bench.result.required_output == count && bench.next_equals_previous &&
                               bench.output_untouched,
                           "a05 bad input",
                           "one output slot too few (" + std::to_string(count - 1) + " for " +
                               std::to_string(count) + " agents): " +
                               flightweave::describe(bench.result.status) + " / " +
                               flightweave::describe(bench.result.problem) + ", required output " +
                               std::to_string(bench.result.required_output) +
                               "; next == previous, output untouched, no neighbour silently dropped");
        }

        // Degenerate but legal: committed, complete and finite.
        const Bench normal = bench_step(clean.snapshot, config, live, limits, true, count);
        std::string why;
        report.require(normal.result.committed && complete_and_finite(normal, clean, why),
                       "a05 bad input",
                       "the undamaged snapshot from the same Memory: committed, " +
                           std::to_string(normal.result.guidance_count) + " orders" +
                           (why.empty() ? std::string() : " (" + why + ")"));
        {
            SnapshotBuffers b = copy_of(clean);
            flightweave::Group empty = b.groups[0];
            empty.id = 7777;
            b.groups.push_back(empty);
            b.snapshot.groups = b.groups;
            flightweave::Limits more = limits;
            more.groups += 1;
            const Bench bench = bench_step(b.snapshot, config, live, more, true, count);
            bool same = bench.result.committed && complete_and_finite(bench, b, why);
            for (std::size_t k = 0; same && k < count; ++k) {
                same = order_hash(bench.output[k]) == order_hash(normal.output[k]);
            }
            report.require(same, "a05 bad input",
                           "an empty group added: committed, and every one of the " +
                               std::to_string(count) + " orders is the order the undamaged snapshot gets");
        }
        {
            SnapshotBuffers b = copy_of(clean);
            const Id lost = b.agents[2].id;
            b.agents[2].group = 424242;
            const Bench bench = bench_step(b.snapshot, config, live, limits, true, count);
            const Guidance* g = order_for(bench, lost);
            const bool ok = bench.result.committed && complete_and_finite(bench, b, why) && g != nullptr &&
                            g->status == Status::MissingTarget && g->kind != OrderKind::Hold &&
                            g->kind != OrderKind::None;
            report.require(ok, "a05 bad input",
                           "unknown target (agent " + id_text(lost) + " names a group that is not there): " +
                               "committed, all " + std::to_string(bench.result.guidance_count) +
                               " agents have orders; its status \"" +
                               (g != nullptr ? flightweave::describe(g->status) : "none") + "\", order " +
                               (g != nullptr ? flightweave::describe(g->kind) : "none") +
                               (g != nullptr ? " with acceleration " + vec(g->acceleration) +
                                                   " m/s^2: it coasts under protection, no target at the origin"
                                             : std::string()));
        }
        {
            SnapshotBuffers b = copy_of(clean);
            b.groups[0].frame.valid = false;
            const Bench bench = bench_step(b.snapshot, config, live, limits, true, count);
            bool ok = bench.result.committed && complete_and_finite(bench, b, why);
            std::size_t missing = 0;
            std::size_t holds = 0;
            for (std::size_t k = 0; ok && k < bench.result.guidance_count; ++k) {
                if (bench.output[k].status == Status::MissingTarget) ++missing;
                if (bench.output[k].kind == OrderKind::Hold) ++holds;
            }
            report.require(ok && missing == count && holds == 0, "a05 bad input",
                           "the group's track invalid: committed; " + std::to_string(missing) + " of " +
                               std::to_string(count) + " agents report a missing target, " +
                               std::to_string(holds) + " are told to hold anything (a stale target at the "
                               "origin would be a Hold or a turn toward it)");
        }
        {
            SnapshotBuffers b = copy_of(clean);
            const Id one = b.agents[0].id;
            const Id other = b.agents[1].id;
            b.agents[1].position = b.agents[0].position;
            const Bench bench = bench_step(b.snapshot, config, live, limits, true, count);
            const Guidance* g1 = order_for(bench, one);
            const Guidance* g2 = order_for(bench, other);
            const bool ok = bench.result.committed && complete_and_finite(bench, b, why) && g1 != nullptr &&
                            g2 != nullptr && g1->status == Status::UnavoidableConflict &&
                            g2->status == Status::UnavoidableConflict && g1->host_assist && g2->host_assist;
            report.require(ok, "a05 bad input",
                           "coincident centres (agents " + id_text(one) + " and " + id_text(other) +
                               " at one point): committed, all " +
                               std::to_string(bench.result.guidance_count) + " orders finite; the two report \"" +
                               (g1 != nullptr ? flightweave::describe(g1->status) : "none") + "\" and \"" +
                               (g2 != nullptr ? flightweave::describe(g2->status) : "none") +
                               "\" with bounded orders (" +
                               (g1 != nullptr ? flightweave::describe(g1->kind) : "-") + ", |a| " +
                               (g1 != nullptr ? num(length(g1->acceleration), 4) : "-") + " m/s^2 and " +
                               (g2 != nullptr ? flightweave::describe(g2->kind) : "-") + ", |a| " +
                               (g2 != nullptr ? num(length(g2->acceleration), 4) : "-") +
                               " m/s^2; no direction separates two bodies at one point), host assistance asked");
        }
        {
            SnapshotBuffers b = copy_of(clean);
            b.agents.clear();
            b.snapshot.agents = b.agents;
            const Bench bench = bench_step(b.snapshot, config, live, limits, true, count);
            report.require(bench.result.committed && bench.result.guidance_count == 0, "a05 bad input",
                           std::string("no agents at all (and so an empty group): ") +
                               (bench.result.committed ? "committed" : "REJECTED") + ", " +
                               std::to_string(bench.result.guidance_count) + " orders");
        }

        // After all that the live flight carries on, and must be the reference run exactly.
        simulator.run();
        const Divergence after = first_divergence(reference.recording, simulator.recording());
        report.require(!after.diverged && simulator.state_hash() == reference.hash, "a05 bad input",
                       "a rejected tick leaves Memory intact: after " + std::to_string(rejected.size()) +
                           " rejected snapshots at 12 s the flight ends with state hash " +
                           hex(simulator.state_hash()) + " (reference " + hex(reference.hash) + "), " +
                           (after.diverged ? "FIRST DIVERGENT TICK " + std::to_string(after.tick)
                                           : std::to_string(after.compared) + " ticks identical"));
    }
    {
        // Rejected ticks that really cost the school its orders: three in a row.
        SimOptions faulty;
        faulty.tamper = [](flightweave::Tick tick, SnapshotBuffers& b) {
            if (tick >= 240 && tick < 243) b.agents[0].position.x = std::nan("");
        };
        const Flown outage = fly(school, faulty);
        report.run("three consecutive snapshots with a NaN in them (ticks 240 to 242)", outage.summary);
        report.require(outage.summary.rejected_ticks == 3 && outage.summary.passed(), "a05 bad input",
                       "three ticks rejected in flight (" + std::to_string(outage.summary.rejected_ticks) +
                           "): the orders in force carried the school, it arrives and keeps " +
                           num(outage.summary.min_gap.gap) + " m");
    }
    {
        // The school's target lost for two seconds in flight.
        SimOptions faulty;
        faulty.tamper = [](flightweave::Tick tick, SnapshotBuffers& b) {
            if (tick >= 240 && tick < 280) b.groups[0].frame.valid = false;
        };
        const Flown lost = fly(school, faulty);
        report.run("the group's track invalid for 2 s in flight (ticks 240 to 279)", lost.summary);
        const std::uint64_t missing = count_of(lost.summary, Status::MissingTarget);
        // Nobody may have been turned toward the origin of the frame meanwhile: at the end of
        // the outage every agent is still further along than it was when the outage began.
        const std::size_t begin = static_cast<std::size_t>(240 * 3);
        const std::size_t end = static_cast<std::size_t>(280 * 3);
        double least_gain = flightweave::infinity;
        if (lost.recording.frames.size() > end) {
            for (std::size_t i = 0; i < school.agents.size(); ++i) {
                const Vec3 finish = school.agents[i].finish;
                least_gain = std::min(least_gain,
                                      length(lost.recording.frames[begin].agents[i].position - finish) -
                                          length(lost.recording.frames[end].agents[i].position - finish));
            }
        }
        report.require(missing == 40 * school.agents.size() && lost.summary.rejected_ticks == 0 &&
                           lost.summary.min_gap.gap >= school.min_surface_gap && least_gain > 0,
                       "a05 bad input",
                       "target lost for 2 s: " + std::to_string(missing) +
                           " agent-ticks report a missing target (40 ticks x " +
                           std::to_string(school.agents.size()) + " agents), every agent kept on toward its "
                           "berth meanwhile (the least gained " + num(least_gain) +
                           " m), smallest swept gap " + num(lost.summary.min_gap.gap) + " m, arrived " +
                           std::to_string(lost.summary.arrived) + " of " +
                           std::to_string(lost.summary.controlled) + " by " + num(lost.summary.arrival_time) + " s");
    }
    {
        Scenario single = school;
        single.agents.resize(1);
        single.name += " (one drone)";
        const Flown alone = fly(single);
        report.run("a single drone", alone.summary);
        report.require(alone.summary.passed(), "a05 bad input",
                       "a single drone flies to its berth and holds it");
    }
    report.line();
    return report.finish();
}

}  // namespace fwhost
