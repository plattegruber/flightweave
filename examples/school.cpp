// flightweave_school: the 30-drone school (Acceptance A01) and the acceptance cases A02 to
// A05, B01 and B02 on the reference host, headless.
//
//   flightweave_school [scenario.json] [options]
//   flightweave_school [scenario.json] --case a02|a03|a04|a05|b01|b02 [--out <dir>]
//   flightweave_school --crowd-docking <first seed> <count>
//
// It prints a summary per run and exits 0 only if every acceptance assertion of every run
// it made holds (1: an assertion failed; 2: bad usage or unreadable scenario).
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/cases.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/docking_scenes.h"
#include "flightweave_host/docking_trials.h"
#include "flightweave_host/intercept.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"
#include "flightweave_host/trace.h"

#ifndef FLIGHTWEAVE_SCHOOL_FIXTURE
#define FLIGHTWEAVE_SCHOOL_FIXTURE "fixtures/school.json"
#endif

namespace {

using namespace fwhost;

struct Options {
    std::string scenario_path = FLIGHTWEAVE_SCHOOL_FIXTURE;
    std::string builtin;
    bool crossing = false;
    bool shift_auto = false;
    bool has_shift = false;
    double shift = 0;
    bool has_weak = false;
    Id weak_id = no_id;
    double weak_acceleration = 0;
    bool has_deadline = false;
    double deadline = 0;
    std::string trace_path;
    Id trace_agent = no_id;
    std::uint32_t trace_every = 3;
    std::string summary_path;
    std::string debug_path;
    bool standin = false;
    bool per_agent = false;
    int render_hz = 0;
    bool has_replay = false;
    double replay_at = 0;
    bool shuffle = false;
    std::string acceptance_case;
    std::string case_output;
    bool crowd_docking = false;
    std::uint64_t crowd_first = 0;
    std::uint64_t crowd_count = 0;
};

void usage() {
    std::cout <<
        "usage: flightweave_school [scenario.json] [options]\n"
        "  scenario.json        scenario in the school.json layout\n"
        "                       (default: " FLIGHTWEAVE_SCHOOL_FIXTURE ")\n"
        "  --case <name>        a whole acceptance case with all its runs and assertions:\n"
        "                       a02 (weaker member), a03 (encounters), a04 (membership and moving\n"
        "                       home), a05 (replay and bad inputs); a02 and a05 fly the scenario\n"
        "                       b01 (rotating socket), b02 (assignment and contention)\n"
        "  --crowd-docking <first seed> <count>\n"
        "                       random docking flights, a seed each: a line for every bad one, a\n"
        "                       summary, and exit code 1 if a rule of the checker was broken\n"
        "  --out <dir>          with --case a02 to a05: write the traces of its main runs into <dir>\n"
        "  --builtin <name>     an A03 scene instead of a file: head-on, ballistic, vertical,\n"
        "                       vertical-ballistic, unavoidable\n"
        "  --crossing           A01: run the baseline, then the run with the crossing intruder\n"
        "  --shift <s>|auto     delay the intruder's appearance by <s> seconds; 'auto' adds a\n"
        "                       second crossing run shifted to intercept the baseline paths if\n"
        "                       the nominal crossing would have missed them (implies --crossing)\n"
        "  --weak <id>:<accel>  limit one agent's acceleration and braking, m/s^2 (A02)\n"
        "  --deadline <s>       deadline of the run and of every agent (A02: 150)\n"
        "  --trace <file>       write a CSV trace (extra runs get .baseline / .shifted names)\n"
        "  --agent <id>         trace that agent only; outcomes do not change\n"
        "  --trace-every <n>    trace every n-th physics tick (default 3)\n"
        "  --summary-json <file>  write the summaries as JSON\n"
        "  --debug <file>       write the library's AgentDebug records as CSV (one row per\n"
        "                       agent per coordination tick; with --agent, that agent only);\n"
        "                       outcomes do not change\n"
        "  --per-agent          print one line per agent\n"
        "  --render-hz <hz>     drive the run from a render loop at this rate (A05)\n"
        "  --replay <s>         also save at <s> seconds, restore, and compare state hashes (A05)\n"
        "  --shuffle            shuffle the snapshot arrays every tick (A05)\n"
        "  --standin            use the stand-in coordinator (straight lines, no avoidance) and\n"
        "                       the host's own reading of an order instead of the library: for\n"
        "                       checking the host, not an acceptance run\n";
}

bool parse_double(const std::string& text, double& out) {
    char* end = nullptr;
    out = std::strtod(text.c_str(), &end);
    return end != text.c_str() && *end == '\0';
}

bool parse_id(const std::string& text, Id& out) {
    char* end = nullptr;
    const unsigned long long value = std::strtoull(text.c_str(), &end, 10);
    out = static_cast<Id>(value);
    return end != text.c_str() && *end == '\0';
}

bool parse_number(const std::string& text, std::uint64_t& out) {
    // strtoull takes a minus sign and wraps round.
    if (text.empty() || text[0] < '0' || text[0] > '9') return false;
    char* end = nullptr;
    out = std::strtoull(text.c_str(), &end, 10);
    return *end == '\0';
}

bool parse_arguments(int argc, char** argv, Options& o, std::string& error) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&](std::string& out) {
            if (i + 1 >= argc) {
                error = arg + " needs a value";
                return false;
            }
            out = argv[++i];
            return true;
        };
        std::string text;
        if (arg == "--help" || arg == "-h") {
            usage();
            std::exit(0);
        } else if (arg == "--crossing") {
            o.crossing = true;
        } else if (arg == "--standin") {
            o.standin = true;
        } else if (arg == "--per-agent") {
            o.per_agent = true;
        } else if (arg == "--shuffle") {
            o.shuffle = true;
        } else if (arg == "--builtin") {
            if (!value(o.builtin)) return false;
        } else if (arg == "--shift") {
            if (!value(text)) return false;
            o.crossing = true;
            if (text == "auto") {
                o.shift_auto = true;
            } else if (parse_double(text, o.shift)) {
                o.has_shift = true;
            } else {
                error = "--shift takes seconds or 'auto'";
                return false;
            }
        } else if (arg == "--weak") {
            if (!value(text)) return false;
            const std::size_t colon = text.find(':');
            if (colon == std::string::npos || !parse_id(text.substr(0, colon), o.weak_id) ||
                !parse_double(text.substr(colon + 1), o.weak_acceleration) ||
                !(o.weak_acceleration > 0)) {
                error = "--weak takes <id>:<acceleration>";
                return false;
            }
            o.has_weak = true;
        } else if (arg == "--deadline") {
            if (!value(text)) return false;
            if (!parse_double(text, o.deadline) || !(o.deadline > 0)) {
                error = "--deadline takes seconds";
                return false;
            }
            o.has_deadline = true;
        } else if (arg == "--case") {
            if (!value(o.acceptance_case)) return false;
        } else if (arg == "--crowd-docking") {
            o.crowd_docking = true;
            for (std::uint64_t* number : {&o.crowd_first, &o.crowd_count}) {
                if (!value(text)) return false;
                if (!parse_number(text, *number)) {
                    error = "--crowd-docking takes the first seed and how many";
                    return false;
                }
            }
            if (o.crowd_count == 0) {
                error = "--crowd-docking: a count of 0 shows nothing";
                return false;
            }
        } else if (arg == "--out") {
            if (!value(o.case_output)) return false;
        } else if (arg == "--trace") {
            if (!value(o.trace_path)) return false;
        } else if (arg == "--agent") {
            if (!value(text)) return false;
            if (!parse_id(text, o.trace_agent)) {
                error = "--agent takes an id";
                return false;
            }
        } else if (arg == "--trace-every") {
            double n = 0;
            if (!value(text)) return false;
            if (!parse_double(text, n) || n < 1) {
                error = "--trace-every takes a count";
                return false;
            }
            o.trace_every = static_cast<std::uint32_t>(n);
        } else if (arg == "--summary-json") {
            if (!value(o.summary_path)) return false;
        } else if (arg == "--debug") {
            if (!value(o.debug_path)) return false;
        } else if (arg == "--render-hz") {
            double hz = 0;
            if (!value(text)) return false;
            if (!parse_double(text, hz) || hz < 1) {
                error = "--render-hz takes a rate";
                return false;
            }
            o.render_hz = static_cast<int>(hz);
        } else if (arg == "--replay") {
            if (!value(text)) return false;
            if (!parse_double(text, o.replay_at) || o.replay_at < 0) {
                error = "--replay takes seconds";
                return false;
            }
            o.has_replay = true;
        } else if (!arg.empty() && arg[0] == '-') {
            error = "unknown option " + arg;
            return false;
        } else {
            o.scenario_path = arg;
        }
    }
    return true;
}

// Makes the directory an output file goes into, so that a first run in a fresh checkout
// can write out/school.csv. A failure shows up when the file itself cannot be opened.
void make_parent_directory(const std::string& path) {
    const std::filesystem::path parent = std::filesystem::path(path).parent_path();
    if (parent.empty()) return;
    std::error_code ignored;
    std::filesystem::create_directories(parent, ignored);
}

std::string with_suffix(const std::string& path, const std::string& suffix) {
    if (suffix.empty()) return path;
    const std::size_t slash = path.find_last_of("/\\");
    const std::size_t dot = path.find_last_of('.');
    if (dot == std::string::npos || (slash != std::string::npos && dot < slash)) {
        return path + "." + suffix;
    }
    return path.substr(0, dot) + "." + suffix + path.substr(dot);
}

struct Run {
    std::string label;
    Scenario scenario;
    Recording recording;
    ClearanceReport clearance;
    Summary summary;
};

// The library's own account of every decision, one row per agent per coordination tick.
bool write_debug_file(const std::string& path,
                      const std::vector<flightweave::AgentDebug>& records, double dt) {
    std::FILE* file = std::fopen(path.c_str(), "w");
    if (file == nullptr) return false;
    std::fputs("tick,time,id,phase,status,reason,order,candidate,tier,wrong_side,generated,"
               "evaluated,rej_invariant,rej_clean_stop,rej_intent,cost,distance,cruise,"
               "pref_vx,pref_vy,pref_vz,goal_vx,goal_vy,goal_vz,sel_ax,sel_ay,sel_az,"
               "sel_vx,sel_vy,sel_vz,sidestep_x,sidestep_y,sidestep_z,requested_acc,"
               "attainable_acc,authority,tracking_error,limiter_kind,limiter_id,limiter_check,"
               "pref_time,pref_gap,sel_time,sel_gap,required_gap,pass_x,pass_y,pass_z,"
               "detour_obstacle,stall_stage,stalled_for,changed\n",
               file);
    for (const flightweave::AgentDebug& d : records) {
        const auto entity_text = [](flightweave::Entity kind) {
            switch (kind) {
                case flightweave::Entity::Agent: return "agent";
                case flightweave::Entity::Contact: return "contact";
                case flightweave::Entity::Group: return "group";
                default: return "-";
            }
        };
        const auto id_text = [](Id id) {
            return id == no_id ? std::string("-") : std::to_string(id);
        };
        std::fprintf(file,
                     "%llu,%.3f,%llu,%s,%s,%s,%s,%u,%u,%d,%u,%u,%u,%u,%u,%.6g,%.4f,%.4f,"
                     "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,"
                     "%.4f,%.4f,%.3f,%.4f,%s,%s,%u,%.3f,%.4f,%.3f,%.4f,%.3f,%.3f,%.3f,%.3f,%s,%u,"
                     "%.2f,%u\n",
                     static_cast<unsigned long long>(d.tick), static_cast<double>(d.tick) * dt,
                     static_cast<unsigned long long>(d.id), flightweave::describe(d.phase),
                     flightweave::describe(d.status), flightweave::describe(d.reason),
                     flightweave::describe(d.order), static_cast<unsigned>(d.candidate_index),
                     static_cast<unsigned>(d.tier), d.wrong_side ? 1 : 0,
                     static_cast<unsigned>(d.candidates_generated),
                     static_cast<unsigned>(d.candidates_evaluated),
                     static_cast<unsigned>(d.rejected_invariant),
                     static_cast<unsigned>(d.rejected_clean_stop),
                     static_cast<unsigned>(d.rejected_intent), d.cost, d.distance_to_slot,
                     d.cruise_speed, d.preferred_velocity.x, d.preferred_velocity.y,
                     d.preferred_velocity.z, d.goal_velocity.x, d.goal_velocity.y,
                     d.goal_velocity.z, d.selected_acceleration.x, d.selected_acceleration.y,
                     d.selected_acceleration.z, d.selected_velocity.x, d.selected_velocity.y,
                     d.selected_velocity.z, d.sidestep.x, d.sidestep.y, d.sidestep.z,
                     d.requested_acceleration, d.attainable_acceleration, d.authority_scale,
                     d.tracking_error, entity_text(d.limiter_kind),
                     id_text(d.limiter_id).c_str(), static_cast<unsigned>(d.limiter_check),
                     d.preferred_closest_time, d.preferred_closest_gap, d.selected_closest_time,
                     d.selected_closest_gap, d.required_gap, d.pass_side.x, d.pass_side.y,
                     d.pass_side.z, id_text(d.detour_obstacle).c_str(),
                     static_cast<unsigned>(d.stall_stage), d.stalled_for,
                     static_cast<unsigned>(d.changed));
    }
    return std::fclose(file) == 0;
}

// "median 0.41 ms, p95 0.78 ms, p99 0.90 ms, max 1.2 ms over 1080 calls"
std::string step_time_note(std::vector<double> seconds) {
    if (seconds.empty()) return {};
    std::sort(seconds.begin(), seconds.end());
    const auto at = [&](double q) {
        const std::size_t k = static_cast<std::size_t>(q * static_cast<double>(seconds.size() - 1));
        return seconds[k] * 1e3;
    };
    char text[200];
    std::snprintf(text, sizeof(text),
                  "step() wall time: median %.3f ms, p95 %.3f ms, p99 %.3f ms, max %.3f ms over "
                  "%zu calls",
                  at(0.5), at(0.95), at(0.99), seconds.back() * 1e3, seconds.size());
    return text;
}

std::unique_ptr<Coordinator> make_coordinator(const Scenario& scenario, const Options& o) {
    if (o.standin) return std::make_unique<StandinCoordinator>();
    return std::make_unique<CoreCoordinator>(scenario_config(scenario), scenario_limits(scenario));
}

SimOptions sim_options(const Options& o) {
    SimOptions options;
    if (o.standin) options.reference = reference_model;
    if (o.shuffle) options.snapshot.shuffle_seed = 0x5EEDu;
    return options;
}

// Runs one scenario to its end and evaluates it. `suffix` names the extra output files.
bool execute(const Scenario& scenario, const Options& o, const std::string& label,
             const std::string& suffix, Run& run) {
    run.label = label;
    run.scenario = scenario;
    const std::unique_ptr<Coordinator> coordinator = make_coordinator(scenario, o);
    CoreCoordinator* const core = o.standin ? nullptr
                                            : static_cast<CoreCoordinator*>(coordinator.get());
    if (core != nullptr && !o.debug_path.empty()) core->enable_debug(o.trace_agent);
    Simulator simulator(scenario, *coordinator, sim_options(o));
    if (!simulator.valid()) {
        std::cerr << "error: " << simulator.error() << "\n";
        return false;
    }
    const auto started = std::chrono::steady_clock::now();
    if (o.render_hz > 0) {
        const RenderLoopStats stats = run_render_loop(simulator, o.render_hz);
        std::cout << "render loop     " << o.render_hz << " Hz: " << stats.frames << " frames, "
                  << stats.physics_steps << " physics steps, at most "
                  << stats.most_steps_in_a_frame << " per frame\n";
    } else {
        simulator.run();
    }
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    run.recording = simulator.recording();
    run.clearance = check_clearance(scenario, run.recording);
    run.summary = evaluate(scenario, run.recording, run.clearance);
    run.summary.coordinator = coordinator->name();
    run.summary.wall_seconds = wall;
    if (core != nullptr) {
        const std::string note = step_time_note(core->step_seconds());
        if (!note.empty()) run.summary.notes.push_back(note);
    }

    // The first rejected tick says why the library refused, which is otherwise invisible.
    for (const CoordinationRecord& record : run.recording.coordination) {
        if (record.committed) continue;
        run.summary.notes.push_back(
            std::string("first rejected tick ") + std::to_string(record.tick) + ": " +
            flightweave::describe(record.status) + ", " + flightweave::describe(record.problem));
        break;
    }

    if (o.has_replay) {
        // A05: save at the given time, restore into a second host, fly both to the end.
        const std::unique_ptr<Coordinator> first = make_coordinator(scenario, o);
        const std::unique_ptr<Coordinator> second = make_coordinator(scenario, o);
        Simulator original(scenario, *first, sim_options(o));
        Simulator restored(scenario, *second, sim_options(o));
        original.run_until(o.replay_at);
        const Checkpoint checkpoint = original.save();
        original.run();
        bool ok = restored.restore(checkpoint);
        if (ok) restored.run();
        const Divergence against_saved = first_divergence(original.recording(), restored.recording());
        const Divergence against_run = first_divergence(run.recording, original.recording());
        if (!ok) {
            run.summary.failures.push_back({"replay", "the saved state could not be restored"});
        } else if (against_saved.diverged) {
            run.summary.failures.push_back(
                {"replay", "restored run diverges from the saved run at physics tick " +
                               std::to_string(against_saved.tick)});
        } else if (against_run.diverged) {
            run.summary.failures.push_back(
                {"replay", "a repeated run diverges at physics tick " + std::to_string(against_run.tick)});
        } else {
            char text[160];
            std::snprintf(text, sizeof(text),
                          "replay: saved at %g s and restored, %zu ticks compared, state hashes "
                          "identical; repeated run identical over %zu ticks",
                          o.replay_at, against_saved.compared, against_run.compared);
            run.summary.notes.push_back(text);
        }
    }

    std::cout << "--- " << label << " ---\n" << format_summary(run.summary, o.per_agent);
    if (!o.trace_path.empty()) {
        TraceOptions trace;
        trace.only_agent = o.trace_agent;
        trace.every = o.trace_every;
        TraceStats stats;
        const std::string path = with_suffix(o.trace_path, suffix);
        make_parent_directory(path);
        if (write_trace_file(path, scenario, run.recording, run.clearance, trace, &stats)) {
            std::cout << "trace           " << path << " (" << stats.rows << " rows)\n";
        } else {
            std::cerr << "error: cannot write " << path << "\n";
            return false;
        }
    }
    if (core != nullptr && !o.debug_path.empty()) {
        const std::string path = with_suffix(o.debug_path, suffix);
        make_parent_directory(path);
        const double dt = 1.0 / static_cast<double>(scenario.coordination_hz);
        if (write_debug_file(path, core->debug_log(), dt)) {
            std::cout << "debug           " << path << " (" << core->debug_log().size()
                      << " records)\n";
        } else {
            std::cerr << "error: cannot write " << path << "\n";
            return false;
        }
    }
    std::cout << std::endl;
    return true;
}

std::string intercept_json(const InterceptAnalysis& a) {
    char buffer[512];
    std::snprintf(buffer, sizeof(buffer),
                  "{\"required_gap_m\": %.6g, \"nominal_gap_m\": %.6g, \"nominal_agent\": %llu, "
                  "\"nominal_time_s\": %.6g, \"nominal_intercepts\": %s, \"shift_found\": %s, "
                  "\"shift_s\": %.9g, \"shifted_gap_m\": %.6g, \"shifted_agent\": %llu, "
                  "\"shifted_agents_inside\": %u}",
                  a.required_gap, a.nominal.gap, static_cast<unsigned long long>(a.nominal.first),
                  a.nominal.time, a.nominal_intercepts ? "true" : "false",
                  a.shift_found ? "true" : "false", a.shift, a.shifted.gap,
                  static_cast<unsigned long long>(a.shifted.first), a.shifted_agents_inside);
    return buffer;
}

int fly_crowd(std::uint64_t first, std::uint64_t count) {
    CrowdTally tally;
    for (std::uint64_t k = 0; k < count; ++k) {
        const CrowdFlight flight = fly_wide_crowd(first + k);
        if (flight.bad()) std::cout << flight.line() << std::endl;  // long runs are watched
        tally.add(flight);
    }
    std::cout << tally.summary() << "overall         " << (tally.broken == 0 ? "PASS" : "FAIL")
              << "\n";
    return tally.broken == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    std::string error;
    if (!parse_arguments(argc, argv, o, error)) {
        std::cerr << "error: " << error << "\n";
        usage();
        return 2;
    }

    if (!o.acceptance_case.empty()) {
        CaseOptions options;
        options.output_dir = o.case_output;
        CaseReport report;
        if (o.acceptance_case == "a03") {
            report = run_a03(options);
        } else if (o.acceptance_case == "a04") {
            report = run_a04(options);
        } else if (o.acceptance_case == "b01") {
            report = run_b01(options);
        } else if (o.acceptance_case == "b02") {
            report = run_b02(options);
        } else if (o.acceptance_case == "a02" || o.acceptance_case == "a05") {
            const LoadResult loaded = load_scenario(o.scenario_path);
            if (!loaded.ok) {
                std::cerr << "error: " << o.scenario_path << ": " << loaded.error << "\n";
                return 2;
            }
            report = o.acceptance_case == "a02" ? run_a02(loaded.scenario, options)
                                                : run_a05(loaded.scenario, options);
        } else {
            std::cerr << "error: unknown --case " << o.acceptance_case << "\n";
            return 2;
        }
        std::cout << report.text;
        for (const Failure& failure : report.failures) {
            std::cout << "FAILED          [" << failure.check << "] " << failure.detail << "\n";
        }
        std::cout << "overall         " << (report.passed() ? "PASS" : "FAIL") << "\n";
        return report.passed() ? 0 : 1;
    }

    if (o.crowd_docking) return fly_crowd(o.crowd_first, o.crowd_count);

    Scenario scenario;
    if (!o.builtin.empty()) {
        if (o.builtin == "head-on") {
            scenario = head_on_pair();
        } else if (o.builtin == "ballistic") {
            scenario = head_on_ballistic();
        } else if (o.builtin == "vertical") {
            scenario = head_on_vertical(false);
        } else if (o.builtin == "vertical-ballistic") {
            scenario = head_on_vertical(true);
        } else if (o.builtin == "unavoidable") {
            scenario = head_on_unavoidable();
        } else {
            std::cerr << "error: unknown --builtin " << o.builtin << "\n";
            return 2;
        }
    } else {
        LoadResult loaded = load_scenario(o.scenario_path);
        if (!loaded.ok) {
            std::cerr << "error: " << o.scenario_path << ": " << loaded.error << "\n";
            return 2;
        }
        scenario = std::move(loaded.scenario);
    }
    if (o.has_weak) {
        bool found = false;
        scenario = with_ability(std::move(scenario), o.weak_id, o.weak_acceleration,
                                o.weak_acceleration, &found);
        if (!found) {
            std::cerr << "error: --weak names an unknown agent\n";
            return 2;
        }
        scenario.name += " (agent " + std::to_string(o.weak_id) + " limited)";
    }
    if (o.has_deadline) scenario = with_deadline(std::move(scenario), o.deadline);
    if (o.crossing && !scenario.has_intruder) {
        std::cerr << "error: the scenario has no optional crossing\n";
        return 2;
    }

    std::cout << "flightweave " << flightweave::version_major << "." << flightweave::version_minor
              << "." << flightweave::version_patch << ", reference host; compiler "
#if defined(__clang__)
              << "clang " << __clang_version__
#elif defined(__GNUC__)
              << "gcc " << __VERSION__
#elif defined(_MSC_VER)
              << "msvc " << _MSC_VER
#else
              << "unknown"
#endif
              << "; fixed step 1/" << scenario.physics_hz << " s, coordination 1/"
              << scenario.coordination_hz << " s\n";
    if (o.standin) {
        std::cout << "NOTE: stand-in coordinator. This checks the host; it is not an acceptance run.\n";
    }
    std::cout << "\n";

    std::vector<Run> runs;
    InterceptAnalysis analysis;
    bool analysed = false;
    bool ok = true;

    const auto add_run = [&](const Scenario& s, const std::string& label, const std::string& suffix) {
        runs.emplace_back();
        if (!execute(s, o, label, suffix, runs.back())) {
            ok = false;
            return false;
        }
        return true;
    };

    if (!o.crossing) {
        if (!add_run(with_crossing(scenario, false), "run", "")) return 2;
    } else {
        // A01: the baseline first, without the crossing; it is kept, and it is what the
        // intruder is swept through to see whether the crossing run means anything.
        if (!add_run(with_crossing(scenario, false), "baseline (no crossing)", "baseline")) return 2;
        analysis = analyze_intercept(scenario, runs.back().recording);
        analysed = true;
        std::cout << "--- intruder swept through the baseline paths ---\n";
        std::printf("nominal schedule  min gap %.3f m (agent %llu, t=%.3f s); required %.3f m: %s\n",
                    analysis.nominal.gap, static_cast<unsigned long long>(analysis.nominal.first),
                    analysis.nominal.time, analysis.required_gap,
                    analysis.nominal_intercepts
                        ? "the baseline would have been hit, so the crossing run exercises avoidance"
                        : "the baseline would have passed clear");
        if (analysis.shift_found) {
            std::printf("intercepting shift %+.4f s: min gap %.3f m (agent %llu, t=%.3f s), "
                        "%u baseline agent(s) inside the required gap\n",
                        analysis.shift, analysis.shifted.gap,
                        static_cast<unsigned long long>(analysis.shifted.first),
                        analysis.shifted.time, analysis.shifted_agents_inside);
        } else {
            std::printf("no change of schedule makes the intruder meet a baseline path\n");
        }
        std::cout << std::endl;

        const double shift = o.has_shift ? o.shift : 0.0;
        if (!add_run(with_crossing(scenario, true, shift),
                     o.has_shift ? "crossing, shifted by request" : "crossing, nominal schedule", "")) {
            return 2;
        }
        if (o.shift_auto) {
            if (!analysis.nominal_intercepts && analysis.shift_found) {
                // The documented second run: same intruder, appearance time moved so that it
                // meets the paths the school flies when left alone.
                if (!add_run(with_crossing(scenario, true, analysis.shift),
                             "crossing, shifted to intercept the baseline", "shifted")) {
                    return 2;
                }
            } else if (!analysis.nominal_intercepts) {
                std::cout << "note: no intercepting shift exists; no second crossing run was made\n\n";
            } else {
                std::cout << "note: the nominal crossing already intercepts the baseline; no shifted "
                             "run is needed\n\n";
            }
        }
    }

    bool passed = ok;
    for (const Run& run : runs) passed = passed && run.summary.passed();

    if (!o.summary_path.empty()) {
        make_parent_directory(o.summary_path);
        std::ofstream file(o.summary_path);
        if (!file) {
            std::cerr << "error: cannot write " << o.summary_path << "\n";
            return 2;
        }
        file << "{\n\"passed\": " << (passed ? "true" : "false") << ",\n";
        if (analysed) file << "\"intercept\": " << intercept_json(analysis) << ",\n";
        file << "\"runs\": [\n";
        for (std::size_t i = 0; i < runs.size(); ++i) {
            file << "{\"label\": \"" << runs[i].label << "\", \"summary\": "
                 << summary_json(runs[i].summary) << "}" << (i + 1 < runs.size() ? "," : "") << "\n";
        }
        file << "]\n}\n";
    }

    std::cout << "overall         " << (passed ? "PASS" : "FAIL") << " (" << runs.size() << " run"
              << (runs.size() == 1 ? "" : "s") << ")\n";
    return passed ? 0 : 1;
}
