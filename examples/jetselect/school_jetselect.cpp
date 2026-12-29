// flightweave_school_jetselect: Acceptance A01 again, with every drone a rigid body flown by
// jetselect (fixtures/hardware.json: 16 trim jets, the main engine inhibited, attitude held).
//
//   flightweave_school_jetselect [scenario.json] [options]
//
// The coordination is the same library and the same host as flightweave_school: the same
// simulator loop, snapshot construction, independent swept clearance checker and acceptance
// evaluation. Only the pilot differs: fwjet::JetSelectPilot calls jetselect::step once per
// body per physics tick and the nozzle forces it returns are integrated on a rigid body.
//
// It prints the reference host's summary per run, then what the JetSelect execution added
// (tracking error, saturation, peak acceleration, attitude, main engine), and exits 0 only
// if every assertion of every run holds (1: an assertion failed; 2: bad usage or input).
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/intercept.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"
#include "flightweave_host/trace.h"
#include "flightweave_jetselect/drone.h"
#include "flightweave_jetselect/pilot.h"
#include "jetselect/jetselect.h"

// Generated at configure time: which jetselect revision this was built against.
#if __has_include("jetselect_built_from.h")
#include "jetselect_built_from.h"
#endif

#ifndef FLIGHTWEAVE_SCHOOL_FIXTURE
#define FLIGHTWEAVE_SCHOOL_FIXTURE "fixtures/school.json"
#endif
#ifndef FLIGHTWEAVE_HARDWARE_FIXTURE
#define FLIGHTWEAVE_HARDWARE_FIXTURE "fixtures/hardware.json"
#endif
#ifndef FLIGHTWEAVE_JETSELECT_BUILT_FROM
#define FLIGHTWEAVE_JETSELECT_BUILT_FROM "unknown revision"
#endif

namespace {

using namespace fwhost;
namespace js = jetselect;

// An attitude further than this from the one to keep fails the run ("keep attitude
// fixed"). It is jetselect's own default tolerance for reporting an orientation reached.
constexpr double attitude_limit = 1.0 * 3.14159265358979323846 / 180.0;  // rad

struct Options {
    std::string scenario_path = FLIGHTWEAVE_SCHOOL_FIXTURE;
    std::string hardware_path = FLIGHTWEAVE_HARDWARE_FIXTURE;
    bool crossing = false;
    bool shift_auto = false;
    bool has_shift = false;
    double shift = 0;
    bool has_deadline = false;
    double deadline = 0;
    std::string trace_path;
    Id trace_agent = no_id;
    std::uint32_t trace_every = 3;
    std::string summary_path;
    bool per_agent = false;
    bool compare = true;
    // Diagnostic variants of the drone; with either, this is not an acceptance run.
    double thrust_factor = 1.0;
    double true_mass_factor = 1.0;
};

void usage() {
    std::cout <<
        "usage: flightweave_school_jetselect [scenario.json] [options]\n"
        "  scenario.json        scenario in the school.json layout\n"
        "                       (default: " FLIGHTWEAVE_SCHOOL_FIXTURE ")\n"
        "  --hardware <file>    the drone, in the hardware.json layout\n"
        "                       (default: " FLIGHTWEAVE_HARDWARE_FIXTURE ")\n"
        "  --crossing           A01: run the baseline, then the run with the crossing intruder\n"
        "  --shift <s>|auto     delay the intruder's appearance by <s> seconds; 'auto' adds a\n"
        "                       second crossing run shifted to intercept the baseline paths if\n"
        "                       the nominal crossing would have missed them (implies --crossing)\n"
        "  --deadline <s>       deadline of the run and of every agent\n"
        "  --trace <file>       write a CSV trace (extra runs get .baseline / .shifted names)\n"
        "  --agent <id>         trace that agent only; outcomes do not change\n"
        "  --trace-every <n>    trace every n-th physics tick (default 3)\n"
        "  --summary-json <file>  write the summaries as JSON\n"
        "  --per-agent          print one line per agent, and one per body for jetselect\n"
        "  --no-reference       do not also fly each run on the reference host for comparison\n"
        "  --thrust-factor <f>  diagnostic: every outlet's thrust cap times <f> (jetselect knows,\n"
        "                       the Ability given to the library does not)\n"
        "  --true-mass-factor <f>  diagnostic: the real mass and inertia times <f> (jetselect is\n"
        "                       still told the nominal ones)\n"
        "                       With either, the drone is no longer the provided one: the run\n"
        "                       shows what saturation and tracking error do, it is not A01.\n";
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
        } else if (arg == "--per-agent") {
            o.per_agent = true;
        } else if (arg == "--no-reference") {
            o.compare = false;
        } else if (arg == "--hardware") {
            if (!value(o.hardware_path)) return false;
        } else if (arg == "--thrust-factor" || arg == "--true-mass-factor") {
            double& factor = arg == "--thrust-factor" ? o.thrust_factor : o.true_mass_factor;
            if (!value(text)) return false;
            if (!parse_double(text, factor) || !(factor > 0)) {
                error = arg + " takes a positive factor";
                return false;
            }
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
        } else if (arg == "--deadline") {
            if (!value(text)) return false;
            if (!parse_double(text, o.deadline) || !(o.deadline > 0)) {
                error = "--deadline takes seconds";
                return false;
            }
            o.has_deadline = true;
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
        } else if (!arg.empty() && arg[0] == '-') {
            error = "unknown option " + arg;
            return false;
        } else {
            o.scenario_path = arg;
        }
    }
    return true;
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

std::string text(const char* format, double value) {
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), format, value);
    return buffer;
}

// A maximum and the body it belongs to.
struct Peak {
    double value = 0;
    Id id = no_id;
    void consider(double candidate, Id who) {
        if (id == no_id || candidate > value) {
            value = candidate;
            id = who;
        }
    }
};

// The JetSelect execution of one run, over all bodies.
struct Execution {
    std::size_t bodies = 0;
    std::uint64_t ticks = 0;
    std::uint64_t steps = 0;
    std::uint64_t idle_ticks = 0;
    std::array<std::uint64_t, fwjet::jetselect_status_count> status{};
    std::uint64_t thruster_saturated_ticks = 0;
    std::uint64_t limiter_ticks = 0;
    double min_force_fraction = 1.0;
    double min_torque_fraction = 1.0;
    Peak shortfall;
    Peak velocity_error;
    Peak reference_error;
    Peak station_error;
    Peak station_error_ratio;
    Peak commanded_acceleration;
    Peak acceleration;
    Peak force_error;
    Peak attitude_error;
    Peak angular_speed;
    Peak main_thrust;
    Peak trim_throttle;
    double impulse = 0;
    double propellant = 0;
    double step_seconds = 0;
    // Config::safety, for the comparison only.
    double tracking_tolerance = 0;     // m
    double hold_allowance_factor = 0;  // position tolerances

    // The same scenario on the reference host (point masses), when it was flown.
    bool compared = false;
    std::uint32_t reference_arrived = 0;
    std::uint32_t reference_controlled = 0;
    double reference_arrival_time = 0;
    double reference_min_gap = 0;
    double position_difference = 0;  // m, largest, same agent, same physics tick
    Id position_difference_id = no_id;
    double position_difference_time = 0;
    std::size_t frames_compared = 0;
};

struct BodyLog {
    Id id = no_id;
    std::shared_ptr<fwjet::PilotLog> log;
};

Execution collect(const std::vector<BodyLog>& logs) {
    Execution e;
    e.bodies = logs.size();
    for (const BodyLog& body : logs) {
        const fwjet::PilotLog& log = *body.log;
        e.ticks += log.ticks;
        e.steps += log.steps;
        e.idle_ticks += log.idle_ticks;
        for (std::size_t i = 0; i < e.status.size(); ++i) e.status[i] += log.status[i];
        e.thruster_saturated_ticks += log.thruster_saturated_ticks;
        e.limiter_ticks += log.limiter_ticks;
        e.min_force_fraction = std::min(e.min_force_fraction, log.min_force_fraction);
        e.min_torque_fraction = std::min(e.min_torque_fraction, log.min_torque_fraction);
        e.shortfall.consider(log.max_shortfall, body.id);
        e.velocity_error.consider(log.max_velocity_error, body.id);
        e.reference_error.consider(log.max_reference_error, body.id);
        e.station_error.consider(log.max_station_error, body.id);
        e.station_error_ratio.consider(log.max_station_error_ratio, body.id);
        e.commanded_acceleration.consider(log.max_commanded_acceleration, body.id);
        e.acceleration.consider(log.max_acceleration, body.id);
        e.force_error.consider(log.max_force_error, body.id);
        e.attitude_error.consider(log.max_attitude_error, body.id);
        e.angular_speed.consider(log.max_angular_speed, body.id);
        e.main_thrust.consider(log.max_main_thrust, body.id);
        e.trim_throttle.consider(log.max_trim_throttle, body.id);
        e.impulse += log.impulse;
        e.propellant += log.propellant;
        e.step_seconds += log.step_seconds;
    }
    return e;
}

const char* status_name(std::size_t index) {
    return js::describe(static_cast<js::Status>(index));
}

std::string format_execution(const Execution& e, const std::vector<BodyLog>& logs,
                             bool per_agent) {
    const double degrees = 180.0 / 3.14159265358979323846;
    std::ostringstream out;
    out << "bodies          " << e.bodies << " rigid bodies, " << e.steps
        << " jetselect::step calls (one per body per physics tick; " << e.idle_ticks
        << " ticks without one)\n";
    out << "jetselect status";
    for (std::size_t i = 0; i < e.status.size(); ++i) {
        out << " " << status_name(i) << "=" << e.status[i];
    }
    out << "\n";
    out << "saturation      thrusters: " << e.thruster_saturated_ticks
        << " agent physics ticks (smallest force fraction " << text("%.6f", e.min_force_fraction)
        << ", torque fraction " << text("%.6f", e.min_torque_fraction)
        << "; largest feedforward shortfall " << text("%.4f", e.shortfall.value)
        << " m/s^2); pilot limiter: " << e.limiter_ticks << "\n";
    out << "tracking        " << text("%.3e", e.reference_error.value)
        << " m from the reference motion at most (agent " << e.reference_error.id
        << "; tolerance " << text("%.3f", e.tracking_tolerance) << " m); velocity "
        << text("%.3e", e.velocity_error.value) << " m/s from the setpoint at most (agent "
        << e.velocity_error.id << ")\n";
    out << "station (Hold)  " << text("%.4f", e.station_error.value)
        << " m from the point to keep at most (agent " << e.station_error.id << "), "
        << text("%.3f", e.station_error_ratio.value) << " position tolerances (certified: "
        << text("%.2f", e.hold_allowance_factor) << ")\n";
    out << "acceleration    realised " << text("%.6f", e.acceleration.value)
        << " m/s^2 at most (agent " << e.acceleration.id << "); asked of jetselect "
        << text("%.6f", e.commanded_acceleration.value) << " m/s^2 at most; force error "
        << text("%.3e", e.force_error.value) << " N at most\n";
    out << "attitude        " << text("%.3e", e.attitude_error.value * degrees)
        << " deg from the attitude to keep at most; " << text("%.3e", e.angular_speed.value)
        << " rad/s at most\n";
    out << "main engine     " << text("%.6f", e.main_thrust.value)
        << " N at most (inhibited: Availability::Disabled)\n";
    out << "trim jets       throttle " << text("%.4f", e.trim_throttle.value)
        << " at most (agent " << e.trim_throttle.id << "); impulse "
        << text("%.4g", e.impulse) << " N s, propellant " << text("%.2f", e.propellant)
        << " kg over all bodies\n";
    if (e.steps > 0) {
        out << "jetselect cost  " << text("%.1f", e.step_seconds * 1e6 / static_cast<double>(e.steps))
            << " us per step, " << text("%.3f", e.step_seconds) << " s of wall time in all\n";
    }
    if (e.compared) {
        out << "reference host  the same run with point masses: arrived " << e.reference_arrived
            << " of " << e.reference_controlled;
        if (e.reference_controlled > 0 && e.reference_arrived == e.reference_controlled) {
            out << ", last at " << text("%.3f", e.reference_arrival_time) << " s";
        }
        out << ", min swept gap " << text("%.3f", e.reference_min_gap)
            << " m; positions differ by " << text("%.3e", e.position_difference) << " m at most";
        if (e.position_difference_id != no_id) {
            out << " (agent " << e.position_difference_id << ", t="
                << text("%.3f", e.position_difference_time) << " s)";
        }
        out << " over " << e.frames_compared << " common ticks\n";
    }
    if (per_agent) {
        out << "  id      steps  thr_sat limiter  ref_err_m  station_m  vel_err_mps  peak_a  "
               "att_deg    throttle  main_N\n";
        for (const BodyLog& body : logs) {
            const fwjet::PilotLog& log = *body.log;
            char line[220];
            std::snprintf(line, sizeof(line),
                          "  %-7llu %-6llu %-7llu %-7llu  %9.3e  %9.4f  %11.3e  %6.4f  %9.3e  %7.4f  %6.3f\n",
                          static_cast<unsigned long long>(body.id),
                          static_cast<unsigned long long>(log.steps),
                          static_cast<unsigned long long>(log.thruster_saturated_ticks),
                          static_cast<unsigned long long>(log.limiter_ticks),
                          log.max_reference_error, log.max_station_error,
                          log.max_velocity_error, log.max_acceleration,
                          log.max_attitude_error * degrees, log.max_trim_throttle,
                          log.max_main_thrust);
            out << line;
        }
    }
    return out.str();
}

std::string execution_json(const Execution& e) {
    std::ostringstream out;
    out << "{\"bodies\": " << e.bodies << ", \"steps\": " << e.steps << ", \"idle_ticks\": "
        << e.idle_ticks << ", \"status\": {";
    for (std::size_t i = 0; i < e.status.size(); ++i) {
        out << (i > 0 ? ", " : "") << "\"" << status_name(i) << "\": " << e.status[i];
    }
    out << "}, \"thruster_saturated_ticks\": " << e.thruster_saturated_ticks
        << ", \"limiter_ticks\": " << e.limiter_ticks
        << ", \"min_force_fraction\": " << text("%.9g", e.min_force_fraction)
        << ", \"min_torque_fraction\": " << text("%.9g", e.min_torque_fraction)
        << ", \"max_feedforward_shortfall_mps2\": " << text("%.9g", e.shortfall.value)
        << ", \"max_reference_error_m\": " << text("%.9g", e.reference_error.value)
        << ", \"max_reference_error_agent\": " << e.reference_error.id
        << ", \"max_station_error_m\": " << text("%.9g", e.station_error.value)
        << ", \"max_station_error_position_tolerances\": "
        << text("%.9g", e.station_error_ratio.value)
        << ", \"hold_allowance_factor\": " << text("%.9g", e.hold_allowance_factor)
        << ", \"tracking_tolerance_m\": " << text("%.9g", e.tracking_tolerance)
        << ", \"max_velocity_error_mps\": " << text("%.9g", e.velocity_error.value)
        << ", \"max_acceleration_mps2\": " << text("%.9g", e.acceleration.value)
        << ", \"max_commanded_acceleration_mps2\": " << text("%.9g", e.commanded_acceleration.value)
        << ", \"max_force_error_N\": " << text("%.9g", e.force_error.value)
        << ", \"max_attitude_error_rad\": " << text("%.9g", e.attitude_error.value)
        << ", \"max_angular_speed_radps\": " << text("%.9g", e.angular_speed.value)
        << ", \"max_main_thrust_N\": " << text("%.9g", e.main_thrust.value)
        << ", \"max_trim_throttle\": " << text("%.9g", e.trim_throttle.value)
        << ", \"impulse_Ns\": " << text("%.9g", e.impulse)
        << ", \"propellant_kg\": " << text("%.9g", e.propellant)
        << ", \"jetselect_step_seconds\": " << text("%.6g", e.step_seconds);
    if (e.compared) {
        out << ", \"reference_host\": {\"arrived\": " << e.reference_arrived
            << ", \"arrival_time_s\": " << text("%.9g", e.reference_arrival_time)
            << ", \"min_gap_m\": " << text("%.9g", e.reference_min_gap)
            << ", \"max_position_difference_m\": " << text("%.9g", e.position_difference)
            << ", \"frames_compared\": " << e.frames_compared << "}";
    }
    out << "}";
    return out.str();
}

struct Run {
    std::string label;
    Scenario scenario;
    Recording recording;
    ClearanceReport clearance;
    Summary summary;
    Execution execution;
};

// "median 0.41 ms, p95 0.78 ms, p99 0.90 ms, max 1.2 ms over 1080 calls"
std::string step_time_note(std::vector<double> seconds) {
    if (seconds.empty()) return {};
    std::sort(seconds.begin(), seconds.end());
    const auto at = [&](double q) {
        const std::size_t k = static_cast<std::size_t>(q * static_cast<double>(seconds.size() - 1));
        return seconds[k] * 1e3;
    };
    char note[200];
    std::snprintf(note, sizeof(note),
                  "step() wall time: median %.3f ms, p95 %.3f ms, p99 %.3f ms, max %.3f ms over "
                  "%zu calls",
                  at(0.5), at(0.95), at(0.99), seconds.back() * 1e3, seconds.size());
    return note;
}

// The same scenario on the reference host, to say how far the rigid bodies flew from what
// point masses fly under the same coordination.
void compare_with_reference_host(const Scenario& scenario, const Recording& flown, Execution& e) {
    CoreCoordinator coordinator(scenario_config(scenario), scenario_limits(scenario));
    Simulator simulator(scenario, coordinator);
    if (!simulator.valid()) return;
    simulator.run();
    const Recording& reference = simulator.recording();
    const Summary summary = evaluate(scenario, reference, check_clearance(scenario, reference));
    e.compared = true;
    e.reference_arrived = summary.arrived;
    e.reference_controlled = summary.controlled;
    e.reference_arrival_time = summary.arrival_time;
    e.reference_min_gap = summary.min_gap.gap;
    const std::size_t frames = std::min(flown.frames.size(), reference.frames.size());
    for (std::size_t f = 0; f < frames; ++f) {
        const Frame& a = flown.frames[f];
        const Frame& b = reference.frames[f];
        if (a.tick != b.tick || a.agents.size() != b.agents.size()) break;
        ++e.frames_compared;
        for (std::size_t i = 0; i < a.agents.size(); ++i) {
            const double difference = flightweave::length(a.agents[i].position - b.agents[i].position);
            if (difference > e.position_difference) {
                e.position_difference = difference;
                e.position_difference_id = flown.ids[i];
                e.position_difference_time = a.time;
            }
        }
    }
}

// Runs one scenario to its end with JetSelect bodies and evaluates it. `suffix` names the
// extra output files.
bool execute(const Scenario& scenario, const std::shared_ptr<const fwjet::Drone>& drone,
             const Options& o, const std::string& label, const std::string& suffix, Run& run) {
    run.label = label;
    run.scenario = scenario;
    const flightweave::Config config = scenario_config(scenario);
    CoreCoordinator coordinator(config, scenario_limits(scenario));

    std::vector<BodyLog> logs;
    SimOptions options;
    options.pilot_factory = [&logs, &drone](const AgentSpec& spec) {
        logs.push_back({spec.id, std::make_shared<fwjet::PilotLog>()});
        return std::unique_ptr<Pilot>(
            std::make_unique<fwjet::JetSelectPilot>(drone, logs.back().log));
    };
    Simulator simulator(scenario, coordinator, options);
    if (!simulator.valid()) {
        std::cerr << "error: " << simulator.error() << "\n";
        return false;
    }
    const auto started = std::chrono::steady_clock::now();
    simulator.run();
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();

    // The same checker and the same evaluation as the reference host.
    run.recording = simulator.recording();
    run.clearance = check_clearance(scenario, run.recording);
    run.summary = evaluate(scenario, run.recording, run.clearance);
    run.summary.coordinator = std::string(coordinator.name()) + ", JetSelect pilots";
    run.summary.wall_seconds = wall;
    const std::string note = step_time_note(coordinator.step_seconds());
    if (!note.empty()) run.summary.notes.push_back(note);
    for (const CoordinationRecord& record : run.recording.coordination) {
        if (record.committed) continue;
        run.summary.notes.push_back(
            std::string("first rejected tick ") + std::to_string(record.tick) + ": " +
            flightweave::describe(record.status) + ", " + flightweave::describe(record.problem));
        break;
    }

    // What the brief asks of the JetSelect run on top of A01.
    run.execution = collect(logs);
    Execution& e = run.execution;
    e.tracking_tolerance = config.safety.tracking_tolerance;
    e.hold_allowance_factor = config.safety.hold_allowance_factor;
    const std::uint64_t invalid = e.status[static_cast<std::size_t>(js::Status::InvalidInput)];
    if (invalid > 0) {
        run.summary.failures.push_back(
            {"jetselect", "jetselect rejected its input on " + std::to_string(invalid) + " steps"});
    }
    if (e.main_thrust.value > 0.0) {
        run.summary.failures.push_back(
            {"jetselect", "the inhibited main engine of agent " + std::to_string(e.main_thrust.id) +
                              " produced " + text("%.6g", e.main_thrust.value) + " N"});
    }
    if (e.attitude_error.value > attitude_limit) {
        run.summary.failures.push_back(
            {"jetselect", "agent " + std::to_string(e.attitude_error.id) + " turned " +
                              text("%.4g", e.attitude_error.value) +
                              " rad away from the attitude it was to keep"});
    }
    if (e.steps + e.idle_ticks != e.ticks) {
        run.summary.failures.push_back(
            {"jetselect", "jetselect::step was not called exactly once per body per tick"});
    }
    // Assumption 2 of the design's safety argument is about these two; a run that breaks it
    // still stands or falls by its realised clearances, but it must say so.
    if (e.reference_error.value > e.tracking_tolerance) {
        run.summary.notes.push_back(
            "tracking error " + text("%.4f", e.reference_error.value) + " m (agent " +
            std::to_string(e.reference_error.id) + ") is above the tracking tolerance of " +
            text("%.3f", e.tracking_tolerance) + " m the library plans with");
    }
    if (e.station_error_ratio.value > e.hold_allowance_factor) {
        run.summary.notes.push_back(
            "a holding agent (" + std::to_string(e.station_error_ratio.id) + ") was " +
            text("%.3f", e.station_error_ratio.value) +
            " position tolerances from its point, outside the hold allowance of " +
            text("%.2f", e.hold_allowance_factor) + " the library certifies");
    }
    if (o.compare) compare_with_reference_host(scenario, run.recording, e);

    std::cout << "--- " << label << " ---\n" << format_summary(run.summary, o.per_agent);
    std::cout << "--- " << label << ": JetSelect execution ---\n"
              << format_execution(e, logs, o.per_agent);
    if (!o.trace_path.empty()) {
        TraceOptions trace;
        trace.only_agent = o.trace_agent;
        trace.every = o.trace_every;
        TraceStats stats;
        const std::string path = with_suffix(o.trace_path, suffix);
        if (write_trace_file(path, scenario, run.recording, run.clearance, trace, &stats)) {
            std::cout << "trace           " << path << " (" << stats.rows << " rows)\n";
        } else {
            std::cerr << "error: cannot write " << path << "\n";
            return false;
        }
    }
    std::cout << std::endl;
    return true;
}

void describe_drone(const fwjet::Drone& drone, const std::string& path) {
    const js::Ship& ship = drone.ship;
    const js::LayoutReport layout = js::analyze(ship);
    double weakest = flightweave::infinity;
    double strongest = 0;
    for (const js::AxisPair& axis : layout.linear_acceleration) {
        weakest = std::min({weakest, axis.positive, axis.negative});
        strongest = std::max({strongest, axis.positive, axis.negative});
    }
    std::printf("drone           %s: %.0f kg, centre of mass (%g, %g, %g) m from the body origin, "
                "%zu trim jets, %zu main (Availability::Disabled)\n",
                path.c_str(), ship.body.mass, ship.body.center_of_mass.x,
                ship.body.center_of_mass.y, ship.body.center_of_mass.z, drone.trim_count,
                drone.main_count);
    std::printf("authority       %d controllable axes; pure force along the body axes %.3f to "
                "%.3f m/s^2 (jetselect::analyze). Guidance caps are the scene's.\n",
                layout.controllable_axes, weakest, strongest);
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

    LoadResult loaded = load_scenario(o.scenario_path);
    if (!loaded.ok) {
        std::cerr << "error: " << o.scenario_path << ": " << loaded.error << "\n";
        return 2;
    }
    Scenario scenario = std::move(loaded.scenario);
    if (o.has_deadline) scenario = with_deadline(std::move(scenario), o.deadline);
    if (o.crossing && !scenario.has_intruder) {
        std::cerr << "error: the scenario has no optional crossing\n";
        return 2;
    }

    fwjet::DroneLoad hardware = fwjet::load_drone(o.hardware_path);
    if (!hardware.ok) {
        std::cerr << "error: " << o.hardware_path << ": " << hardware.error << "\n";
        return 2;
    }
    const bool diagnostic = o.thrust_factor != 1.0 || o.true_mass_factor != 1.0;
    if (o.thrust_factor != 1.0) {
        hardware.drone = fwjet::with_thrust_scaled(std::move(hardware.drone), o.thrust_factor);
    }
    if (o.true_mass_factor != 1.0) {
        hardware.drone =
            fwjet::with_true_mass_scaled(std::move(hardware.drone), o.true_mass_factor);
    }
    const std::shared_ptr<const fwjet::Drone> drone =
        std::make_shared<const fwjet::Drone>(std::move(hardware.drone));

    std::cout << "flightweave " << flightweave::version_major << "." << flightweave::version_minor
              << "." << flightweave::version_patch << ", reference host with JetSelect pilots; "
              << "jetselect " FLIGHTWEAVE_JETSELECT_BUILT_FROM "; compiler "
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
    describe_drone(*drone, o.hardware_path);
    if (diagnostic) {
        std::printf("NOTE: diagnostic drone (thrust caps x %g; real mass and inertia x %g, jetselect "
                    "told the nominal). This is not an acceptance run.\n",
                    o.thrust_factor, o.true_mass_factor);
    }
    std::cout << "\n";

    std::vector<Run> runs;
    InterceptAnalysis analysis;
    bool analysed = false;

    const auto add_run = [&](const Scenario& s, const std::string& label, const std::string& suffix) {
        runs.emplace_back();
        return execute(s, drone, o, label, suffix, runs.back());
    };

    if (!o.crossing) {
        if (!add_run(with_crossing(scenario, false), "run", "")) return 2;
    } else {
        // A01: the baseline first, without the crossing; it is kept, and it is what the
        // intruder is swept through to see whether the crossing run means anything. The
        // baseline is the JetSelect one: the paths these bodies fly when left alone.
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

    bool passed = true;
    for (const Run& run : runs) passed = passed && run.summary.passed();

    if (!o.summary_path.empty()) {
        std::ofstream file(o.summary_path);
        if (!file) {
            std::cerr << "error: cannot write " << o.summary_path << "\n";
            return 2;
        }
        file << "{\n\"passed\": " << (passed ? "true" : "false") << ",\n";
        file << "\"jetselect\": \"" FLIGHTWEAVE_JETSELECT_BUILT_FROM "\",\n";
        if (analysed) {
            char buffer[512];
            std::snprintf(buffer, sizeof(buffer),
                          "{\"required_gap_m\": %.6g, \"nominal_gap_m\": %.6g, \"nominal_agent\": "
                          "%llu, \"nominal_time_s\": %.6g, \"nominal_intercepts\": %s, "
                          "\"shift_found\": %s, \"shift_s\": %.9g, \"shifted_gap_m\": %.6g}",
                          analysis.required_gap, analysis.nominal.gap,
                          static_cast<unsigned long long>(analysis.nominal.first),
                          analysis.nominal.time, analysis.nominal_intercepts ? "true" : "false",
                          analysis.shift_found ? "true" : "false", analysis.shift,
                          analysis.shifted.gap);
            file << "\"intercept\": " << buffer << ",\n";
        }
        file << "\"runs\": [\n";
        for (std::size_t i = 0; i < runs.size(); ++i) {
            file << "{\"label\": \"" << runs[i].label << "\", \"summary\": "
                 << summary_json(runs[i].summary) << ", \"execution\": "
                 << execution_json(runs[i].execution) << "}" << (i + 1 < runs.size() ? "," : "")
                 << "\n";
        }
        file << "]\n}\n";
    }

    std::cout << "overall         " << (passed ? "PASS" : "FAIL") << " (" << runs.size() << " run"
              << (runs.size() == 1 ? "" : "s") << ")\n";
    return passed ? 0 : 1;
}
