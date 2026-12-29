// flightweave_benchmark: what one flightweave::step costs, on states a flight really reaches.
//
// Each case is a whole scenario flown by the reference host (60 Hz physics, 20 Hz
// coordination, reference pilots). Only the call to flightweave::step is timed: the clock is
// read immediately before and after it, inside the coordinator below, so snapshot building,
// pilots, physics, recording, the clearance check and all output are outside the figures.
//
// The same scenario is flown `--repeat` times. Runs are deterministic (the final state hashes
// are compared), so tick k does the same work every time; the reported time of tick k is the
// smallest of its repeats, which removes most of what other processes on the machine add.
// The largest single sample of any repeat is reported beside it.
//
// Heap allocations are counted by replacing the global operator new in this binary; a flag
// that is set only while step() runs says which of them happened inside it.
//
// The first repeat is recorded in full and judged by the host's own independent swept
// clearance checker and acceptance evaluation, so a fast run that is broken shows as such.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <new>
#include <span>
#include <sstream>
#include <string>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"
#include "flightweave_host/trace.h"
#include "scenarios.h"

// --- Allocation counting ---------------------------------------------------------------

namespace {

std::atomic<std::uint64_t> g_allocations{0};
std::atomic<std::uint64_t> g_allocations_in_step{0};
std::atomic<bool> g_in_step{false};

void* counted_allocate(std::size_t size, std::size_t alignment) noexcept {
    g_allocations.fetch_add(1, std::memory_order_relaxed);
    if (g_in_step.load(std::memory_order_relaxed)) {
        g_allocations_in_step.fetch_add(1, std::memory_order_relaxed);
    }
    if (size == 0) size = 1;
    if (alignment <= alignof(std::max_align_t)) return std::malloc(size);
    void* block = nullptr;
    if (posix_memalign(&block, alignment, size) != 0) return nullptr;
    return block;
}

void* counted_allocate_or_abort(std::size_t size, std::size_t alignment) noexcept {
    void* const block = counted_allocate(size, alignment);
    if (block == nullptr) {
        std::fputs("flightweave_benchmark: out of memory\n", stderr);
        std::abort();
    }
    return block;
}

}  // namespace

void* operator new(std::size_t size) { return counted_allocate_or_abort(size, 1); }
void* operator new[](std::size_t size) { return counted_allocate_or_abort(size, 1); }
void* operator new(std::size_t size, std::align_val_t alignment) {
    return counted_allocate_or_abort(size, static_cast<std::size_t>(alignment));
}
void* operator new[](std::size_t size, std::align_val_t alignment) {
    return counted_allocate_or_abort(size, static_cast<std::size_t>(alignment));
}
void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
    return counted_allocate(size, 1);
}
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
    return counted_allocate(size, 1);
}
void* operator new(std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    return counted_allocate(size, static_cast<std::size_t>(alignment));
}
void* operator new[](std::size_t size, std::align_val_t alignment,
                     const std::nothrow_t&) noexcept {
    return counted_allocate(size, static_cast<std::size_t>(alignment));
}
void operator delete(void* block) noexcept { std::free(block); }
void operator delete[](void* block) noexcept { std::free(block); }
void operator delete(void* block, std::size_t) noexcept { std::free(block); }
void operator delete[](void* block, std::size_t) noexcept { std::free(block); }
void operator delete(void* block, std::align_val_t) noexcept { std::free(block); }
void operator delete[](void* block, std::align_val_t) noexcept { std::free(block); }
void operator delete(void* block, std::size_t, std::align_val_t) noexcept { std::free(block); }
void operator delete[](void* block, std::size_t, std::align_val_t) noexcept { std::free(block); }
void operator delete(void* block, const std::nothrow_t&) noexcept { std::free(block); }
void operator delete[](void* block, const std::nothrow_t&) noexcept { std::free(block); }
void operator delete(void* block, std::align_val_t, const std::nothrow_t&) noexcept {
    std::free(block);
}
void operator delete[](void* block, std::align_val_t, const std::nothrow_t&) noexcept {
    std::free(block);
}

namespace {

using fwhost::Scenario;
using fwhost::Simulator;
using fwhost::Summary;

#ifndef FLIGHTWEAVE_BENCH_COMPILER
#define FLIGHTWEAVE_BENCH_COMPILER "unknown"
#endif
#ifndef FLIGHTWEAVE_BENCH_FLAGS
#define FLIGHTWEAVE_BENCH_FLAGS "unknown"
#endif
#ifndef FLIGHTWEAVE_BENCH_BUILD_TYPE
#define FLIGHTWEAVE_BENCH_BUILD_TYPE "unknown"
#endif

// --- The coordinator under the clock -----------------------------------------------------

struct TickSample {
    double seconds = 0;  // wall time of flightweave::step alone
    std::uint64_t allocations = 0;  // operator new calls while it ran
    bool committed = false;
    std::uint32_t pair_checks = 0;
    std::uint32_t candidates = 0;
    std::uint32_t guided = 0;
    std::uint32_t limited_by_body = 0;  // guided agents whose order names a limiting body
};

// flightweave::step with its storage, and nothing else between the two clock readings.
// Everything it needs is reserved in the constructor.
class TimedCoordinator final : public fwhost::Coordinator {
public:
    TimedCoordinator(const flightweave::Config& config, const flightweave::Limits& limits,
                     std::size_t expected_ticks)
        : config_(config),
          storage_(flightweave::workspace_bytes(limits)),
          previous_(std::make_unique<flightweave::Memory>()),
          next_(std::make_unique<flightweave::Memory>()),
          output_(limits.agents) {
        bound_ = workspace_.bind(storage_, limits);
        samples_.reserve(expected_ticks + 16);
    }

    const char* name() const override { return "flightweave::step (timed)"; }

    fwhost::TickOutput step(const flightweave::Snapshot& world) override {
        if (output_.size() < world.agents.size()) output_.resize(world.agents.size());
        fwhost::TickOutput out;
        const std::uint64_t allocations_before =
            g_allocations_in_step.load(std::memory_order_relaxed);
        g_in_step.store(true, std::memory_order_relaxed);
        const auto started = std::chrono::steady_clock::now();
        out.result = flightweave::step(world, config_, *previous_, *next_, workspace_, output_);
        const auto ended = std::chrono::steady_clock::now();
        g_in_step.store(false, std::memory_order_relaxed);

        TickSample sample;
        sample.seconds = std::chrono::duration<double>(ended - started).count();
        sample.allocations =
            g_allocations_in_step.load(std::memory_order_relaxed) - allocations_before;
        sample.committed = out.result.committed;
        sample.pair_checks = out.result.pair_checks;
        sample.candidates = out.result.candidates_evaluated;
        sample.guided = out.result.guided;
        out.committed = out.result.committed;
        if (out.committed) {
            std::swap(previous_, next_);
            const std::size_t count =
                std::min<std::size_t>(out.result.guidance_count, output_.size());
            out.orders = std::span<const flightweave::Guidance>(output_.data(), count);
            for (const flightweave::Guidance& g : out.orders) {
                const std::size_t status = static_cast<std::size_t>(g.status);
                if (status < status_counts_.size()) ++status_counts_[status];
                if (g.kind != flightweave::OrderKind::None &&
                    g.limiting_kind != flightweave::Entity::None) {
                    ++sample.limited_by_body;
                }
            }
        }
        samples_.push_back(sample);
        return out;
    }

    std::vector<std::byte> save() const override {
        std::vector<std::byte> bytes(sizeof(flightweave::Memory));
        std::memcpy(bytes.data(), previous_.get(), sizeof(flightweave::Memory));
        return bytes;
    }
    bool restore(std::span<const std::byte> state) override {
        if (state.size() != sizeof(flightweave::Memory)) return false;
        std::memcpy(previous_.get(), state.data(), sizeof(flightweave::Memory));
        return true;
    }
    std::uint64_t state_hash() const override { return flightweave::hash(*previous_); }

    bool bound() const { return bound_; }
    const std::vector<TickSample>& samples() const { return samples_; }
    const std::array<std::uint64_t, fwhost::status_count>& status_counts() const {
        return status_counts_;
    }

private:
    flightweave::Config config_;
    std::vector<std::byte> storage_;
    flightweave::Workspace workspace_;
    bool bound_ = false;
    std::unique_ptr<flightweave::Memory> previous_;
    std::unique_ptr<flightweave::Memory> next_;
    std::vector<flightweave::Guidance> output_;
    std::vector<TickSample> samples_;
    std::array<std::uint64_t, fwhost::status_count> status_counts_{};
};

// --- The process ----------------------------------------------------------------------

// kB from /proc/self/status, 0 when it cannot be read.
std::uint64_t status_kb(const char* key) {
    std::ifstream in("/proc/self/status");
    std::string line;
    const std::size_t n = std::strlen(key);
    while (std::getline(in, line)) {
        if (line.compare(0, n, key) == 0 && line.size() > n && line[n] == ':') {
            return std::strtoull(line.c_str() + n + 1, nullptr, 10);
        }
    }
    return 0;
}

// Restarts the peak-RSS watermark, so that each case reports its own. Returns false where
// the kernel does not allow it; the figure is then the peak of the process so far.
bool reset_peak_rss() {
    std::ofstream out("/proc/self/clear_refs");
    if (!out) return false;
    out << "5\n";
    out.flush();
    return static_cast<bool>(out);
}

std::string cpu_name() {
    std::ifstream in("/proc/cpuinfo");
    std::string line;
    while (std::getline(in, line)) {
        if (line.compare(0, 10, "model name") == 0) {
            const std::size_t colon = line.find(':');
            if (colon == std::string::npos) break;
            std::size_t first = colon + 1;
            while (first < line.size() && line[first] == ' ') ++first;
            return line.substr(first);
        }
    }
    return "unknown (no /proc/cpuinfo)";
}

std::string cpu_detail() {
    std::ifstream in("/proc/cpuinfo");
    std::string line;
    std::string mhz;
    std::string cache;
    unsigned processors = 0;
    const auto value = [](const std::string& text) {
        const std::size_t colon = text.find(':');
        if (colon == std::string::npos) return std::string();
        std::size_t first = colon + 1;
        while (first < text.size() && text[first] == ' ') ++first;
        return text.substr(first);
    };
    while (std::getline(in, line)) {
        if (line.compare(0, 9, "processor") == 0) ++processors;
        if (mhz.empty() && line.compare(0, 7, "cpu MHz") == 0) mhz = value(line);
        if (cache.empty() && line.compare(0, 10, "cache size") == 0) cache = value(line);
    }
    std::ostringstream out;
    out << processors << " logical processors, " << (mhz.empty() ? "?" : mhz) << " MHz, cache "
        << (cache.empty() ? "?" : cache);
    return out.str();
}

// --- One case ---------------------------------------------------------------------------

struct Options {
    std::vector<std::uint32_t> agents{30, 84, 256};
    bool sparse = true;
    bool crowded = true;
    unsigned repeat = 3;
    bool lean = false;     // no recording, no outcome check: the smallest host around step()
    bool verbose = false;  // print the host's full summary of the judged run
    std::string csv_prefix;
    std::string trace_prefix;
};

struct CaseResult {
    std::string name;
    std::string kind;
    std::uint32_t agents = 0;
    bool ran = false;
    std::string error;

    std::size_t ticks = 0;
    std::size_t rejected = 0;
    unsigned repeats = 0;
    bool deterministic = true;
    // ms, over the ticks of one run, each tick at the smallest of its repeats.
    double median = 0, p95 = 0, p99 = 0, max = 0, mean = 0;
    double first_tick = 0;      // ms; the tick with a fresh Memory
    double max_any_repeat = 0;  // ms, largest single sample of all repeats
    double p95_first_repeat = 0;  // ms, the first repeat on its own
    std::size_t worst_tick = 0;   // index of the slowest tick (smallest-of-repeats)
    double step_seconds = 0;      // s, sum over the first repeat
    double run_wall_seconds = 0;  // s, the first repeat's whole simulation loop

    std::uint64_t allocations_first_tick = 0;
    std::uint64_t allocations_steady = 0;  // every later tick, every repeat
    std::uint64_t allocations_process = 0;  // the whole first repeat, host included

    double mean_pair_checks = 0, max_pair_checks = 0;
    double mean_candidates = 0, max_candidates = 0;
    double limited_fraction = 0;  // guided agent-ticks whose order names a limiting body
    double limited_peak = 0;      // the largest such share of the guided agents in one tick
    std::size_t limited_peak_tick = 0;
    std::size_t limited_majority_ticks = 0;  // ticks in which more than half were limited

    std::size_t memory_bytes = 0;     // sizeof(Memory), one of the two
    std::size_t workspace_bytes = 0;  // workspace_bytes(limits)
    std::size_t output_bytes = 0;     // the Guidance array
    std::uint64_t peak_rss_kb = 0;
    bool peak_rss_is_case = false;  // the watermark was restarted for this case

    std::array<std::uint64_t, fwhost::status_count> status_counts{};
    double sim_time = 0;
    std::uint64_t state_hash = 0;
    bool judged = false;
    Summary summary;
    // One line per agent that did not arrive: where it ended and what its last order said.
    std::vector<std::string> stranded;
    std::string first_blocked;  // the first order with Status::Blocked, if any
};

const char* entity_name(flightweave::Entity kind) {
    switch (kind) {
        case flightweave::Entity::Agent: return "agent";
        case flightweave::Entity::Contact: return "contact";
        case flightweave::Entity::Group: return "group";
        case flightweave::Entity::None: return "nothing";
        default: return "entity";
    }
}

double percentile(const std::vector<double>& sorted, double q) {
    if (sorted.empty()) return 0.0;
    // Nearest rank: the smallest sample with at least q of the samples at or below it.
    const double rank = q * static_cast<double>(sorted.size());
    std::size_t k = static_cast<std::size_t>(rank);
    if (static_cast<double>(k) < rank) ++k;
    if (k == 0) k = 1;
    return sorted[std::min(k, sorted.size()) - 1];
}

CaseResult run_case(const std::string& kind, std::uint32_t agents, const Options& o) {
    CaseResult r;
    r.kind = kind;
    r.agents = agents;
    const Scenario scenario =
        kind == "sparse" ? fwbench::sparse_scene(agents) : fwbench::crowded_scene(agents);
    r.name = scenario.name;
    const flightweave::Limits limits = fwhost::scenario_limits(scenario);
    const flightweave::Config config = fwhost::scenario_config(scenario);
    r.memory_bytes = sizeof(flightweave::Memory);
    r.workspace_bytes = flightweave::workspace_bytes(limits);
    r.output_bytes = sizeof(flightweave::Guidance) * agents;
    r.peak_rss_is_case = reset_peak_rss();

    const std::size_t expected_ticks = static_cast<std::size_t>(
        fwhost::run_duration(scenario) * static_cast<double>(scenario.coordination_hz) + 1.0);

    std::vector<double> best;  // per tick, seconds
    std::vector<TickSample> first;
    fwhost::Recording recording;
    for (unsigned repeat = 0; repeat < o.repeat; ++repeat) {
        TimedCoordinator coordinator(config, limits, expected_ticks);
        if (!coordinator.bound()) {
            r.error = "the workspace did not bind (more agents than FLIGHTWEAVE_MAX_AGENTS?)";
            return r;
        }
        fwhost::SimOptions sim;
        sim.record = repeat == 0 && !o.lean;
        Simulator simulator(scenario, coordinator, sim);
        if (!simulator.valid()) {
            r.error = simulator.error();
            return r;
        }
        const std::uint64_t allocations_before = g_allocations.load(std::memory_order_relaxed);
        const auto started = std::chrono::steady_clock::now();
        simulator.run();
        const double wall =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        const std::vector<TickSample>& samples = coordinator.samples();

        for (std::size_t k = 0; k < samples.size(); ++k) {
            r.max_any_repeat = std::max(r.max_any_repeat, samples[k].seconds * 1e3);
            if (k == 0) {
                if (repeat == 0) r.allocations_first_tick = samples[k].allocations;
            } else {
                r.allocations_steady += samples[k].allocations;
            }
        }
        if (repeat == 0) {
            first = samples;
            best.resize(samples.size());
            for (std::size_t k = 0; k < samples.size(); ++k) best[k] = samples[k].seconds;
            r.run_wall_seconds = wall;
            r.allocations_process = g_allocations.load(std::memory_order_relaxed) - allocations_before;
            r.status_counts = coordinator.status_counts();
            r.sim_time = simulator.time();
            r.state_hash = simulator.state_hash();
            if (sim.record) recording = simulator.recording();
        } else {
            if (samples.size() != best.size() || simulator.state_hash() != r.state_hash) {
                r.deterministic = false;
            }
            for (std::size_t k = 0; k < std::min(samples.size(), best.size()); ++k) {
                best[k] = std::min(best[k], samples[k].seconds);
            }
        }
        ++r.repeats;
    }
    // Everything the timed loop held is still resident here; the judging below adds only
    // host-side memory, so the watermark is read first.
    r.peak_rss_kb = status_kb("VmHWM");

    r.ticks = first.size();
    if (r.ticks == 0) {
        r.error = "the scenario ran no coordination tick";
        return r;
    }
    double pair_sum = 0, candidate_sum = 0, guided_sum = 0, limited_sum = 0;
    std::vector<double> first_sorted;
    first_sorted.reserve(first.size());
    for (std::size_t k = 0; k < first.size(); ++k) {
        const TickSample& s = first[k];
        if (!s.committed) ++r.rejected;
        r.step_seconds += s.seconds;
        pair_sum += s.pair_checks;
        candidate_sum += s.candidates;
        guided_sum += s.guided;
        limited_sum += s.limited_by_body;
        if (s.guided > 0) {
            const double share = static_cast<double>(s.limited_by_body) / s.guided;
            if (share > r.limited_peak) {
                r.limited_peak = share;
                r.limited_peak_tick = k;
            }
            if (2 * s.limited_by_body > s.guided) ++r.limited_majority_ticks;
        }
        r.max_pair_checks = std::max<double>(r.max_pair_checks, s.pair_checks);
        r.max_candidates = std::max<double>(r.max_candidates, s.candidates);
        first_sorted.push_back(s.seconds * 1e3);
        r.mean += best[k] * 1e3;
        if (best[k] > best[r.worst_tick]) r.worst_tick = k;
    }
    const double n = static_cast<double>(r.ticks);
    r.mean /= n;
    r.mean_pair_checks = pair_sum / n;
    r.mean_candidates = candidate_sum / n;
    r.limited_fraction = guided_sum > 0 ? limited_sum / guided_sum : 0.0;
    r.first_tick = best.front() * 1e3;
    std::vector<double> sorted(best);
    for (double& v : sorted) v *= 1e3;
    std::sort(sorted.begin(), sorted.end());
    std::sort(first_sorted.begin(), first_sorted.end());
    r.median = percentile(sorted, 0.50);
    r.p95 = percentile(sorted, 0.95);
    r.p99 = percentile(sorted, 0.99);
    r.max = sorted.back();
    r.p95_first_repeat = percentile(first_sorted, 0.95);

    if (!o.csv_prefix.empty()) {
        const std::string path = o.csv_prefix + scenario.name + ".csv";
        std::ofstream csv(path);
        csv << "tick,time_s,step_ms,step_ms_first_repeat,pair_checks,candidates,guided,"
               "limited_by_body,committed\n";
        char line[200];
        for (std::size_t k = 0; k < first.size(); ++k) {
            std::snprintf(line, sizeof(line), "%zu,%.2f,%.6f,%.6f,%u,%u,%u,%u,%d\n", k,
                          static_cast<double>(k) / scenario.coordination_hz, best[k] * 1e3,
                          first[k].seconds * 1e3, first[k].pair_checks, first[k].candidates,
                          first[k].guided, first[k].limited_by_body, first[k].committed ? 1 : 0);
            csv << line;
        }
        if (!csv) std::fprintf(stderr, "warning: could not write %s\n", path.c_str());
    }

    if (!o.lean) {
        fwhost::ClearanceOptions clearance_options;
        clearance_options.keep_per_agent = false;
        const fwhost::ClearanceReport clearance =
            fwhost::check_clearance(scenario, recording, clearance_options);
        r.summary = fwhost::evaluate(scenario, recording, clearance);
        r.summary.coordinator = "flightweave::step (timed)";
        r.summary.wall_seconds = r.run_wall_seconds;
        r.judged = true;

        const fwhost::CoordinationRecord* last =
            recording.coordination.empty() ? nullptr : &recording.coordination.back();
        for (std::size_t i = 0; i < r.summary.agents.size(); ++i) {
            const fwhost::AgentOutcome& a = r.summary.agents[i];
            if (!a.controlled || a.arrived || recording.frames.empty()) continue;
            const fwhost::AgentSample& at = recording.frames.back().agents[i];
            char text[320];
            int used = std::snprintf(text, sizeof(text),
                                  "agent %u ended at (%.2f, %.2f, %.2f), %.3f m from its finish, "
                                  "%.3f m/s",
                                  static_cast<unsigned>(a.id), at.position.x, at.position.y,
                                  at.position.z, a.final_distance, a.final_speed);
            if (last != nullptr && i < last->orders.size() && used > 0 &&
                static_cast<std::size_t>(used) < sizeof(text)) {
                const fwhost::OrderRecord& order = last->orders[i];
                std::snprintf(text + used, sizeof(text) - static_cast<std::size_t>(used),
                              "; last order: status %s, reason %s, phase %s, limited by %s %u; "
                              "blocked %.2f s, waiting %.2f s in all",
                              flightweave::describe(order.status),
                              flightweave::describe(order.reason),
                              flightweave::describe(order.phase),
                              entity_name(order.limiting_kind),
                              static_cast<unsigned>(order.limiting_id), a.blocked_time,
                              a.waiting_time);
            }
            r.stranded.emplace_back(text);
        }
        for (const fwhost::CoordinationRecord& c : recording.coordination) {
            for (std::size_t i = 0; i < c.orders.size() && r.first_blocked.empty(); ++i) {
                if (!c.orders[i].fresh || c.orders[i].status != flightweave::Status::Blocked) {
                    continue;
                }
                char text[160];
                std::snprintf(text, sizeof(text), "agent %u at %.2f s (reason %s, limited by %s %u)",
                              static_cast<unsigned>(recording.ids[i]),
                              static_cast<double>(c.physics_tick) / recording.physics_hz,
                              flightweave::describe(c.orders[i].reason),
                              entity_name(c.orders[i].limiting_kind),
                              static_cast<unsigned>(c.orders[i].limiting_id));
                r.first_blocked = text;
            }
            if (!r.first_blocked.empty()) break;
        }
        if (!o.trace_prefix.empty()) {
            // Ten rows a second are enough to draw; the clearance figures above come from
            // every physics tick regardless.
            fwhost::ClearanceOptions per_agent;
            const fwhost::ClearanceReport detailed =
                fwhost::check_clearance(scenario, recording, per_agent);
            fwhost::TraceOptions trace;
            trace.every = static_cast<std::uint32_t>(std::max(1, scenario.physics_hz / 10));
            const std::string path = o.trace_prefix + scenario.name + ".csv";
            if (!fwhost::write_trace_file(path, scenario, recording, detailed, trace)) {
                std::fprintf(stderr, "warning: could not write %s\n", path.c_str());
            }
        }
    }
    r.ran = true;
    return r;
}

// --- Output -----------------------------------------------------------------------------

std::string status_text(const std::array<std::uint64_t, fwhost::status_count>& counts) {
    std::ostringstream out;
    bool any = false;
    for (std::size_t i = 0; i < counts.size(); ++i) {
        if (counts[i] == 0) continue;
        if (any) out << ", ";
        out << flightweave::describe(static_cast<flightweave::Status>(i)) << " " << counts[i];
        any = true;
    }
    return any ? out.str() : "none";
}

std::string gap_text(const fwhost::GapRecord& gap) {
    if (gap.other_kind == fwhost::BodyKind::None) return "none";
    char text[160];
    std::snprintf(text, sizeof(text), "%.3f m (agent %u, %s %u, t=%.2f s)", gap.gap,
                  static_cast<unsigned>(gap.first), fwhost::describe(gap.other_kind),
                  static_cast<unsigned>(gap.other), gap.time);
    return text;
}

void print_case(const CaseResult& r, const Options& o) {
    std::printf("\n=== %s ===\n", r.name.c_str());
    if (!r.ran) {
        std::printf("NOT RUN: %s\n", r.error.c_str());
        return;
    }
    std::printf("ticks            %zu coordination ticks (%.2f s simulated), %zu rejected, "
                "%u repeat%s, %s\n",
                r.ticks, r.sim_time, r.rejected, r.repeats, r.repeats == 1 ? "" : "s",
                r.repeats < 2 ? "determinism not checked"
                              : r.deterministic ? "repeats identical (state hash)"
                                                : "REPEATS DIFFER");
    std::printf("step() time      median %.3f ms, p95 %.3f ms, p99 %.3f ms, max %.3f ms "
                "(tick %zu), mean %.3f ms\n",
                r.median, r.p95, r.p99, r.max, r.worst_tick, r.mean);
    std::printf("                 first tick %.3f ms; largest single sample of any repeat %.3f ms; "
                "p95 of the first repeat alone %.3f ms\n",
                r.first_tick, r.max_any_repeat, r.p95_first_repeat);
    std::printf("share of the run step() %.2f s of %.2f s wall for the whole simulation loop "
                "(%.0f %%)\n",
                r.step_seconds, r.run_wall_seconds,
                r.run_wall_seconds > 0 ? 100.0 * r.step_seconds / r.run_wall_seconds : 0.0);
    std::printf("allocations      inside step(): %llu on the first tick, %llu on all later ticks "
                "of all repeats; %llu in the whole first run, host included\n",
                static_cast<unsigned long long>(r.allocations_first_tick),
                static_cast<unsigned long long>(r.allocations_steady),
                static_cast<unsigned long long>(r.allocations_process));
    std::printf("work             pair checks per tick: mean %.0f, max %.0f; candidates per tick: "
                "mean %.0f, max %.0f\n",
                r.mean_pair_checks, r.max_pair_checks, r.mean_candidates, r.max_candidates);
    std::printf("contention       %.1f %% of guided agent-ticks name a limiting body; at most "
                "%.1f %% of the agents in one tick (tick %zu); more than half of them in %zu "
                "ticks\n",
                100.0 * r.limited_fraction, 100.0 * r.limited_peak, r.limited_peak_tick,
                r.limited_majority_ticks);
    std::printf("memory           Workspace %zu bytes, Memory %zu bytes each (previous and next), "
                "orders %zu bytes: %zu bytes in all; peak RSS %llu kB (%s)\n",
                r.workspace_bytes, r.memory_bytes, r.output_bytes,
                r.workspace_bytes + 2 * r.memory_bytes + r.output_bytes,
                static_cast<unsigned long long>(r.peak_rss_kb),
                r.peak_rss_is_case ? (o.lean ? "this case, nothing recorded"
                                             : "this case, with the host's full recording")
                                   : "of the process so far");
    std::printf("statuses         %s (agent-ticks)\n", status_text(r.status_counts).c_str());
    if (!r.judged) {
        std::printf("outcome          not judged (--lean); state hash %016llx\n",
                    static_cast<unsigned long long>(r.state_hash));
        return;
    }
    const Summary& s = r.summary;
    std::printf("outcome          %s: arrived %u of %u", s.passed() ? "PASS" : "FAIL", s.arrived,
                s.controlled);
    if (s.controlled > 0 && s.arrived == s.controlled) {
        std::printf(", last at %.2f s", s.arrival_time);
    }
    std::printf("; min swept gap %s, required %.2f m\n", gap_text(s.min_gap).c_str(),
                s.required_gap);
    std::printf("                 agent-agent %s; obstacle %s\n",
                gap_text(s.min_gap_agents).c_str(), gap_text(s.min_gap_obstacle).c_str());
    std::printf("                 blocked %.2f agent-s, waiting %.2f agent-s, host assist asked on "
                "%llu agent-ticks, peak speed %.3f m/s, peak acceleration %.4f m/s^2; state hash "
                "%016llx\n",
                s.blocked_time, s.waiting_time,
                static_cast<unsigned long long>(s.host_assist_ticks), s.peak_speed,
                s.peak_acceleration, static_cast<unsigned long long>(r.state_hash));
    std::size_t shown = 0;
    for (const fwhost::Failure& f : s.failures) {
        if (shown++ == 8) {
            std::printf("  ... and %zu more failures\n", s.failures.size() - 8);
            break;
        }
        std::printf("  FAILED %s: %s\n", f.check.c_str(), f.detail.c_str());
    }
    if (!r.first_blocked.empty()) {
        std::printf("  first Blocked order: %s\n", r.first_blocked.c_str());
    }
    for (const std::string& line : r.stranded) std::printf("  STRANDED %s\n", line.c_str());
    for (const std::string& note : s.notes) std::printf("  note: %s\n", note.c_str());
    if (o.verbose) std::printf("%s", fwhost::format_summary(s).c_str());
}

void print_tables(const std::vector<CaseResult>& results, const Options& o) {
    std::printf("\n## Tables (markdown)\n\n");
    std::printf("| case | agents | ticks | median ms | p95 ms | p99 ms | max ms | mean ms | "
                "largest sample, any repeat ms | allocations in step(), steady state | "
                "pair checks / tick mean (max) | candidates / tick mean (max) | limited agents, "
                "whole run (peak tick) |\n");
    std::printf("|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n");
    for (const CaseResult& r : results) {
        if (!r.ran) continue;
        std::printf("| %s | %u | %zu | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f | %llu | %.0f (%.0f) | "
                    "%.0f (%.0f) | %.1f %% (%.1f %%) |\n",
                    r.kind.c_str(), r.agents, r.ticks, r.median, r.p95, r.p99, r.max, r.mean,
                    r.max_any_repeat, static_cast<unsigned long long>(r.allocations_steady),
                    r.mean_pair_checks, r.max_pair_checks, r.mean_candidates, r.max_candidates,
                    100.0 * r.limited_fraction, 100.0 * r.limited_peak);
    }
    std::printf("\n| case | agents | Workspace bytes | Memory bytes (x2) | orders bytes | "
                "core total bytes | peak RSS kB |\n");
    std::printf("|---|---:|---:|---:|---:|---:|---:|\n");
    for (const CaseResult& r : results) {
        if (!r.ran) continue;
        std::printf("| %s | %u | %zu | %zu | %zu | %zu | %llu%s |\n", r.kind.c_str(), r.agents,
                    r.workspace_bytes, r.memory_bytes, r.output_bytes,
                    r.workspace_bytes + 2 * r.memory_bytes + r.output_bytes,
                    static_cast<unsigned long long>(r.peak_rss_kb),
                    r.peak_rss_is_case ? "" : " (process so far)");
    }
    if (o.lean) return;
    std::printf("\n| case | agents | result | arrived | simulated s | min swept gap m | between | "
                "rejected ticks | blocked agent-s | waiting agent-s | statuses (agent-ticks) |\n");
    std::printf("|---|---:|---|---:|---:|---:|---|---:|---:|---:|---|\n");
    for (const CaseResult& r : results) {
        if (!r.ran || !r.judged) continue;
        const Summary& s = r.summary;
        char between[96];
        std::snprintf(between, sizeof(between), "%u and %s %u at %.2f s",
                      static_cast<unsigned>(s.min_gap.first),
                      fwhost::describe(s.min_gap.other_kind),
                      static_cast<unsigned>(s.min_gap.other), s.min_gap.time);
        std::printf("| %s | %u | %s | %u / %u | %.2f | %.3f | %s | %zu | %.2f | %.2f | %s |\n",
                    r.kind.c_str(), r.agents, s.passed() ? "pass" : "FAIL", s.arrived,
                    s.controlled, r.sim_time, s.min_gap.gap, between, r.rejected, s.blocked_time,
                    s.waiting_time, status_text(r.status_counts).c_str());
    }
}

void usage() {
    std::printf(
        "flightweave_benchmark [options]\n"
        "  Times flightweave::step alone over whole scenarios flown by the reference host.\n"
        "  --agents N[,N...]   agent counts (default 30,84,256; at most FLIGHTWEAVE_MAX_AGENTS)\n"
        "  --case NAME         sparse, crowded or all (default all)\n"
        "  --repeat R          fly each scenario R times, report each tick at its fastest (default 3)\n"
        "  --lean              record nothing and judge nothing: peak RSS of a minimal host\n"
        "  --csv PREFIX        write PREFIX<scenario>.csv with the per-tick samples\n"
        "  --trace PREFIX      write PREFIX<scenario>.csv, the judged run as a host trace at 10 Hz\n"
        "                      (for tools/plot_trace.py)\n"
        "  --verbose           print the host's full summary of each judged run\n"
        "  --help\n"
        "Exit status: 0 when every case ran with no rejected tick, no allocation inside step()\n"
        "after the first tick and identical repeats; 1 otherwise; 2 for a bad command line.\n"
        "Acceptance failures of a scenario are reported, and do not change the exit status.\n");
}

bool parse(int argc, char** argv, Options& o) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        const auto value = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
        if (arg == "--help" || arg == "-h") {
            usage();
            std::exit(0);
        } else if (arg == "--agents") {
            const char* v = value();
            if (v == nullptr) return false;
            o.agents.clear();
            std::stringstream list(v);
            std::string item;
            while (std::getline(list, item, ',')) {
                const unsigned long n = std::strtoul(item.c_str(), nullptr, 10);
                if (n == 0 || n > flightweave::max_agents) return false;
                o.agents.push_back(static_cast<std::uint32_t>(n));
            }
            if (o.agents.empty()) return false;
        } else if (arg == "--case") {
            const char* v = value();
            if (v == nullptr) return false;
            const std::string name = v;
            if (name != "sparse" && name != "crowded" && name != "all") return false;
            o.sparse = name != "crowded";
            o.crowded = name != "sparse";
        } else if (arg == "--repeat") {
            const char* v = value();
            if (v == nullptr) return false;
            const unsigned long n = std::strtoul(v, nullptr, 10);
            if (n == 0 || n > 100) return false;
            o.repeat = static_cast<unsigned>(n);
        } else if (arg == "--csv") {
            const char* v = value();
            if (v == nullptr) return false;
            o.csv_prefix = v;
        } else if (arg == "--trace") {
            const char* v = value();
            if (v == nullptr) return false;
            o.trace_prefix = v;
        } else if (arg == "--lean") {
            o.lean = true;
        } else if (arg == "--verbose") {
            o.verbose = true;
        } else {
            return false;
        }
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    Options o;
    if (!parse(argc, argv, o)) {
        usage();
        return 2;
    }
    std::printf("flightweave_benchmark, flightweave %d.%d.%d\n", flightweave::version_major,
                flightweave::version_minor, flightweave::version_patch);
    std::printf("CPU              %s (%s)\n", cpu_name().c_str(), cpu_detail().c_str());
    std::printf("compiler         %s\n", FLIGHTWEAVE_BENCH_COMPILER);
    std::printf("build            %s; flags: %s\n", FLIGHTWEAVE_BENCH_BUILD_TYPE,
                FLIGHTWEAVE_BENCH_FLAGS);
    std::printf("capacity         FLIGHTWEAVE_MAX_AGENTS %zu, FLIGHTWEAVE_MAX_GROUPS %zu, "
                "sizeof(Memory) %zu bytes\n",
                flightweave::max_agents, flightweave::max_groups, sizeof(flightweave::Memory));
    std::printf("method           one thread; 60 Hz physics, 20 Hz coordination; each tick's time "
                "is the smallest of %u repeat%s; percentiles by nearest rank\n",
                o.repeat, o.repeat == 1 ? "" : "s");

    std::vector<CaseResult> results;
    bool ok = true;
    for (const char* kind : {"sparse", "crowded"}) {
        if ((std::strcmp(kind, "sparse") == 0 && !o.sparse) ||
            (std::strcmp(kind, "crowded") == 0 && !o.crowded)) {
            continue;
        }
        for (const std::uint32_t agents : o.agents) {
            results.push_back(run_case(kind, agents, o));
            const CaseResult& r = results.back();
            print_case(r, o);
            std::fflush(stdout);
            if (!r.ran || r.rejected != 0 || r.allocations_steady != 0 || !r.deterministic) {
                ok = false;
            }
        }
    }
    print_tables(results, o);
    std::printf("\n%s\n", ok ? "benchmark invariants hold (no rejected tick, no steady-state "
                               "allocation inside step(), repeats identical)"
                             : "BENCHMARK INVARIANT BROKEN: see the cases above");
    return ok ? 0 : 1;
}
