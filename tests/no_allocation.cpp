// No heap allocation inside flightweave::step (brief: "Keep the steady-state coordination
// path free of per-agent heap allocation"; design section 6: "Allocation. None, anywhere in
// the core").
//
// This program replaces the global operator new and operator delete, which is why it is its
// own executable and not part of flightweave_tests. Every allocation made while a
// flightweave::step call is on the stack is counted. It then flies fixtures/school.json with
// the crossing intruder on the reference host (the 30-drone scene: start from rest, detour,
// the intruder's passage, arrival and hold) and fails if step() allocated or freed anything,
// on the first tick or on any later one. After it B01, B02 and a docking crowd, with assign().
//
// The host around step() allocates freely (snapshots, recordings); only the time inside
// step() is watched. The counter is shown to work first: an allocation made on purpose
// inside the watched region must be seen, or the program fails.
#if defined(_MSC_VER)
#include <malloc.h>
#endif
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <new>
#include <span>
#include <string>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/docking.h"
#include "flightweave_host/docking_scenes.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"

namespace {

// Plain globals: the replaced operators must not allocate, lock or throw. The run is
// single-threaded.
bool g_watching = false;
std::uint64_t g_allocations = 0;
std::uint64_t g_frees = 0;
std::uint64_t g_bytes = 0;

void count_allocation(std::size_t size) noexcept {
    if (g_watching) {
        ++g_allocations;
        g_bytes += size;
    }
}

void count_free() noexcept {
    if (g_watching) {
        ++g_frees;
    }
}

void* counted_allocate(std::size_t size) noexcept {
    count_allocation(size);
    return std::malloc(size == 0 ? 1 : size);
}

void counted_free(void* pointer) noexcept {
    if (pointer == nullptr) {
        return;
    }
    count_free();
    std::free(pointer);
}

// The forms of new that name an alignment have their own forms of delete, so their memory
// may come from a different allocator: MSVC's runtime has no aligned_alloc, and what its
// _aligned_malloc returns must go to _aligned_free.
void* counted_allocate_aligned(std::size_t size, std::size_t alignment) noexcept {
    count_allocation(size);
    if (size == 0) {
        size = 1;
    }
#if defined(_MSC_VER)
    return _aligned_malloc(size, alignment);
#else
    if (alignment < alignof(void*)) {
        alignment = alignof(void*);
    }
    // aligned_alloc wants a size that is a multiple of the alignment.
    const std::size_t rounded = (size + alignment - 1) / alignment * alignment;
    return std::aligned_alloc(alignment, rounded);
#endif
}

void counted_free_aligned(void* pointer) noexcept {
    if (pointer == nullptr) {
        return;
    }
    count_free();
#if defined(_MSC_VER)
    _aligned_free(pointer);
#else
    std::free(pointer);
#endif
}

}  // namespace

// Every replaceable form. The throwing ones abort instead: this program is built to find
// allocations, not to survive running out of memory.
void* operator new(std::size_t size) {
    void* const p = counted_allocate(size);
    if (p == nullptr) {
        std::abort();
    }
    return p;
}
void* operator new[](std::size_t size) {
    void* const p = counted_allocate(size);
    if (p == nullptr) {
        std::abort();
    }
    return p;
}
void* operator new(std::size_t size, std::align_val_t alignment) {
    void* const p = counted_allocate_aligned(size, static_cast<std::size_t>(alignment));
    if (p == nullptr) {
        std::abort();
    }
    return p;
}
void* operator new[](std::size_t size, std::align_val_t alignment) {
    void* const p = counted_allocate_aligned(size, static_cast<std::size_t>(alignment));
    if (p == nullptr) {
        std::abort();
    }
    return p;
}
void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
    return counted_allocate(size);
}
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
    return counted_allocate(size);
}
void* operator new(std::size_t size, std::align_val_t alignment, const std::nothrow_t&) noexcept {
    return counted_allocate_aligned(size, static_cast<std::size_t>(alignment));
}
void* operator new[](std::size_t size, std::align_val_t alignment,
                     const std::nothrow_t&) noexcept {
    return counted_allocate_aligned(size, static_cast<std::size_t>(alignment));
}
void operator delete(void* p) noexcept { counted_free(p); }
void operator delete[](void* p) noexcept { counted_free(p); }
void operator delete(void* p, std::size_t) noexcept { counted_free(p); }
void operator delete[](void* p, std::size_t) noexcept { counted_free(p); }
void operator delete(void* p, std::align_val_t) noexcept { counted_free_aligned(p); }
void operator delete[](void* p, std::align_val_t) noexcept { counted_free_aligned(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept {
    counted_free_aligned(p);
}
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept {
    counted_free_aligned(p);
}
void operator delete(void* p, const std::nothrow_t&) noexcept { counted_free(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { counted_free(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept {
    counted_free_aligned(p);
}
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept {
    counted_free_aligned(p);
}

namespace {

using flightweave::Guidance;
using flightweave::Memory;

struct Watch {
    Watch() { g_watching = true; }
    ~Watch() { g_watching = false; }
};

// flightweave::step with its storage, and nothing else inside the watched region.
class WatchedCoordinator final : public fwhost::Coordinator {
public:
    WatchedCoordinator(const flightweave::Config& config, const flightweave::Limits& limits,
                       bool debug)
        : config_(config),
          storage_(flightweave::workspace_bytes(limits)),
          previous_(std::make_unique<Memory>()),
          next_(std::make_unique<Memory>()),
          output_(limits.agents),
          sink_(debug ? limits.agents : 0) {
        bound_ = workspace_.bind(storage_, limits);
        if (debug) {
            workspace_.set_debug_sink(sink_);
        }
    }

    const char* name() const override { return "flightweave::step, allocations watched"; }

    fwhost::TickOutput step(const flightweave::Snapshot& world) override {
        // Everything step() needs is in place before the watch begins.
        if (output_.size() < world.agents.size()) {
            output_.resize(world.agents.size());
        }
        fwhost::TickOutput out;
        const std::uint64_t before = g_allocations + g_frees;
        {
            const Watch watch;
            out.result = flightweave::step(world, config_, *previous_, *next_, workspace_, output_);
        }
        ++calls_;
        if (g_allocations + g_frees != before) {
            ++calls_that_allocated_;
            if (first_offender_ == 0) {
                first_offender_ = calls_;
            }
        }
        out.committed = out.result.committed;
        if (out.committed) {
            ++committed_;
            std::swap(previous_, next_);
            out.orders = std::span<const Guidance>(output_.data(), out.result.guidance_count);
        }
        return out;
    }

    const Memory& memory() const { return *previous_; }

    std::vector<std::byte> save() const override { return {}; }
    bool restore(std::span<const std::byte>) override { return false; }
    std::uint64_t state_hash() const override { return flightweave::hash(*previous_); }

    bool bound() const { return bound_; }
    std::uint64_t calls() const { return calls_; }
    std::uint64_t committed() const { return committed_; }
    std::uint64_t calls_that_allocated() const { return calls_that_allocated_; }
    std::uint64_t first_offender() const { return first_offender_; }

private:
    flightweave::Config config_;
    std::vector<std::byte> storage_;
    flightweave::Workspace workspace_;
    std::unique_ptr<Memory> previous_;
    std::unique_ptr<Memory> next_;
    std::vector<Guidance> output_;
    std::vector<flightweave::AgentDebug> sink_;
    bool bound_ = false;
    std::uint64_t calls_ = 0;
    std::uint64_t committed_ = 0;
    std::uint64_t calls_that_allocated_ = 0;
    std::uint64_t first_offender_ = 0;
};

// One watched flight. Returns the number of failures it found.
int fly(const fwhost::Scenario& scenario, bool debug, const char* label) {
    g_allocations = 0;
    g_frees = 0;
    g_bytes = 0;
    WatchedCoordinator coordinator(fwhost::scenario_config(scenario),
                                   fwhost::scenario_limits(scenario), debug);
    if (!coordinator.bound()) {
        std::printf("%s: FAIL, the workspace did not bind\n", label);
        return 1;
    }
    fwhost::Simulator simulator(scenario, coordinator);
    if (!simulator.valid()) {
        std::printf("%s: FAIL, %s\n", label, simulator.error().c_str());
        return 1;
    }
    simulator.run();
    const fwhost::Summary summary =
            fwhost::evaluate(scenario, simulator.recording(),
                             fwhost::check_clearance(scenario, simulator.recording()));

    int failures = 0;
    std::printf("%s: %llu step() calls (%llu committed), %llu allocations, %llu frees, "
                "%llu bytes inside step(); %u of %u arrived, flight %s\n",
                label, static_cast<unsigned long long>(coordinator.calls()),
                static_cast<unsigned long long>(coordinator.committed()),
                static_cast<unsigned long long>(g_allocations),
                static_cast<unsigned long long>(g_frees),
                static_cast<unsigned long long>(g_bytes), summary.arrived, summary.controlled,
                summary.passed() ? "passed" : "FAILED");
    if (g_allocations != 0 || g_frees != 0) {
        std::printf("%s: FAIL, step() touched the heap in %llu call(s), first in call %llu\n",
                    label, static_cast<unsigned long long>(coordinator.calls_that_allocated()),
                    static_cast<unsigned long long>(coordinator.first_offender()));
        ++failures;
    }
    // "Several hundred steady-state calls": the flight must really have been flown.
    if (coordinator.committed() < 500 || coordinator.committed() != coordinator.calls()) {
        std::printf("%s: FAIL, expected at least 500 step() calls, all committed\n", label);
        ++failures;
    }
    if (!summary.passed()) {
        std::printf("%s: FAIL, the flight itself did not pass its acceptance checks\n", label);
        ++failures;
    }
    return failures;
}

// Release B: step() with sockets, and assign() on every tenth tick with the Memory that goes with
// it. What is asserted here is the heap; how the flight goes is judged by the docking scenes.
int fly_docking(fwhost::DockingScene scene, const char* label) {
    g_allocations = 0;
    g_frees = 0;
    g_bytes = 0;
    WatchedCoordinator coordinator(scene.config, fwhost::docking_limits(scene), true);
    if (!coordinator.bound()) {
        std::printf("%s: FAIL, the workspace did not bind\n", label);
        return 1;
    }
    std::uint64_t matched = 0;
    std::uint64_t approaching = 0;
    const auto watch = scene.watch;
    scene.watch = [&](fwhost::DockingSim& sim) {
        if (watch) {
            watch(sim);
        }
        for (const fwhost::DroneSpec& d : sim.scene().drones) {
            approaching += sim.order(d.agent.id).kind == flightweave::OrderKind::Approach;
        }
        if (sim.coordination_tick() % 10 != 0) {
            return;
        }
        fwhost::DockingBuffers world;
        sim.describe_world(world);
        const flightweave::Snapshot& snapshot = world.base.snapshot;
        std::vector<std::byte> scratch(flightweave::assign_bytes(
                static_cast<std::uint32_t>(snapshot.agents.size()),
                static_cast<std::uint32_t>(snapshot.sockets.size())));
        std::vector<flightweave::Match> matches(snapshot.agents.size());
        std::vector<flightweave::Seat> seats(snapshot.sockets.size());
        const Watch watched;
        matched += flightweave::assign(snapshot, sim.scene().config, coordinator.memory(), {},
                                       scratch, matches, seats)
                           .match_count;
    };
    fwhost::DockingSim sim(scene, &coordinator);
    sim.run();
    std::printf("%s: %llu step() calls (%llu committed), %llu Approach orders, %llu matches of "
                "assign(), %llu allocations, %llu frees, %llu bytes\n",
                label, static_cast<unsigned long long>(coordinator.calls()),
                static_cast<unsigned long long>(coordinator.committed()),
                static_cast<unsigned long long>(approaching),
                static_cast<unsigned long long>(matched),
                static_cast<unsigned long long>(g_allocations),
                static_cast<unsigned long long>(g_frees),
                static_cast<unsigned long long>(g_bytes));
    int failures = 0;
    if (g_allocations != 0 || g_frees != 0) {
        std::printf("%s: FAIL, the library touched the heap\n", label);
        ++failures;
    }
    // It must really have docked, and matched.
    if (coordinator.committed() < 500 || coordinator.committed() != coordinator.calls() ||
        approaching < 100 || matched == 0) {
        std::printf("%s: FAIL, too little was flown for this to mean anything\n", label);
        ++failures;
    }
    return failures;
}

}  // namespace

int main(int argc, char** argv) {
    const std::string path = argc > 1 ? argv[1] : FLIGHTWEAVE_FIXTURE_DIR "/school.json";

    // The counter must see an allocation made inside the watched region, and its release;
    // and nothing outside it. (Direct calls of the operators: a compiler may remove a
    // new-expression it can pair with its delete, never a call.)
    {
        const std::uint64_t allocations = g_allocations;
        const std::uint64_t frees = g_frees;
        {
            const Watch watch;
            void* const plain = ::operator new(64);
            void* const aligned = ::operator new(64, std::align_val_t{64});
            ::operator delete(plain);
            ::operator delete(aligned, std::align_val_t{64});
        }
        if (g_allocations != allocations + 2 || g_frees != frees + 2) {
            std::printf("FAIL: the allocation counter does not see allocations\n");
            return 2;
        }
        void* const unwatched = ::operator new(64);
        ::operator delete(unwatched);
        if (g_allocations != allocations + 2 || g_frees != frees + 2) {
            std::printf("FAIL: the allocation counter counts outside the watched region\n");
            return 2;
        }
    }

    const fwhost::LoadResult loaded = fwhost::load_scenario(path);
    if (!loaded.ok) {
        std::printf("FAIL: %s\n", loaded.error.c_str());
        return 2;
    }

    int failures = 0;
    failures += fly(fwhost::with_crossing(loaded.scenario, false), false, "school, baseline");
    failures += fly(fwhost::with_crossing(loaded.scenario, true), false, "school, crossing");
    // The debug records are written from inside step() as well.
    failures += fly(fwhost::with_crossing(loaded.scenario, true), true,
                    "school, crossing, debug sink on");
    failures += fly_docking(fwhost::scene_b01(), "B01");
    failures += fly_docking(fwhost::scene_b02(), "B02");
    failures += fly_docking(fwhost::scene_crowd(6), "a docking crowd");
    std::printf("%s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
