// flightweave_state_hashes: "this change alters no result", as a test.
//
// Flies a broad set of scenes and folds what every committed tick produced into three hashes
// per scene:
//
//   state      hash(Memory) after every tick
//   orders     hash(orders) of every tick
//   decisions  the rest of what a host can read: Result (all of it but pair_checks, which
//              counts work, not results), GroupReport, and of every AgentDebug record the choice,
//              its cost, its limiter, its predicted gaps and the candidate counters
//
// The values pinned below were recorded with the core as it was before any work on its running
// time (commit 3e87d9a). An optimisation must leave every one of them alone. A change that is
// MEANT to alter decisions changes them too: then fly the acceptance cases and the crowded
// distribution first, and record the new values with --print.
// (The first column alone was recorded again with memory_version 7, when Memory gained the fields
// of release B, with 8, when DockMemory gained three more, and with 9, when AgentMemory gained the
// place beside a docking; hashed without them, or with the old version number, it was still the
// old one.)
//
//   flightweave_state_hashes                every scene that is not slow, against its pins
//   flightweave_state_hashes --all          the slow ones (256 agents) as well
//   flightweave_state_hashes --set <name>   one set: acceptance, crowds, mixed, slow
//   flightweave_state_hashes <scene>...     the scenes named
//   flightweave_state_hashes --print ...    prints table rows instead of judging
//
// Bit-identical results are promised for one build only (docs/api.md, "Determinism"). GCC and
// Clang on x86-64 without fused multiply-add are known to agree on all of these; a build for
// anything else flies the scenes, prints what it found and exits with 77, "not judged".
#include <array>
#include <bit>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "flight_mini.h"
#include "flightweave/flightweave.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/mission.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"
#include "scenarios.h"

namespace {

using namespace flightweave;

#if (defined(__GNUC__) || defined(__clang__)) && defined(__x86_64__) && !defined(__FMA__)
constexpr bool judged_here = true;
#else
constexpr bool judged_here = false;
#endif

// --- Folding -------------------------------------------------------------------------------

struct Fold {
    std::uint64_t value = 0xCBF29CE484222325ULL;
    void add(std::uint64_t word) {
        value = (value ^ word) * 0x100000001B3ULL;
        value ^= value >> 29;
    }
    void add(double number) {
        add(std::bit_cast<std::uint64_t>(number == 0.0 ? 0.0 : number));  // -0 as 0
    }
    void add(Vec3 v) {
        add(v.x);
        add(v.y);
        add(v.z);
    }
    template <typename E>
        requires std::is_enum_v<E>
    void add(E e) {
        add(static_cast<std::uint64_t>(e));
    }
};

struct Hashes {
    std::uint64_t ticks = 0;
    std::uint64_t state = 0;
    std::uint64_t orders = 0;
    std::uint64_t decisions = 0;
    bool operator==(const Hashes&) const = default;
};

struct Folder {
    std::uint64_t ticks = 0;
    Fold state;
    Fold orders;
    Fold decisions;

    void result(const Result& r) {
        for (const std::uint64_t n :
             {std::uint64_t{r.guidance_count}, std::uint64_t{r.group_count},
              std::uint64_t{r.event_count}, std::uint64_t{r.guided}, std::uint64_t{r.waiting},
              std::uint64_t{r.limited}, std::uint64_t{r.without_target}, std::uint64_t{r.blocked},
              std::uint64_t{r.conflicts}, std::uint64_t{r.side_evictions},
              std::uint64_t{r.candidates_evaluated}}) {
            decisions.add(n);
        }
        decisions.add(r.worst);
    }
    void reports(std::span<const GroupReport> groups) {
        for (const GroupReport& g : groups) {
            for (const std::uint64_t n :
                 {std::uint64_t{g.id}, std::uint64_t{g.arrived},
                  std::uint64_t{g.waiting}, std::uint64_t{g.blocked}, std::uint64_t{g.conflicts},
                  std::uint64_t{g.waypoint_index}}) {
                decisions.add(n);
            }
            decisions.add(std::uint64_t{g.ready} | std::uint64_t{g.corridor_blocked} << 1 |
                          std::uint64_t{g.needs_new_route} << 2);
            decisions.add(g.blocking_kind);
            decisions.add(std::uint64_t{g.blocking_id});
            decisions.add(g.progress);
            decisions.add(g.remaining);
            decisions.add(g.spread);
        }
    }
    void debug(std::span<const AgentDebug> records) {
        for (const AgentDebug& d : records) {
            for (const std::uint64_t n :
                 {std::uint64_t{d.id}, std::uint64_t{d.candidate_index}, std::uint64_t{d.tier},
                  std::uint64_t{d.wrong_side}, std::uint64_t{d.candidates_generated},
                  std::uint64_t{d.candidates_evaluated}, std::uint64_t{d.rejected_invariant},
                  std::uint64_t{d.rejected_clean_stop}, std::uint64_t{d.rejected_intent},
                  std::uint64_t{d.limiter_id}, std::uint64_t{d.pass_other},
                  std::uint64_t{d.stall_stage}, std::uint64_t{d.changed}}) {
                decisions.add(n);
            }
            decisions.add(d.reason);
            decisions.add(d.status);
            decisions.add(d.limiter_kind);
            decisions.add(d.limiter_check);
            for (const double x :
                 {d.cost, d.preferred_closest_time, d.preferred_closest_gap,
                  d.selected_closest_time, d.selected_closest_gap, d.required_gap}) {
                decisions.add(x);
            }
            decisions.add(d.preferred_velocity);
            decisions.add(d.selected_velocity);
            decisions.add(d.pass_side);
        }
    }
    void tick(const Memory& memory, std::span<const Guidance> given, const Result& r,
              const Workspace& workspace) {
        ++ticks;
        state.add(hash(memory));
        orders.add(hash(given));
        result(r);
        reports(workspace.group_reports());
        debug(workspace.debug());
    }
    Hashes hashes() const { return {ticks, state.value, orders.value, decisions.value}; }
};

// --- Scenes of the reference host ------------------------------------------------------------

// flightweave::step under the reference host's simulator, folding every committed tick.
class FoldingCoordinator final : public fwhost::Coordinator {
public:
    FoldingCoordinator(const Config& config, const Limits& limits)
        : config_(config),
          storage_(workspace_bytes(limits)),
          previous_(std::make_unique<Memory>()),
          next_(std::make_unique<Memory>()),
          output_(limits.agents),
          debug_(limits.agents) {
        workspace_.bind(storage_, limits);
        workspace_.set_debug_sink(debug_);
    }
    const char* name() const override { return "flightweave::step, folded"; }
    fwhost::TickOutput step(const Snapshot& world) override {
        fwhost::TickOutput out;
        out.result = flightweave::step(world, config_, *previous_, *next_, workspace_, output_);
        out.committed = out.result.committed;
        if (out.committed) {
            out.orders = std::span<const Guidance>(output_).first(world.agents.size());
            std::swap(previous_, next_);
            folder.tick(*previous_, out.orders, out.result, workspace_);
        }
        return out;
    }
    std::vector<std::byte> save() const override { return {}; }
    bool restore(std::span<const std::byte>) override { return false; }
    std::uint64_t state_hash() const override { return hash(*previous_); }

    Folder folder;

private:
    Config config_;
    std::vector<std::byte> storage_;
    Workspace workspace_;
    std::unique_ptr<Memory> previous_;
    std::unique_ptr<Memory> next_;
    std::vector<Guidance> output_;
    std::vector<AgentDebug> debug_;
};

Hashes fly(const fwhost::Scenario& scenario, const fwhost::SnapshotOptions& snapshot = {},
           const std::function<void(Config&)>& configure = {}) {
    Config config = fwhost::scenario_config(scenario);
    if (configure) {
        configure(config);
    }
    FoldingCoordinator coordinator(config, fwhost::scenario_limits(scenario));
    fwhost::SimOptions options;
    options.snapshot = snapshot;
    options.record = false;
    fwhost::Simulator simulator(scenario, coordinator, options);
    simulator.run();
    return coordinator.folder.hashes();
}

fwhost::Scenario school() {
    return fwhost::load_scenario(std::string(FLIGHTWEAVE_FIXTURE_DIR) + "/school.json").scenario;
}

fwhost::SnapshotOptions uncertain_track() {
    fwhost::SnapshotOptions o;
    o.intruder_velocity_uncertainty = 0.4;
    o.intruder_acceleration_bound = 0.05;
    o.contact_margin = 0.5;
    return o;
}

fwhost::SnapshotOptions shuffled() {
    fwhost::SnapshotOptions o;
    o.shuffle_seed = 0x5eedULL;
    return o;
}

fwhost::Scenario weak_school(bool crossing) {
    return fwhost::with_crossing(fwhost::a02_weak_member(school()), crossing);
}

// A04: groups on moving frames, members joining and leaving. The mission keeps its own record.
Hashes fly_a04(std::uint64_t shuffle_seed) {
    fwhost::MissionOptions options;
    options.shuffle_seed = shuffle_seed;
    const fwhost::MissionRecording recording = fwhost::fly_mission(fwhost::a04_mission(), options);
    Folder folder;
    for (const fwhost::MissionTick& tick : recording.ticks) {
        ++folder.ticks;
        folder.state.add(tick.memory_hash);
        folder.orders.add(tick.command_hash);
        folder.result(tick.result);
        folder.reports(tick.reports);
    }
    return folder.hashes();
}

// --- Scenes of the small host (flight_mini.h): what the scenario files cannot describe --------

Hashes fly(mini::World& world, double seconds) {
    world.start();
    std::vector<AgentDebug> debug(world.agents.size());
    world.workspace().set_debug_sink(debug);
    Folder folder;
    const auto ticks = static_cast<std::uint64_t>(seconds * mini::World::coordination_hz);
    for (std::uint64_t k = 0; k < ticks; ++k) {
        world.run_until(static_cast<double>(k + 1) / mini::World::coordination_hz);
        if (world.results.back().committed) {
            folder.tick(world.memory(), world.orders.back(), world.results.back(),
                        world.workspace());
        }
    }
    return folder.hashes();
}

// Balls joined by a bar along body X: bounding radius `offset` + `ball`.
Proxy add_dumbbell(std::vector<ProxySphere>& spheres, double offset, double ball, double bar) {
    Proxy proxy;
    proxy.radius = offset + ball;
    proxy.first_sphere = static_cast<std::uint32_t>(spheres.size());
    spheres.push_back({Vec3{-offset, 0, 0}, ball});
    spheres.push_back({Vec3{offset, 0, 0}, ball});
    for (int k = -3; k <= 3; ++k) {
        spheres.push_back({Vec3{offset * k / 4.0, 0, 0}, bar});
    }
    proxy.sphere_count = static_cast<std::uint32_t>(spheres.size()) - proxy.first_sphere;
    return proxy;
}

Contact contact(Id id, ContactKind kind, Vec3 position, Vec3 velocity, double radius) {
    Contact c;
    c.id = id;
    c.kind = kind;
    c.position = position;
    c.velocity = velocity;
    c.proxy.radius = radius;
    return c;
}

// Drones and compound drones across a compound hull, both ways, and beside its bar.
Hashes fly_compound() {
    mini::World w;
    Contact hull = contact(900, ContactKind::Obstacle, {}, {}, 0);
    hull.proxy = add_dumbbell(w.spheres, 40.0, 12.0, 1.5);
    w.contacts.push_back(hull);
    const Proxy rod = add_dumbbell(w.spheres, 5.0, 1.5, 1.0);
    for (std::uint32_t k = 0; k < 8; ++k) {
        const double side = k % 2 == 0 ? 1.0 : -1.0;
        const double x = -21.0 + 6.0 * k;
        Agent a = mini::drone(1 + k, {x, -side * 110.0, side * 4.0},
                              {x, side * 110.0, side * 4.0}, 2.0);
        if (k % 3 == 0) {
            a.proxy = rod;
            a.orientation = k == 3 ? Quat{0.8, 0, 0.6, 0} : Quat{0.6, 0, 0, 0.8};
        }
        w.agents.push_back(a);
    }
    return fly(w, 45.0);
}

// Two groups on routes with corridors that cross at an obstacle.
Hashes fly_routes() {
    mini::World w;
    w.waypoints = {{{120, 0, 0}, infinity, infinity},  {{120, 120, 0}, 14.0, 9.0},
                   {{20, 120, 0}, 14.0, infinity},     {{120, 100, 0}, infinity, infinity},
                   {{100, -20, 0}, 12.0, infinity}};
    Group first;
    first.id = 1;
    first.frame.position = {0, 60, 0};
    first.first_waypoint = 0;
    first.waypoint_count = 3;
    Group second;
    second.id = 2;
    second.mode = GroupMode::Formation;
    second.style = Style::precise();
    second.frame.position = {-20, -40, 0};
    second.first_waypoint = 3;
    second.waypoint_count = 2;
    w.groups = {first, second};
    for (std::uint32_t k = 0; k < 10; ++k) {
        const bool one = k < 5;
        const Vec3 slot{0, 8.0 * (k % 5) - 16.0, one ? 0.0 : 6.0};
        const Vec3 from = one ? Vec3{0, 0, 0} : Vec3{220, 100, 0};
        Agent a = mini::drone(10 + k, from + slot, Vec3{}, 1.5);
        a.has_destination = false;
        a.group = one ? 1 : 2;
        a.has_slot = true;
        a.slot = slot;
        w.agents.push_back(a);
    }
    w.contacts.push_back(contact(900, ContactKind::Obstacle, {120, 60, 0}, {}, 8.0));
    w.contacts.push_back(contact(901, ContactKind::Traffic, {20, 30, 60}, {4, 0, -2.5}, 5.0));
    return fly(w, 70.0);
}

// splitmix64, for the scenes below.
struct Random {
    std::uint64_t state = 0;
    std::uint64_t next() {
        state += 0x9E3779B97F4A7C15ULL;
        std::uint64_t z = state;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }
    double in(double low, double high) {
        return low + (high - low) * (static_cast<double>(next() >> 11) * 0x1.0p-53);
    }
    std::uint32_t below(std::uint32_t n) { return static_cast<std::uint32_t>(next() % n); }
};

// Everything at once, from a seed: two groups on moving frames (one turning) and loose agents
// flying through one another; strong, weak and one-sided abilities, latency, turn response,
// priorities, control points, compound proxies, agents nobody steers; obstacles at rest and
// drifting, traffic with every kind of uncertainty. `ability` scales what the bodies can do:
// at a tenth, braking takes longer than any horizon the core samples paths over.
Hashes fly_mixed(std::uint64_t seed, double ability = 1.0, Vec3 origin = {},
                 const std::function<void(Config&)>& configure = {}) {
    Random random{seed};
    mini::World w;
    w.seed = seed;
    if (configure) {
        configure(w.config);
    }
    const Proxy rod = add_dumbbell(w.spheres, 2.5, 1.0, 0.7);
    const Proxy hull = add_dumbbell(w.spheres, 14.0, 6.0, 1.5);

    // Distinct places of a lattice for the starts, shuffled.
    constexpr std::uint32_t side = 4;
    std::vector<Vec3> places;
    for (std::uint32_t k = 0; k < side * side * 3; ++k) {
        places.push_back(origin + Vec3{18.0 * (k % side) - 27.0, 18.0 * (k / side % side) - 27.0,
                                       18.0 * (k / (side * side)) - 18.0});
    }
    for (std::uint32_t k = static_cast<std::uint32_t>(places.size()); k > 1; --k) {
        std::swap(places[k - 1], places[random.below(k)]);
    }

    for (Id g = 1; g <= 2; ++g) {
        Group group;
        group.id = g;
        group.mode = g == 1 ? GroupMode::Formation : GroupMode::School;
        group.style = g == 1 ? Style::precise() : Style::loose();
        const double way = g == 1 ? 1.0 : -1.0;
        group.frame.position = origin + Vec3{way * 40.0, way * 10.0, 0};
        group.frame.velocity = {way * random.in(0.5, 3.0), random.in(-1.0, 1.0), 0};
        if (g == 1) {
            group.frame.angular_velocity = {0, 0, random.in(-0.02, 0.02)};
        }
        w.groups.push_back(group);
    }
    constexpr std::uint32_t count = 24;
    for (std::uint32_t k = 0; k < count; ++k) {
        Agent a = mini::drone(100 + 7 * k, places[k], Vec3{} - places[k] + origin * 2.0,
                              random.in(1.0, 2.5));
        a.velocity = {random.in(-0.5, 0.5), random.in(-0.5, 0.5), 0};
        a.ability.max_speed = random.in(5.0, 14.0);
        a.ability.max_acceleration = ability * random.in(0.8, 3.0);
        a.ability.max_braking = ability * random.in(0.8, 3.0);
        a.ability.response_time = random.below(3) == 0 ? random.in(0.0, 0.3) : 0.0;
        a.ability.command_latency = random.below(4) == 0 ? random.in(0.0, 0.15) : 0.0;
        a.priority = static_cast<std::int32_t>(random.below(4)) - 1;
        if (random.below(5) == 0) {
            a.ability.has_axis_limits = true;
            a.ability.axis_positive = Vec3{2.0, 1.0, 1.5} * ability;
            a.ability.axis_negative = Vec3{1.0, 1.0, 1.5} * ability;
        }
        if (random.below(4) == 0) {
            a.proxy = rod;
            a.orientation = {0.6, 0, 0.8, 0};
        }
        if (random.below(6) == 0) {
            a.control_point = {0.5, 0, -0.4};
        }
        if (k % 3 != 2) {
            a.has_destination = false;
            a.group = 1 + k % 3;
            a.has_slot = true;
            const std::uint32_t seat = k / 3;
            a.slot = {12.0 * (seat % 3) - 12.0, 12.0 * (seat / 3) - 12.0, k % 3 == 0 ? 0.0 : 14.0};
        }
        if (k == 11 || k == 20) {
            a.state = FlightState::Uncontrolled;
            a.velocity = {random.in(-2.0, 2.0), random.in(-2.0, 2.0), 0};
        }
        w.agents.push_back(a);
    }
    // Contacts start outside the lattice.
    w.contacts.push_back(
            contact(901, ContactKind::Obstacle, origin + Vec3{0, 60, 0}, {}, random.in(5.0, 9.0)));
    Contact ship = contact(902, ContactKind::Obstacle, origin + Vec3{65, 0, 0}, {}, 0);
    ship.proxy = hull;
    w.contacts.push_back(ship);
    w.contacts.push_back(contact(903, ContactKind::Obstacle, origin + Vec3{-70, 0, 5},
                                 {0.8, 0.02, 0}, 6.0));
    w.contacts.push_back(contact(904, ContactKind::Obstacle, origin + Vec3{0, -60, -10},
                                 {0.01, 0, 0}, 5.0));
    Contact track = contact(905, ContactKind::Traffic, origin + Vec3{20, -90, 0},
                            {random.in(-0.5, 0.5), 5.0, 0}, 3.0);
    track.margin = 0.5;
    w.contacts.push_back(track);
    track.id = 906;
    track.position = origin + Vec3{-90, 20, 8};
    track.velocity = {4.0, random.in(-1.0, 0.0), 0};
    track.velocity_uncertainty = 0.3;
    w.contacts.push_back(track);
    track.id = 907;
    track.position = origin + Vec3{0, 15, 90};
    track.velocity = {0, 0, -3.0};
    track.velocity_uncertainty = 0.1;
    track.acceleration_bound = 0.04;
    track.age = 0.2;
    w.contacts.push_back(track);
    return fly(w, 40.0);
}

// --- The table -----------------------------------------------------------------------------

struct Entry {
    const char* set;
    const char* name;
    std::function<Hashes()> fly;
    Hashes pinned;
};

std::vector<Entry> table() {
    using fwbench::crowded_scene;
    using fwbench::sparse_scene;
    const auto tolerance = [](double metres) {
        return [metres](Config& c) { c.safety.sweep_tolerance = metres; };
    };
    return {
        // clang-format off
        {"acceptance", "a01-baseline", [] {
             return fly(fwhost::with_crossing(school(), false));
         }, { 1098, 0xa11efadfaa7bff76ULL, 0x85c1e88157532270ULL, 0x6578101415462edcULL}},
        {"acceptance", "a01-crossing", [] {
             return fly(fwhost::with_crossing(school(), true));
         }, { 1098, 0x920ea6ee6326f2ceULL, 0x6729136a1099f9f9ULL, 0x93012111cbab41e6ULL}},
        {"acceptance", "a01-crossing-later", [] {
             return fly(fwhost::with_crossing(school(), true, 0.6167));
         }, { 1098, 0x2997de79fa8e6acaULL, 0xf205d327b9a673ddULL, 0x754d5ee19aa808e2ULL}},
        {"acceptance", "a01-crossing-uncertain", [] {
             return fly(fwhost::with_crossing(school(), true), uncertain_track());
         }, { 1098, 0x19734c5ce8896dd8ULL, 0x256255b7fa406959ULL, 0xe5fe1cfb4bbe6574ULL}},
        {"acceptance", "a02-weak", [] {
             return fly(weak_school(false));
         }, { 2023, 0x5c4b2828cc46a43cULL, 0xb87679374ded3e07ULL, 0x6556b29d68a2a3bfULL}},
        {"acceptance", "a02-weak-crossing", [] {
             return fly(weak_school(true));
         }, { 2023, 0xf4863510818076b5ULL, 0x8c6cf1929d85a290ULL, 0x87a77aee5721c3c4ULL}},
        {"acceptance", "a03-head-on", [] {
             return fly(fwhost::head_on_pair());
         }, {  556, 0x69a3c6e7fd680f98ULL, 0xaef9279f62d1bdd4ULL, 0x5df9871a46f24979ULL}},
        {"acceptance", "a03-ballistic", [] {
             return fly(fwhost::head_on_ballistic());
         }, {  558, 0xee5c7c6a28d32940ULL, 0x89233ef4e64f3fffULL, 0x2ab4baa28da55240ULL}},
        {"acceptance", "a03-vertical", [] {
             return fly(fwhost::head_on_vertical(false));
         }, {  558, 0x95f6719a26aac7bfULL, 0x384139b945669d0dULL, 0x7e3031c9e45e7eeaULL}},
        {"acceptance", "a03-vertical-ballistic", [] {
             return fly(fwhost::head_on_vertical(true));
         }, {  558, 0x50034dad26996d39ULL, 0x382f076eb9044858ULL, 0x80f53534acb2d004ULL}},
        {"acceptance", "a03-permuted", [] {
             return fly(fwhost::with_axes_permuted(fwhost::head_on_pair(), {2, 0, 1}));
         }, {  558, 0x51707d499d0c7f34ULL, 0x9c6ce98962dc8c68ULL, 0xea06ff1c0631139dULL}},
        {"acceptance", "a03-unavoidable", [] {
             return fly(fwhost::head_on_unavoidable());
         }, {  200, 0xb7376f899e6d6baeULL, 0x6f1d52fcf3b7d92dULL, 0x61bd280276e6e299ULL}},
        {"acceptance", "a04-moving-home", [] {
             return fly_a04(0);
         }, { 2400, 0x6cb6ba88433eadc6ULL, 0xaa8118d5774bd7c3ULL, 0x8451c98266b2c8f1ULL}},
        {"acceptance", "a04-shuffled", [] {
             return fly_a04(0x5eedULL);
         }, { 2400, 0x6cb6ba88433eadc6ULL, 0xaa8118d5774bd7c3ULL, 0x8451c98266b2c8f1ULL}},
        {"acceptance", "a05-shuffled", [] {
             return fly(fwhost::with_crossing(school(), true), shuffled());
         }, { 1098, 0x920ea6ee6326f2ceULL, 0x6729136a1099f9f9ULL, 0x93012111cbab41e6ULL}},
        {"acceptance", "a05-origin-shift", [] {
             return fly(fwhost::with_origin_shift(fwhost::with_crossing(school(), true),
                                                 {1e5, -2e5, 3e4}));
         }, { 1098, 0x8110695feda61389ULL, 0x3eef8d57f5f413d9ULL, 0x060bf691e1bfdfd7ULL}},
        {"crowds", "sparse-30", [] {
             return fly(sparse_scene(30));
         }, { 1079, 0x31ef92bc7e5a4995ULL, 0x6ae1b9c650044f02ULL, 0x16ce0dfa4b2e45b0ULL}},
        {"crowds", "sparse-84", [] {
             return fly(sparse_scene(84));
         }, { 1081, 0x3be1ccbf7f5af150ULL, 0xbacd4b32ad1ab1f3ULL, 0x685d5a136c6fc872ULL}},
        {"crowds", "crowded-30", [] {
             return fly(crowded_scene(30));
         }, {  966, 0xed78cfd7af63b0acULL, 0xb7ab20265ff87853ULL, 0x81601b84da3001e5ULL}},
        {"crowds", "crowded-84", [] {
             return fly(crowded_scene(84));
         }, { 1191, 0x1cc45cdf9fb037c0ULL, 0x51dc2ade49bc49ccULL, 0x6188470401ebc9d7ULL}},
        {"crowds", "crowded-84-shifted", [] {
             return fly(crowded_scene(84, 0.001));
         }, { 1177, 0xe9447caef91aea74ULL, 0xf5999d226c17ff44ULL, 0x918464d70596828fULL}},
        {"crowds", "crowded-86-stranded", [] {
             return fly(crowded_scene(86, -0.01));
         }, { 3600, 0xcbd60b4282d893f8ULL, 0x455090f98f944671ULL, 0xf6e3827712c5dbb2ULL}},
        {"mixed", "compound", [] {
             return fly_compound();
         }, {  900, 0x06798c585ff29811ULL, 0xacb1d82c08ce3be7ULL, 0x9463b564d89154a9ULL}},
        {"mixed", "routes", [] {
             return fly_routes();
         }, { 1400, 0xedc32f84111f1930ULL, 0xb4b8c404856e0b03ULL, 0x5466207a85377312ULL}},
        {"mixed", "mixed-1", [] {
             return fly_mixed(1);
         }, {  800, 0xb02c306c815b430fULL, 0x86598df8f26d2570ULL, 0x23a39f7b78ec45ceULL}},
        {"mixed", "mixed-2", [] {
             return fly_mixed(2);
         }, {  800, 0x85148b206af59a45ULL, 0x606410ea458c2c86ULL, 0x20702182ee937c5fULL}},
        {"mixed", "mixed-3", [] {
             return fly_mixed(3);
         }, {  800, 0x4bc30587af78d091ULL, 0x52b660037c90aec7ULL, 0x608ac7e58b330842ULL}},
        {"mixed", "mixed-4", [] {
             return fly_mixed(4);
         }, {  800, 0x26cbe2757b1c5bdfULL, 0x7019d16426a3f607ULL, 0xf78cdb448026aa82ULL}},
        {"mixed", "mixed-weak-5", [] {
             return fly_mixed(5, 0.1);
         }, {  800, 0x7eb1d2bc85f7dfaaULL, 0xdd0e1a10ad4c01e8ULL, 0x680846812f5a6290ULL}},
        {"mixed", "mixed-weak-6", [] {
             return fly_mixed(6, 0.25);
         }, {  800, 0xc835431194b97b70ULL, 0xcd0a8e4624303b8cULL, 0x94306f92a952205eULL}},
        {"mixed", "mixed-far-7", [] {
             return fly_mixed(7, 1.0, {3e8, -1e8, 2e7});
         }, {  800, 0x51344b1af559132cULL, 0xfeadac5b6829bfacULL, 0xac0a52df207c014eULL}},
        {"mixed", "mixed-fine-8", [&] {
             return fly_mixed(8, 1.0, {}, tolerance(1e-9));
         }, {  800, 0x2b951d6b51a844d8ULL, 0x85c0a6c4c929d340ULL, 0x57a46f759f869934ULL}},
        {"mixed", "mixed-coarse-9", [&] {
             return fly_mixed(9, 1.0, {}, tolerance(0.05));
         }, {  800, 0xf79dd641713518c9ULL, 0xde60544c4c8e9958ULL, 0x1e3257de5f2fd0a9ULL}},
        {"slow", "sparse-256", [] {
             return fly(sparse_scene(256));
         }, { 1082, 0x23e7238743c1282fULL, 0xbd987f386b278f01ULL, 0x53cf7c9ff30d792aULL}},
        {"slow", "crowded-256", [] {
             return fly(crowded_scene(256));
         }, { 1496, 0x4c3300039aadb575ULL, 0x9d8dfb950da7cbbdULL, 0xec7432c6f4dc049cULL}},
        // clang-format on
    };
}

}  // namespace

int main(int argc, char** argv) {
    bool print = false;
    bool all = false;
    std::string set;
    std::vector<std::string> names;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--print") {
            print = true;
        } else if (arg == "--all") {
            all = true;
        } else if (arg == "--set" && i + 1 < argc) {
            set = argv[++i];
        } else if (!arg.empty() && arg[0] == '-') {
            std::printf("unknown option %s; see the head of tests/state_hashes.cpp\n", arg.c_str());
            return 2;
        } else {
            names.push_back(arg);
        }
    }

    unsigned flown = 0;
    unsigned different = 0;
    for (const Entry& entry : table()) {
        bool wanted = all || std::strcmp(entry.set, "slow") != 0;
        if (!set.empty()) {
            wanted = set == entry.set;
        }
        if (!names.empty()) {
            wanted = false;
            for (const std::string& name : names) {
                wanted = wanted || name == entry.name;
            }
        }
        if (!wanted) {
            continue;
        }
        ++flown;
        const Hashes found = entry.fly();
        const bool same = found == entry.pinned && found.ticks > 0;
        std::printf("%-24s {%5llu, 0x%016llxULL, 0x%016llxULL, 0x%016llxULL}", entry.name,
                    static_cast<unsigned long long>(found.ticks),
                    static_cast<unsigned long long>(found.state),
                    static_cast<unsigned long long>(found.orders),
                    static_cast<unsigned long long>(found.decisions));
        std::printf("%s\n", print ? "" : (same ? "  same" : "  DIFFERENT"));
        if (!same && !print) {
            ++different;
            std::printf("%-24s {%5llu, 0x%016llxULL, 0x%016llxULL, 0x%016llxULL}\n", "  pinned",
                        static_cast<unsigned long long>(entry.pinned.ticks),
                        static_cast<unsigned long long>(entry.pinned.state),
                        static_cast<unsigned long long>(entry.pinned.orders),
                        static_cast<unsigned long long>(entry.pinned.decisions));
        }
        std::fflush(stdout);
    }
    if (flown == 0) {
        std::printf("no such scene\n");
        return 2;
    }
    if (print) {
        return 0;
    }
    std::printf("%u scenes flown (ticks, state, orders, decisions), %u different\n", flown,
                different);
    if (!judged_here) {
        std::printf("not judged: this build is not one the pins were recorded for\n");
        return 77;
    }
    return different == 0 ? 0 : 1;
}
