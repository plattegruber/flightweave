// Module "validate": every rejection cause of Problem, through the check_* functions of
// checks.h and through the public validate().
//
// Two groups of cases need other modules and skip themselves (Catch2 SKIP) while those are
// stubs; they run as soon as the modules are implemented:
//   - check_ids / check_snapshot WITH order scratch  -> canonical (order_by_id)
//   - a bound Workspace (WorkspaceTooSmall, storage ok) -> arena (Workspace::bind)
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "canonical.h"
#include "checks.h"
#include "flightweave/flightweave.h"

namespace {

using namespace flightweave;
namespace d = flightweave::detail;

const double nan_value = std::numeric_limits<double>::quiet_NaN();

// A small valid world that owns its arrays.
struct World {
    Clock clock{};
    std::vector<Agent> agents;
    std::vector<Group> groups;
    std::vector<Contact> contacts;
    std::vector<ProxySphere> spheres;
    std::vector<Waypoint> waypoints;

    Snapshot snapshot() const {
        Snapshot s;
        s.clock = clock;
        s.agents = agents;
        s.groups = groups;
        s.contacts = contacts;
        s.proxy_spheres = spheres;
        s.waypoints = waypoints;
        return s;
    }
};

Agent make_agent(Id id, Id group = no_id) {
    Agent a;
    a.id = id;
    a.group = group;
    a.position = {static_cast<double>(id % 1000) * 12.0, 0, 0};
    a.proxy.radius = 3.3;
    a.ability.max_speed = 14;
    a.ability.max_acceleration = 2;
    a.ability.max_braking = 2;
    return a;
}

Group make_group(Id id) {
    Group g;
    g.id = id;
    g.frame.position = {0, 500, 0};
    return g;
}

Contact make_contact(Id id) {
    Contact c;
    c.id = id;
    c.position = {0, 250, 0};
    c.proxy.radius = 42;
    return c;
}

World make_world() {
    World w;
    w.clock.tick = 1;
    w.clock.dt = 0.05;
    w.clock.seed = 7;
    w.agents = {make_agent(101, 1), make_agent(102, 1), make_agent(103, 2), make_agent(104)};
    w.groups = {make_group(1), make_group(2)};
    w.contacts = {make_contact(9), make_contact(10)};
    w.spheres = {ProxySphere{{0, 0, 0}, 1.0}, ProxySphere{{1, 0, 0}, 0.5}};
    w.waypoints = {Waypoint{{0, 100, 0}}, Waypoint{{0, 200, 0}, 30.0, 8.0}};
    w.groups[1].first_waypoint = 0;
    w.groups[1].waypoint_count = 2;
    w.contacts[1].proxy.first_sphere = 0;
    w.contacts[1].proxy.sphere_count = 2;
    w.contacts[1].kind = ContactKind::Traffic;
    return w;
}

// Memory is a quarter megabyte: keep it off the stack. (A one-element vector rather than
// std::unique_ptr: the tests' include path puts core/src/limits.h in front of the C library's
// <limits.h>, and libstdc++'s <memory> needs INT_MAX from the real one.)
class MemoryBox {
public:
    MemoryBox() : memory_(1) {}
    Memory& operator*() { return memory_.front(); }
    const Memory& operator*() const { return memory_.front(); }
    Memory* operator->() { return &memory_.front(); }
    const Memory* operator->() const { return &memory_.front(); }

private:
    std::vector<Memory> memory_;
};

MemoryBox fresh_memory() { return MemoryBox{}; }

MemoryBox started_memory(const Clock& clock) {
    MemoryBox memory;
    memory->started = true;
    memory->tick = clock.tick - 1;
    memory->dt = clock.dt;
    memory->seed = clock.seed;
    memory->frame_revision = clock.frame_revision;
    return memory;
}

bool has(const Validation& v, Problem problem, Entity entity, Id id = no_id) {
    const std::size_t kept = std::min<std::size_t>(v.count, max_problems);
    for (std::size_t k = 0; k < kept; ++k) {
        if (v.problems[k] == ProblemReport{problem, entity, id}) {
            return true;
        }
    }
    return false;
}

// Exactly these reports, in this order.
bool is_exactly(const Validation& v, std::vector<ProblemReport> expected) {
    if (v.count != expected.size()) {
        return false;
    }
    for (std::size_t k = 0; k < expected.size(); ++k) {
        if (!(v.problems[k] == expected[k])) {
            return false;
        }
    }
    return true;
}

Validation clock_check(const Clock& clock, const Memory& memory, const Config& config = {}) {
    Validation v;
    d::check_clock(clock, config, memory, v);
    return v;
}

Validation config_check(const std::function<void(Config&)>& change, double dt = 0.05) {
    Config config;
    change(config);
    Validation v;
    d::check_config(config, dt, v);
    return v;
}

Validation agent_check(const std::function<void(Agent&)>& change, World w = make_world()) {
    Agent agent = make_agent(55);
    change(agent);
    const Snapshot s = w.snapshot();
    Validation v;
    d::check_agent(agent, s, s.clock.dt, v);
    return v;
}

Validation group_check(const std::function<void(Group&)>& change) {
    const World w = make_world();
    Group group = make_group(5);
    change(group);
    Validation v;
    d::check_group(group, w.snapshot(), v);
    return v;
}

Validation contact_check(const std::function<void(Contact&)>& change) {
    const World w = make_world();
    Contact contact = make_contact(77);
    change(contact);
    Validation v;
    d::check_contact(contact, w.snapshot(), v);
    return v;
}

Validation style_check(const std::function<void(Style&)>& change) {
    Style style;
    change(style);
    Validation v;
    d::check_style(style, 5, v);
    return v;
}

bool only(const Validation& v, Problem problem, Entity entity, Id id = no_id) {
    return is_exactly(v, {{problem, entity, id}});
}

// True once module canonical is implemented (the stub leaves the scratch untouched).
bool canonical_is_implemented() {
    const std::vector<Agent> agents = {make_agent(2), make_agent(1)};
    std::vector<std::uint32_t> order = {77, 77};
    d::order_by_id(std::span<const Agent>{agents}, std::span<std::uint32_t>{order});
    return order[0] == 1 && order[1] == 0;
}

// Binds `workspace` for `limits`; false while module arena is a stub.
bool try_bind(Workspace& workspace, std::vector<std::byte>& storage, const Limits& limits) {
    storage.assign(workspace_bytes(limits), std::byte{0});
    return workspace.bind(storage, limits);
}

}  // namespace

// --- report, is_capacity_problem, status ---------------------------------------------------

TEST_CASE("validate: report keeps the first max_problems and counts all", "[validate]") {
    Validation v;
    CHECK(v.ok());
    CHECK(v.status() == TickStatus::Ok);
    for (std::uint32_t k = 0; k < max_problems + 5; ++k) {
        d::report(v, Problem::NotFinite, Entity::Agent, Id{k});
    }
    CHECK_FALSE(v.ok());
    CHECK(v.count == max_problems + 5);
    for (std::uint32_t k = 0; k < max_problems; ++k) {
        CHECK(v.problems[k] == ProblemReport{Problem::NotFinite, Entity::Agent, Id{k}});
    }
}

TEST_CASE("validate: capacity problems are exactly the five capacity causes", "[validate]") {
    for (unsigned p = 0; p <= static_cast<unsigned>(Problem::OutputTooSmall); ++p) {
        const Problem problem = static_cast<Problem>(p);
        const bool expected =
                problem == Problem::TooManyAgents || problem == Problem::TooManyGroups ||
                problem == Problem::WorkspaceUnbound || problem == Problem::WorkspaceTooSmall ||
                problem == Problem::OutputTooSmall;
        CHECK(d::is_capacity_problem(problem) == expected);
    }
    CHECK_FALSE(d::is_capacity_problem(Problem::None));
    CHECK_FALSE(d::is_capacity_problem(Problem::MemoryAliased));
}

TEST_CASE("validate: status ranks invalid input above capacity", "[validate]") {
    Validation v;
    d::report(v, Problem::TooManyAgents, Entity::Memory, no_id);
    d::report(v, Problem::OutputTooSmall, Entity::Output, no_id);
    CHECK(v.status() == TickStatus::CapacityExceeded);
    d::report(v, Problem::MemoryAliased, Entity::Memory, no_id);
    CHECK(v.status() == TickStatus::InvalidInput);

    // Every kept report a capacity problem but more counted than kept: the rest is unknown,
    // so the more severe answer is given.
    Validation many;
    for (std::uint32_t k = 0; k < max_problems; ++k) {
        d::report(many, Problem::WorkspaceTooSmall, Entity::Workspace, no_id);
    }
    CHECK(many.status() == TickStatus::CapacityExceeded);
    d::report(many, Problem::NotFinite, Entity::Agent, 1);
    CHECK(many.status() == TickStatus::InvalidInput);
}

// --- clock -----------------------------------------------------------------------------

TEST_CASE("validate: a fresh Memory accepts any tick, dt, seed and frame", "[validate]") {
    const auto memory = fresh_memory();
    Clock clock;
    clock.tick = 0;
    clock.dt = 0.02;
    clock.seed = 99;
    clock.frame_revision = 5;
    CHECK(clock_check(clock, *memory).ok());
}

TEST_CASE("validate: invalid dt", "[validate]") {
    const auto memory = fresh_memory();
    Clock clock;
    clock.tick = 1;

    clock.dt = 0;
    CHECK(only(clock_check(clock, *memory), Problem::DtNotPositive, Entity::Clock));
    clock.dt = -0.05;
    CHECK(only(clock_check(clock, *memory), Problem::DtNotPositive, Entity::Clock));
    clock.dt = nan_value;
    CHECK(only(clock_check(clock, *memory), Problem::NotFinite, Entity::Clock));
    clock.dt = infinity;
    CHECK(only(clock_check(clock, *memory), Problem::NotFinite, Entity::Clock));
    clock.dt = -infinity;
    CHECK(only(clock_check(clock, *memory), Problem::NotFinite, Entity::Clock));

    // Against a started Memory an invalid dt is reported as itself, not also as changed.
    const auto started = started_memory(Clock{5, 0.05, 0, 0, 0});
    clock.tick = 5;
    clock.dt = 0;
    CHECK(only(clock_check(clock, *started), Problem::DtNotPositive, Entity::Clock));
}

TEST_CASE("validate: clock against a started Memory", "[validate]") {
    Clock clock;
    clock.tick = 10;
    clock.dt = 0.05;
    clock.seed = 3;
    clock.frame_revision = 2;
    const auto memory = started_memory(clock);
    REQUIRE(clock_check(clock, *memory).ok());

    SECTION("dt changed") {
        clock.dt = 0.1;
        CHECK(only(clock_check(clock, *memory), Problem::DtChanged, Entity::Clock));
    }
    SECTION("tick repeated") {
        clock.tick = memory->tick;
        CHECK(only(clock_check(clock, *memory), Problem::TickNotIncreasing, Entity::Clock));
    }
    SECTION("tick went back") {
        clock.tick = memory->tick - 1;
        CHECK(only(clock_check(clock, *memory), Problem::TickNotIncreasing, Entity::Clock));
    }
    SECTION("ticks may be skipped") {
        clock.tick = memory->tick + 100;
        CHECK(clock_check(clock, *memory).ok());
    }
    SECTION("seed changed") {
        clock.seed = 4;
        CHECK(only(clock_check(clock, *memory), Problem::SeedChanged, Entity::Clock));
    }
    SECTION("frame revision changed") {
        clock.frame_revision = 3;
        CHECK(only(clock_check(clock, *memory), Problem::FrameMismatch, Entity::Clock));
    }
    SECTION("everything at once, in enumeration order") {
        clock.dt = 0.1;
        clock.tick = 0;
        clock.seed = 4;
        clock.frame_revision = 3;
        CHECK(is_exactly(clock_check(clock, *memory),
                         {{Problem::DtChanged, Entity::Clock, no_id},
                          {Problem::TickNotIncreasing, Entity::Clock, no_id},
                          {Problem::SeedChanged, Entity::Clock, no_id},
                          {Problem::FrameMismatch, Entity::Clock, no_id}}));
    }
}

TEST_CASE("validate: memory version and impossible counts", "[validate]") {
    Clock clock;
    clock.tick = 10;
    clock.dt = 0.05;
    auto memory = started_memory(clock);

    SECTION("another version is rejected and not interpreted") {
        memory->version = memory_version + 1;
        clock.dt = 0.1;  // would be DtChanged, TickNotIncreasing, SeedChanged, FrameMismatch
        clock.tick = 0;
        clock.seed = 1;
        clock.frame_revision = 1;
        CHECK(only(clock_check(clock, *memory), Problem::MemoryVersionMismatch,
                   Entity::Memory));
    }
    SECTION("a fresh Memory of another version is rejected too") {
        auto other = fresh_memory();
        other->version = 0;
        CHECK(only(clock_check(clock, *other), Problem::MemoryVersionMismatch, Entity::Memory));
    }
    SECTION("more agents than the arrays hold") {
        memory->agent_count = static_cast<std::uint32_t>(max_agents) + 1;
        CHECK(only(clock_check(clock, *memory), Problem::MemoryVersionMismatch,
                   Entity::Memory));
    }
    SECTION("more groups than the arrays hold") {
        memory->group_count = static_cast<std::uint32_t>(max_groups) + 1;
        CHECK(only(clock_check(clock, *memory), Problem::MemoryVersionMismatch,
                   Entity::Memory));
    }
    SECTION("full arrays are fine") {
        memory->agent_count = static_cast<std::uint32_t>(max_agents);
        memory->group_count = static_cast<std::uint32_t>(max_groups);
        CHECK(clock_check(clock, *memory).ok());
    }
}

TEST_CASE("validate: snapshot age", "[validate]") {
    const auto memory = fresh_memory();
    Clock clock;
    clock.tick = 1;
    clock.dt = 0.05;

    clock.snapshot_age = 0.2;  // exactly max_latency_ticks periods, inside max_snapshot_age
    CHECK(clock_check(clock, *memory).ok());

    clock.snapshot_age = -0.001;
    CHECK(only(clock_check(clock, *memory), Problem::SnapshotAgeInvalid, Entity::Clock));
    clock.snapshot_age = nan_value;
    CHECK(only(clock_check(clock, *memory), Problem::NotFinite, Entity::Clock));
    clock.snapshot_age = infinity;
    CHECK(only(clock_check(clock, *memory), Problem::NotFinite, Entity::Clock));

    // Older than Config::safety.max_snapshot_age (0.25 s); at dt 0.05 that is also more than
    // four ticks of latency.
    clock.snapshot_age = 0.3;
    CHECK(is_exactly(clock_check(clock, *memory),
                     {{Problem::SnapshotStale, Entity::Clock, no_id},
                      {Problem::LatencyTooLong, Entity::Clock, no_id}}));

    // Fresh enough, but more whole ticks than can be planned.
    clock.snapshot_age = 0.25;
    CHECK(only(clock_check(clock, *memory), Problem::LatencyTooLong, Entity::Clock));

    // Stale only: with a long period the same age is a fraction of one tick.
    clock.dt = 1.0;
    clock.snapshot_age = 0.3;
    CHECK(only(clock_check(clock, *memory), Problem::SnapshotStale, Entity::Clock));

    // The limit is the Config's.
    Config config;
    config.safety.max_snapshot_age = 0.5;
    CHECK(clock_check(clock, *memory, config).ok());
}

// --- config ----------------------------------------------------------------------------

TEST_CASE("validate: the default Config is valid", "[validate]") {
    CHECK(config_check([](Config&) {}).ok());
    CHECK(config_check([](Config&) {}, 0.0).ok());        // a bad dt is the clock's problem
    CHECK(config_check([](Config&) {}, nan_value).ok());
}

TEST_CASE("validate: every Config double rejects NaN and infinity", "[validate]") {
    const std::vector<double Safety::*> safety = {
            &Safety::min_surface_gap,        &Safety::tracking_tolerance,
            &Safety::speed_fraction,         &Safety::acceleration_fraction,
            &Safety::contingency_brake_fraction, &Safety::arrival_brake_fraction,
            &Safety::max_snapshot_age,       &Safety::max_horizon,
            &Safety::traffic_dwell,          &Safety::uncontrolled_uncertainty,
            &Safety::hold_allowance_factor,  &Safety::sweep_tolerance};
    const std::vector<double Authority::*> authority = {
            &Authority::derate, &Authority::floor, &Authority::achieved_fraction,
            &Authority::recovery_delay, &Authority::recovery_rate};
    const std::vector<double Selection::*> selection = {
            &Selection::comfort_margin,    &Selection::closing_time_margin,
            &Selection::anticipation_min,  &Selection::anticipation_max,
            &Selection::anticipation_brake_fraction, &Selection::intent_time,
            &Selection::nudge_fraction,    &Selection::priority_ratio,
            &Selection::weight_deviation,  &Selection::weight_effort,
            &Selection::weight_change,     &Selection::weight_comfort,
            &Selection::coast_deadband,    &Selection::side_min_miss,
            &Selection::side_release_time};
    const std::vector<double Routing::*> routing = {
            &Routing::lookahead_time, &Routing::detour_margin, &Routing::detour_release,
            &Routing::brake_leg_fraction, &Routing::static_speed_tolerance,
            &Routing::max_target_age};
    const std::vector<double Progress::*> progress = {
            &Progress::progress_epsilon, &Progress::waiting_after, &Progress::sidestep_after,
            &Progress::flip_after, &Progress::blocked_after, &Progress::flip_cooldown,
            &Progress::sidestep_fraction};
    // The members above are all the doubles there are: a new field must be added here.
    static_assert(sizeof(Safety) == 13 * sizeof(double));  // 12 and the grace ticks
    static_assert(sizeof(Authority) == 5 * sizeof(double));
    static_assert(sizeof(Selection) == 15 * sizeof(double));
    static_assert(sizeof(Routing) == 7 * sizeof(double));
    static_assert(sizeof(Progress) == 7 * sizeof(double));

    for (const double bad : {nan_value, infinity, -infinity}) {
        const auto expect_not_finite = [&](const std::function<void(Config&)>& change) {
            const Validation v = config_check(change);
            CHECK(has(v, Problem::NotFinite, Entity::Config));
            CHECK(v.status() == TickStatus::InvalidInput);
            // Besides NotFinite at most ConfigOutOfRange, for a range that depended on it.
            CHECK(v.count <= 2);
        };
        for (const auto member : safety) {
            expect_not_finite([&](Config& c) { c.safety.*member = bad; });
        }
        for (const auto member : authority) {
            expect_not_finite([&](Config& c) { c.authority.*member = bad; });
        }
        for (const auto member : selection) {
            expect_not_finite([&](Config& c) { c.selection.*member = bad; });
        }
        for (const auto member : routing) {
            expect_not_finite([&](Config& c) { c.routing.*member = bad; });
        }
        for (const auto member : progress) {
            expect_not_finite([&](Config& c) { c.progress.*member = bad; });
        }
    }
}

TEST_CASE("validate: Config ranges", "[validate]") {
    const auto bad = [](const std::function<void(Config&)>& change) {
        return only(config_check(change), Problem::ConfigOutOfRange, Entity::Config);
    };
    const auto good = [](const std::function<void(Config&)>& change) {
        return config_check(change).ok();
    };

    SECTION("safety") {
        CHECK(good([](Config& c) { c.safety.min_surface_gap = 0; }));
        CHECK(good([](Config& c) { c.safety.min_surface_gap = 1e4; }));
        CHECK(bad([](Config& c) { c.safety.min_surface_gap = -0.1; }));
        CHECK(bad([](Config& c) { c.safety.min_surface_gap = 1.1e4; }));
        CHECK(good([](Config& c) { c.safety.tracking_tolerance = 0; }));
        CHECK(bad([](Config& c) { c.safety.tracking_tolerance = -1; }));
        CHECK(bad([](Config& c) { c.safety.tracking_tolerance = 101; }));
        CHECK(good([](Config& c) { c.safety.speed_fraction = 1; }));
        CHECK(bad([](Config& c) { c.safety.speed_fraction = 0; }));
        CHECK(bad([](Config& c) { c.safety.speed_fraction = 1.01; }));
        CHECK(good([](Config& c) { c.safety.acceleration_fraction = 1; }));
        CHECK(bad([](Config& c) { c.safety.acceleration_fraction = 0; }));
        CHECK(bad([](Config& c) { c.safety.acceleration_fraction = 1.5; }));
        CHECK(good([](Config& c) { c.safety.contingency_brake_fraction = 1; }));
        CHECK(bad([](Config& c) { c.safety.contingency_brake_fraction = 0; }));
        CHECK(bad([](Config& c) { c.safety.contingency_brake_fraction = 1.01; }));
        // (0, contingency_brake_fraction]
        CHECK(good([](Config& c) { c.safety.arrival_brake_fraction = 0.85; }));
        CHECK(bad([](Config& c) { c.safety.arrival_brake_fraction = 0.86; }));
        CHECK(bad([](Config& c) { c.safety.arrival_brake_fraction = 0; }));
        CHECK(bad([](Config& c) { c.safety.contingency_brake_fraction = 0.5; }));
        CHECK(good([](Config& c) { c.safety.order_grace_ticks = 0; }));
        CHECK(good([](Config& c) { c.safety.order_grace_ticks = 16; }));
        CHECK(bad([](Config& c) { c.safety.order_grace_ticks = 17; }));
        CHECK(good([](Config& c) { c.safety.max_snapshot_age = 0; }));
        CHECK(good([](Config& c) { c.safety.max_snapshot_age = 10; }));
        CHECK(bad([](Config& c) { c.safety.max_snapshot_age = -1; }));
        CHECK(bad([](Config& c) { c.safety.max_snapshot_age = 10.5; }));
        CHECK(good([](Config& c) { c.safety.max_horizon = 600; }));
        CHECK(bad([](Config& c) { c.safety.max_horizon = 601; }));
        // max_horizon also bounds traffic_dwell and anticipation_max from above.
        CHECK(bad([](Config& c) { c.safety.max_horizon = 0.5; }));
        CHECK(bad([](Config& c) { c.safety.max_horizon = 20; }));
        CHECK(good([](Config& c) {
            c.safety.max_horizon = 1;
            c.safety.traffic_dwell = 1;
            c.selection.anticipation_min = 0.5;
            c.selection.anticipation_max = 1;
        }));
        CHECK(good([](Config& c) { c.safety.traffic_dwell = 0; }));
        CHECK(good([](Config& c) { c.safety.traffic_dwell = 40; }));
        CHECK(bad([](Config& c) { c.safety.traffic_dwell = 41; }));
        CHECK(bad([](Config& c) { c.safety.traffic_dwell = -1; }));
        CHECK(good([](Config& c) { c.safety.uncontrolled_uncertainty = 0; }));
        CHECK(bad([](Config& c) { c.safety.uncontrolled_uncertainty = -1; }));
        CHECK(bad([](Config& c) { c.safety.uncontrolled_uncertainty = 101; }));
        CHECK(good([](Config& c) { c.safety.hold_allowance_factor = 1; }));
        CHECK(good([](Config& c) { c.safety.hold_allowance_factor = 4; }));
        CHECK(bad([](Config& c) { c.safety.hold_allowance_factor = 0.9; }));
        CHECK(bad([](Config& c) { c.safety.hold_allowance_factor = 4.1; }));
        CHECK(good([](Config& c) { c.safety.sweep_tolerance = 1; }));
        CHECK(bad([](Config& c) { c.safety.sweep_tolerance = 0; }));
        CHECK(bad([](Config& c) { c.safety.sweep_tolerance = 1.5; }));
    }
    SECTION("authority") {
        CHECK(bad([](Config& c) { c.authority.derate = 0; }));
        CHECK(bad([](Config& c) { c.authority.derate = 1; }));
        CHECK(good([](Config& c) { c.authority.derate = 0.5; }));
        CHECK(bad([](Config& c) { c.authority.floor = 0; }));
        CHECK(good([](Config& c) { c.authority.floor = 1; }));
        CHECK(bad([](Config& c) { c.authority.floor = 1.1; }));
        CHECK(good([](Config& c) { c.authority.achieved_fraction = 0; }));
        CHECK(good([](Config& c) { c.authority.achieved_fraction = 1; }));
        CHECK(bad([](Config& c) { c.authority.achieved_fraction = -0.1; }));
        CHECK(bad([](Config& c) { c.authority.achieved_fraction = 1.1; }));
        CHECK(good([](Config& c) { c.authority.recovery_delay = 0; }));
        CHECK(good([](Config& c) { c.authority.recovery_delay = 60; }));
        CHECK(bad([](Config& c) { c.authority.recovery_delay = -1; }));
        CHECK(bad([](Config& c) { c.authority.recovery_delay = 61; }));
        CHECK(good([](Config& c) { c.authority.recovery_rate = 1; }));
        CHECK(good([](Config& c) { c.authority.recovery_rate = 2; }));
        CHECK(bad([](Config& c) { c.authority.recovery_rate = 0.99; }));
        CHECK(bad([](Config& c) { c.authority.recovery_rate = 2.01; }));
    }
    SECTION("selection") {
        CHECK(good([](Config& c) { c.selection.comfort_margin = 0; }));
        CHECK(good([](Config& c) { c.selection.comfort_margin = 1e3; }));
        CHECK(bad([](Config& c) { c.selection.comfort_margin = -1; }));
        CHECK(bad([](Config& c) { c.selection.comfort_margin = 1001; }));
        CHECK(good([](Config& c) { c.selection.closing_time_margin = 0; }));
        CHECK(bad([](Config& c) { c.selection.closing_time_margin = -1; }));
        CHECK(bad([](Config& c) { c.selection.closing_time_margin = 11; }));
        CHECK(good([](Config& c) { c.selection.anticipation_min = 0.5; }));
        CHECK(bad([](Config& c) { c.selection.anticipation_min = 0.4; }));
        CHECK(bad([](Config& c) { c.selection.anticipation_min = 61; }));
        // [anticipation_min, max_horizon]
        CHECK(good([](Config& c) { c.selection.anticipation_max = 4; }));
        CHECK(good([](Config& c) { c.selection.anticipation_max = 40; }));
        CHECK(bad([](Config& c) { c.selection.anticipation_max = 3.9; }));
        CHECK(bad([](Config& c) { c.selection.anticipation_max = 40.1; }));
        CHECK(bad([](Config& c) { c.selection.anticipation_min = 31; }));
        CHECK(good([](Config& c) { c.selection.anticipation_brake_fraction = 1; }));
        CHECK(bad([](Config& c) { c.selection.anticipation_brake_fraction = 0; }));
        CHECK(bad([](Config& c) { c.selection.anticipation_brake_fraction = 1.1; }));
        // [dt, 10] with dt = 0.05
        CHECK(good([](Config& c) { c.selection.intent_time = 0.05; }));
        CHECK(good([](Config& c) { c.selection.intent_time = 10; }));
        CHECK(bad([](Config& c) { c.selection.intent_time = 0.04; }));
        CHECK(bad([](Config& c) { c.selection.intent_time = 10.1; }));
        CHECK(good([](Config& c) { c.selection.nudge_fraction = 1; }));
        CHECK(bad([](Config& c) { c.selection.nudge_fraction = 0; }));
        CHECK(bad([](Config& c) { c.selection.nudge_fraction = 1.1; }));
        CHECK(good([](Config& c) { c.selection.priority_ratio = 1; }));
        CHECK(good([](Config& c) { c.selection.priority_ratio = 16; }));
        CHECK(bad([](Config& c) { c.selection.priority_ratio = 0.9; }));
        CHECK(bad([](Config& c) { c.selection.priority_ratio = 16.1; }));
        for (const auto weight : {&Selection::weight_deviation, &Selection::weight_effort,
                                  &Selection::weight_change, &Selection::weight_comfort}) {
            CHECK(good([&](Config& c) { c.selection.*weight = 0; }));
            CHECK(good([&](Config& c) { c.selection.*weight = 1e6; }));
            CHECK(bad([&](Config& c) { c.selection.*weight = -1e-9; }));
            CHECK(bad([&](Config& c) { c.selection.*weight = 1.1e6; }));
        }
        CHECK(good([](Config& c) { c.selection.coast_deadband = 0; }));
        CHECK(bad([](Config& c) { c.selection.coast_deadband = -1; }));
        CHECK(bad([](Config& c) { c.selection.coast_deadband = 10.1; }));
        CHECK(good([](Config& c) { c.selection.side_min_miss = 0; }));
        CHECK(bad([](Config& c) { c.selection.side_min_miss = -1; }));
        CHECK(bad([](Config& c) { c.selection.side_min_miss = 10.1; }));
        CHECK(good([](Config& c) { c.selection.side_release_time = 0; }));
        CHECK(bad([](Config& c) { c.selection.side_release_time = -1; }));
        CHECK(bad([](Config& c) { c.selection.side_release_time = 61; }));
    }
    SECTION("routing") {
        CHECK(good([](Config& c) { c.routing.lookahead_time = 1; }));
        CHECK(good([](Config& c) { c.routing.lookahead_time = 600; }));
        CHECK(bad([](Config& c) { c.routing.lookahead_time = 0.9; }));
        CHECK(bad([](Config& c) { c.routing.lookahead_time = 601; }));
        CHECK(good([](Config& c) { c.routing.detour_margin = 0; }));
        CHECK(bad([](Config& c) { c.routing.detour_margin = -1; }));
        CHECK(bad([](Config& c) { c.routing.detour_margin = 1001; }));
        CHECK(good([](Config& c) { c.routing.detour_release = 0; }));
        CHECK(bad([](Config& c) { c.routing.detour_release = -1; }));
        CHECK(bad([](Config& c) { c.routing.detour_release = 1001; }));
        CHECK(good([](Config& c) { c.routing.max_detour_passes = 1; }));
        CHECK(good([](Config& c) { c.routing.max_detour_passes = 8; }));
        CHECK(bad([](Config& c) { c.routing.max_detour_passes = 0; }));
        CHECK(bad([](Config& c) { c.routing.max_detour_passes = 9; }));
        CHECK(good([](Config& c) { c.routing.brake_leg_fraction = 1; }));
        CHECK(bad([](Config& c) { c.routing.brake_leg_fraction = 0; }));
        CHECK(bad([](Config& c) { c.routing.brake_leg_fraction = 1.1; }));
        CHECK(good([](Config& c) { c.routing.static_speed_tolerance = 0; }));
        CHECK(bad([](Config& c) { c.routing.static_speed_tolerance = -1; }));
        CHECK(bad([](Config& c) { c.routing.static_speed_tolerance = 10.1; }));
        CHECK(good([](Config& c) { c.routing.max_target_age = 0; }));
        CHECK(good([](Config& c) { c.routing.max_target_age = 60; }));
        CHECK(bad([](Config& c) { c.routing.max_target_age = -1; }));
        CHECK(bad([](Config& c) { c.routing.max_target_age = 61; }));
    }
    SECTION("progress") {
        CHECK(good([](Config& c) { c.progress.progress_epsilon = 1e3; }));
        CHECK(bad([](Config& c) { c.progress.progress_epsilon = 0; }));
        CHECK(bad([](Config& c) { c.progress.progress_epsilon = 1001; }));
        // Ascending: waiting <= sidestep <= flip <= blocked, each in [0, 3600].
        CHECK(good([](Config& c) {
            c.progress.waiting_after = 0;
            c.progress.sidestep_after = 0;
            c.progress.flip_after = 0;
            c.progress.blocked_after = 0;
        }));
        CHECK(good([](Config& c) { c.progress.blocked_after = 3600; }));
        CHECK(bad([](Config& c) { c.progress.blocked_after = 3601; }));
        CHECK(bad([](Config& c) { c.progress.waiting_after = -1; }));
        CHECK(bad([](Config& c) { c.progress.waiting_after = 5; }));     // above sidestep
        CHECK(bad([](Config& c) { c.progress.sidestep_after = 9; }));    // above flip
        CHECK(bad([](Config& c) { c.progress.flip_after = 16; }));       // above blocked
        CHECK(bad([](Config& c) { c.progress.blocked_after = 7; }));     // below flip
        CHECK(good([](Config& c) { c.progress.flip_cooldown = 0; }));
        CHECK(good([](Config& c) { c.progress.flip_cooldown = 3600; }));
        CHECK(bad([](Config& c) { c.progress.flip_cooldown = -1; }));
        CHECK(bad([](Config& c) { c.progress.flip_cooldown = 3601; }));
        CHECK(good([](Config& c) { c.progress.sidestep_fraction = 1; }));
        CHECK(bad([](Config& c) { c.progress.sidestep_fraction = 0; }));
        CHECK(bad([](Config& c) { c.progress.sidestep_fraction = 1.1; }));
    }
    SECTION("many bad fields are still one report") {
        const Validation v = config_check([](Config& c) {
            c.safety.speed_fraction = 2;
            c.routing.max_detour_passes = 0;
            c.progress.sidestep_fraction = -1;
            c.selection.priority_ratio = nan_value;
        });
        CHECK(is_exactly(v, {{Problem::NotFinite, Entity::Config, no_id},
                             {Problem::ConfigOutOfRange, Entity::Config, no_id}}));
    }
    SECTION("intent_time follows dt") {
        CHECK(only(config_check([](Config& c) { c.selection.intent_time = 0.5; }, 1.0),
                   Problem::ConfigOutOfRange, Entity::Config));
        CHECK(config_check([](Config& c) { c.selection.intent_time = 0.5; }, 0.5).ok());
        // dt above 10 s leaves no valid intent_time at all.
        CHECK(only(config_check([](Config&) {}, 11.0), Problem::ConfigOutOfRange,
                   Entity::Config));
    }
}

// --- agents ----------------------------------------------------------------------------

TEST_CASE("validate: a plain agent is valid in every flight state", "[validate]") {
    CHECK(agent_check([](Agent&) {}).ok());
    CHECK(agent_check([](Agent& a) { a.state = FlightState::Uncontrolled; }).ok());
    CHECK(agent_check([](Agent& a) { a.state = FlightState::Excluded; }).ok());
    // Full use of the optional parts.
    CHECK(agent_check([](Agent& a) {
        a.proxy.first_sphere = 0;
        a.proxy.sphere_count = 2;
        a.ability.has_axis_limits = true;
        a.ability.axis_positive = {2, 1, 1};
        a.ability.axis_negative = {1, 1, 1};
        a.ability.response_time = 0.2;
        a.ability.command_latency = 0.2;  // exactly four ticks
        a.ability.authority = 0;          // control lost is a status, not a rejection
        a.has_slot = true;
        a.slot = {1, 2, 3};
        a.feedback.status = PilotStatus::NoControl;
        a.feedback.has_stopping_distance = true;
        a.feedback.stopping_distance = 0;
        a.spacing = 0;
        a.priority = -3;
    }).ok());
}

TEST_CASE("validate: unknown targets are not a rejection", "[validate]") {
    // A group that is not in the snapshot: MissingTarget inside a committed tick.
    CHECK(agent_check([](Agent& a) { a.group = 424242; }).ok());
    // An anchor that is not in the snapshot, or no id at all; no track.
    CHECK(group_check([](Group& g) {
        g.frame.anchor_kind = Entity::Agent;
        g.frame.anchor = 999;
    }).ok());
    CHECK(group_check([](Group& g) {
        g.frame.anchor_kind = Entity::Contact;
        g.frame.anchor = no_id;
    }).ok());
    CHECK(group_check([](Group& g) { g.frame.valid = false; }).ok());
    // A stale track is StaleTarget, whatever its age.
    CHECK(group_check([](Group& g) { g.frame.age = 1e6; }).ok());
}

TEST_CASE("validate: nonfinite agent data", "[validate]") {
    const std::vector<std::function<double&(Agent&)>> fields = {
            [](Agent& a) -> double& { return a.position.x; },
            [](Agent& a) -> double& { return a.position.z; },
            [](Agent& a) -> double& { return a.velocity.y; },
            [](Agent& a) -> double& { return a.orientation.w; },
            [](Agent& a) -> double& { return a.orientation.y; },
            [](Agent& a) -> double& { return a.angular_velocity.z; },
            [](Agent& a) -> double& { return a.proxy.radius; },
            [](Agent& a) -> double& { return a.control_point.x; },
            [](Agent& a) -> double& { return a.ability.max_speed; },
            [](Agent& a) -> double& { return a.ability.max_acceleration; },
            [](Agent& a) -> double& { return a.ability.max_braking; },
            [](Agent& a) -> double& { return a.ability.axis_positive.y; },  // unused, still
            [](Agent& a) -> double& { return a.ability.axis_negative.z; },
            [](Agent& a) -> double& { return a.ability.response_time; },
            [](Agent& a) -> double& { return a.ability.command_latency; },
            [](Agent& a) -> double& { return a.ability.authority; },
            [](Agent& a) -> double& { return a.spacing; },
            [](Agent& a) -> double& { return a.slot.y; },                   // has_slot false
            [](Agent& a) -> double& { return a.destination.x; },
            [](Agent& a) -> double& { return a.feedback.achieved_acceleration.x; },
            [](Agent& a) -> double& { return a.feedback.stopping_distance; },
    };
    for (const auto state :
         {FlightState::Active, FlightState::Uncontrolled, FlightState::Excluded}) {
        for (const double bad : {nan_value, infinity, -infinity}) {
            for (const auto& field : fields) {
                const Validation v = agent_check([&](Agent& a) {
                    a.state = state;
                    field(a) = bad;
                });
                CHECK(only(v, Problem::NotFinite, Entity::Agent, 55));
            }
        }
    }
    // Several at once are one report.
    CHECK(only(agent_check([](Agent& a) {
        a.position.x = nan_value;
        a.velocity.y = infinity;
        a.ability.max_speed = nan_value;
    }), Problem::NotFinite, Entity::Agent, 55));
}

TEST_CASE("validate: agent orientation, radius and proxy range", "[validate]") {
    CHECK(only(agent_check([](Agent& a) { a.orientation = {0, 0, 0, 0}; }),
               Problem::OrientationNotUnit, Entity::Agent, 55));
    CHECK(only(agent_check([](Agent& a) { a.orientation = {1, 0.01, 0, 0}; }),
               Problem::OrientationNotUnit, Entity::Agent, 55));
    CHECK(only(agent_check([](Agent& a) { a.orientation = {2, 0, 0, 0}; }),
               Problem::OrientationNotUnit, Entity::Agent, 55));
    // Unit to 1e-6 of length.
    CHECK(agent_check([](Agent& a) { a.orientation = {1 + 5e-7, 0, 0, 0}; }).ok());
    CHECK(agent_check([](Agent& a) { a.orientation = {0.5, -0.5, 0.5, -0.5}; }).ok());

    CHECK(only(agent_check([](Agent& a) { a.proxy.radius = 0; }), Problem::RadiusNotPositive,
               Entity::Agent, 55));
    CHECK(only(agent_check([](Agent& a) { a.proxy.radius = -3.3; }),
               Problem::RadiusNotPositive, Entity::Agent, 55));

    // The world has two proxy spheres.
    CHECK(agent_check([](Agent& a) { a.proxy = {3.3, 1, 1}; }).ok());
    CHECK(agent_check([](Agent& a) { a.proxy = {3.3, 99, 0}; }).ok());  // no spheres: unused
    CHECK(only(agent_check([](Agent& a) { a.proxy = {3.3, 1, 2}; }),
               Problem::ProxyRangeInvalid, Entity::Agent, 55));
    CHECK(only(agent_check([](Agent& a) { a.proxy = {3.3, 2, 1}; }),
               Problem::ProxyRangeInvalid, Entity::Agent, 55));
    // first + count must not wrap round to something small.
    CHECK(only(agent_check([](Agent& a) { a.proxy = {3.3, 0xFFFFFFFFu, 2}; }),
               Problem::ProxyRangeInvalid, Entity::Agent, 55));
}

TEST_CASE("validate: ability ranges", "[validate]") {
    const auto bad = [](const std::function<void(Agent&)>& change) {
        return only(agent_check(change), Problem::AbilityOutOfRange, Entity::Agent, 55);
    };
    // An Active agent needs every limit positive.
    CHECK(bad([](Agent& a) { a.ability.max_speed = 0; }));
    CHECK(bad([](Agent& a) { a.ability.max_acceleration = 0; }));
    CHECK(bad([](Agent& a) { a.ability.max_braking = 0; }));
    CHECK(bad([](Agent& a) { a.ability = Ability{}; }));
    CHECK(bad([](Agent& a) { a.ability.max_speed = -1; }));
    // Also when it has lost control for now.
    CHECK(bad([](Agent& a) {
        a.ability.authority = 0;
        a.ability.max_braking = 0;
    }));
    // One that is not ours to fly may leave them at zero, but never negative.
    for (const auto state : {FlightState::Uncontrolled, FlightState::Excluded}) {
        CHECK(agent_check([&](Agent& a) {
            a.state = state;
            a.ability = Ability{};
        }).ok());
        CHECK(bad([&](Agent& a) {
            a.state = state;
            a.ability.max_acceleration = -2;
        }));
    }
    CHECK(bad([](Agent& a) { a.ability.response_time = -0.1; }));
    CHECK(bad([](Agent& a) { a.ability.command_latency = -0.1; }));
    CHECK(bad([](Agent& a) { a.ability.authority = -0.1; }));
    CHECK(bad([](Agent& a) { a.ability.authority = 1.1; }));
    // Axis limits: all six positive once they are switched on.
    CHECK(bad([](Agent& a) {
        a.ability.has_axis_limits = true;
        a.ability.axis_positive = {1, 1, 1};
        a.ability.axis_negative = {1, 0, 1};
    }));
    CHECK(bad([](Agent& a) {
        a.ability.has_axis_limits = true;
        a.ability.axis_positive = {1, -1, 1};
        a.ability.axis_negative = {1, 1, 1};
    }));
    CHECK(agent_check([](Agent& a) {
        a.state = FlightState::Uncontrolled;
        a.ability.has_axis_limits = true;  // zero box on a body that is not planned for
    }).ok());
    // Absurd magnitudes would overflow the arithmetic.
    CHECK(bad([](Agent& a) { a.ability.max_speed = 1e300; }));
    CHECK(agent_check([](Agent& a) { a.ability.max_speed = d::max_magnitude; }).ok());
}

TEST_CASE("validate: agent ranges", "[validate]") {
    const auto bad = [](const std::function<void(Agent&)>& change) {
        return only(agent_check(change), Problem::AgentOutOfRange, Entity::Agent, 55);
    };
    CHECK(bad([](Agent& a) { a.spacing = -1; }));
    CHECK(bad([](Agent& a) { a.state = static_cast<FlightState>(3); }));
    CHECK(bad([](Agent& a) { a.feedback.status = static_cast<PilotStatus>(5); }));
    CHECK(bad([](Agent& a) { a.feedback.stopping_distance = -1; }));
    CHECK(bad([](Agent& a) { a.position.y = 1e13; }));
    CHECK(bad([](Agent& a) { a.velocity.x = -1e300; }));
    CHECK(bad([](Agent& a) { a.proxy.radius = 1e300; }));
    CHECK(agent_check([](Agent& a) { a.position = {1e5, -1e5, 1e5}; }).ok());
}

TEST_CASE("validate: agent command latency", "[validate]") {
    const auto too_long = [](const Validation& v) {
        return only(v, Problem::LatencyTooLong, Entity::Agent, 55);
    };
    // dt = 0.05: four ticks are 0.2 s.
    CHECK(agent_check([](Agent& a) { a.ability.command_latency = 0.2; }).ok());
    CHECK(too_long(agent_check([](Agent& a) { a.ability.command_latency = 0.21; })));
    // It is never planned for a body that gets no order.
    CHECK(agent_check([](Agent& a) {
        a.state = FlightState::Uncontrolled;
        a.ability.command_latency = 5;
    }).ok());

    // The snapshot age counts as latency for every agent.
    World aged = make_world();
    aged.clock.snapshot_age = 0.1;
    CHECK(agent_check([](Agent& a) { a.ability.command_latency = 0.1; }, aged).ok());
    CHECK(too_long(agent_check([](Agent& a) { a.ability.command_latency = 0.11; }, aged)));

    // When the age alone is already too long the clock says so, once; agents do not repeat it.
    World old = make_world();
    old.clock.snapshot_age = 0.25;
    CHECK(agent_check([](Agent& a) { a.ability.command_latency = 0.1; }, old).ok());

    // With an invalid dt there is nothing to count ticks in.
    World broken = make_world();
    broken.clock.dt = 0;
    CHECK(agent_check([](Agent& a) { a.ability.command_latency = 5; }, broken).ok());
}

TEST_CASE("validate: several agent problems come in enumeration order", "[validate]") {
    const Validation v = agent_check([](Agent& a) {
        a.spacing = -1;
        a.ability.authority = 2;
        a.proxy = {0, 5, 5};
        a.orientation = {0, 0, 0, 0};
        a.position.x = nan_value;
        a.ability.command_latency = 1;
    });
    CHECK(is_exactly(v, {{Problem::NotFinite, Entity::Agent, 55},
                         {Problem::LatencyTooLong, Entity::Agent, 55},
                         {Problem::OrientationNotUnit, Entity::Agent, 55},
                         {Problem::RadiusNotPositive, Entity::Agent, 55},
                         {Problem::ProxyRangeInvalid, Entity::Agent, 55},
                         {Problem::AbilityOutOfRange, Entity::Agent, 55},
                         {Problem::AgentOutOfRange, Entity::Agent, 55}}));
    CHECK(v.status() == TickStatus::InvalidInput);
}

// --- groups and styles -----------------------------------------------------------------

TEST_CASE("validate: group ranges", "[validate]") {
    CHECK(group_check([](Group&) {}).ok());
    CHECK(group_check([](Group& g) { g.mode = GroupMode::Escort; }).ok());
    CHECK(group_check([](Group& g) { g.style = Style::precise(); }).ok());

    const auto bad = [](const std::function<void(Group&)>& change) {
        return only(group_check(change), Problem::GroupOutOfRange, Entity::Group, 5);
    };
    CHECK(bad([](Group& g) { g.mode = static_cast<GroupMode>(3); }));
    CHECK(bad([](Group& g) { g.frame.anchor_kind = Entity::Group; }));
    CHECK(bad([](Group& g) { g.frame.anchor_kind = Entity::Waypoint; }));
    CHECK(bad([](Group& g) { g.frame.anchor_kind = static_cast<Entity>(200); }));
    CHECK(bad([](Group& g) { g.standoff = -1; }));
    CHECK(bad([](Group& g) { g.frame.age = -0.1; }));
    CHECK(bad([](Group& g) { g.arrival.position_tolerance = 0; }));
    CHECK(bad([](Group& g) { g.arrival.speed_tolerance = 0; }));
    CHECK(bad([](Group& g) { g.arrival.speed_tolerance = -0.1; }));
    CHECK(bad([](Group& g) { g.arrival.hold_time = -1; }));
    CHECK(group_check([](Group& g) { g.arrival.hold_time = 0; }).ok());
    CHECK(bad([](Group& g) { g.frame.position.x = 1e13; }));

    CHECK(only(group_check([](Group& g) { g.frame.orientation = {0, 0, 0, 0}; }),
               Problem::OrientationNotUnit, Entity::Group, 5));

    // The world has two waypoints.
    CHECK(group_check([](Group& g) {
        g.first_waypoint = 0;
        g.waypoint_count = 2;
    }).ok());
    CHECK(group_check([](Group& g) {
        g.first_waypoint = 50;  // no route: unused
        g.waypoint_count = 0;
    }).ok());
    CHECK(only(group_check([](Group& g) {
        g.first_waypoint = 1;
        g.waypoint_count = 2;
    }), Problem::WaypointRangeInvalid, Entity::Group, 5));
    CHECK(only(group_check([](Group& g) {
        g.first_waypoint = 0xFFFFFFFFu;
        g.waypoint_count = 2;
    }), Problem::WaypointRangeInvalid, Entity::Group, 5));
}

TEST_CASE("validate: nonfinite group data", "[validate]") {
    const std::vector<std::function<double&(Group&)>> fields = {
            [](Group& g) -> double& { return g.frame.position.y; },
            [](Group& g) -> double& { return g.frame.velocity.x; },
            [](Group& g) -> double& { return g.frame.acceleration.z; },
            [](Group& g) -> double& { return g.frame.orientation.x; },
            [](Group& g) -> double& { return g.frame.angular_velocity.y; },
            [](Group& g) -> double& { return g.frame.age; },
            [](Group& g) -> double& { return g.standoff; },
            [](Group& g) -> double& { return g.arrival.position_tolerance; },
            [](Group& g) -> double& { return g.arrival.speed_tolerance; },
            [](Group& g) -> double& { return g.arrival.hold_time; },
    };
    for (const double bad : {nan_value, infinity, -infinity}) {
        for (const auto& field : fields) {
            // Used as a track, hidden behind an anchor, or declared invalid: a number that
            // is not a number is rejected in all three.
            CHECK(only(group_check([&](Group& g) { field(g) = bad; }), Problem::NotFinite,
                       Entity::Group, 5));
            CHECK(only(group_check([&](Group& g) {
                g.frame.anchor_kind = Entity::Contact;
                g.frame.anchor = 9;
                field(g) = bad;
            }), Problem::NotFinite, Entity::Group, 5));
            CHECK(only(group_check([&](Group& g) {
                g.frame.valid = false;
                field(g) = bad;
            }), Problem::NotFinite, Entity::Group, 5));
        }
    }
}

TEST_CASE("validate: an unused track is not range-checked", "[validate]") {
    const auto junk = [](Group& g) {
        g.frame.orientation = {0, 0, 0, 0};
        g.frame.age = -5;
        g.frame.position = {1e30, 0, 0};
    };
    CHECK(group_check([&](Group& g) {
        junk(g);
        g.frame.valid = false;
    }).ok());
    CHECK(group_check([&](Group& g) {
        junk(g);
        g.frame.anchor_kind = Entity::Agent;
        g.frame.anchor = 101;
    }).ok());
    CHECK_FALSE(group_check(junk).ok());
}

TEST_CASE("validate: style ranges", "[validate]") {
    CHECK(style_check([](Style&) {}).ok());
    Validation precise;
    d::check_style(Style::precise(), 5, precise);
    CHECK(precise.ok());

    const auto bad = [](const std::function<void(Style&)>& change) {
        return only(style_check(change), Problem::StyleOutOfRange, Entity::Group, 5);
    };
    const auto good = [](const std::function<void(Style&)>& change) {
        return style_check(change).ok();
    };
    CHECK(bad([](Style& s) { s.spacing = 0; }));
    CHECK(bad([](Style& s) { s.spacing = -1; }));
    CHECK(bad([](Style& s) {
        s.spacing = 1.1e4;
        s.neighbor_range = 2e4;
    }));
    CHECK(good([](Style& s) {
        s.spacing = 1e4;
        s.neighbor_range = 1e4;
    }));
    CHECK(bad([](Style& s) { s.neighbor_range = 11.9; }));  // below spacing
    CHECK(bad([](Style& s) { s.neighbor_range = 1.1e5; }));
    CHECK(good([](Style& s) { s.neighbor_range = 12; }));
    for (const auto member : {&Style::cohesion, &Style::alignment, &Style::separation,
                              &Style::rigidity, &Style::variation}) {
        CHECK(good([&](Style& s) { s.*member = 0; }));
        CHECK(good([&](Style& s) { s.*member = 1; }));
        CHECK(bad([&](Style& s) { s.*member = -0.01; }));
        CHECK(bad([&](Style& s) { s.*member = 1.01; }));
    }
    CHECK(good([](Style& s) { s.stiffness = 0.2; }));
    CHECK(good([](Style& s) { s.stiffness = 4; }));
    CHECK(bad([](Style& s) { s.stiffness = 0.19; }));
    CHECK(bad([](Style& s) { s.stiffness = 4.1; }));
    CHECK(good([](Style& s) { s.cruise_speed = 5; }));
    CHECK(good([](Style& s) { s.cruise_speed = infinity; }));
    CHECK(bad([](Style& s) { s.cruise_speed = 0; }));
    CHECK(bad([](Style& s) { s.cruise_speed = -5; }));
    CHECK(good([](Style& s) { s.response_time = 0.1; }));
    CHECK(good([](Style& s) { s.response_time = 10; }));
    CHECK(bad([](Style& s) { s.response_time = 0.09; }));
    CHECK(bad([](Style& s) { s.response_time = 10.1; }));
    CHECK(good([](Style& s) {
        s.berth_inner = 0;
        s.berth_outer = 0;
    }));
    CHECK(good([](Style& s) {
        s.berth_inner = 1e5;
        s.berth_outer = 1e5;
    }));
    CHECK(bad([](Style& s) { s.berth_inner = -1; }));
    CHECK(bad([](Style& s) { s.berth_inner = 61; }));  // above berth_outer
    CHECK(bad([](Style& s) { s.berth_outer = 1.1e5; }));

    // Not a number; and the one infinity that is allowed is the positive one.
    for (const auto member :
         {&Style::spacing, &Style::neighbor_range, &Style::cohesion, &Style::alignment,
          &Style::separation, &Style::stiffness, &Style::rigidity, &Style::cruise_speed,
          &Style::response_time, &Style::variation, &Style::berth_inner,
          &Style::berth_outer}) {
        CHECK(has(style_check([&](Style& s) { s.*member = nan_value; }), Problem::NotFinite,
                  Entity::Group, 5));
        CHECK(has(style_check([&](Style& s) { s.*member = -infinity; }), Problem::NotFinite,
                  Entity::Group, 5));
        if (member != &Style::cruise_speed) {
            CHECK(has(style_check([&](Style& s) { s.*member = infinity; }),
                      Problem::NotFinite, Entity::Group, 5));
        }
    }
    static_assert(sizeof(Style) == 12 * sizeof(double));

    // check_group reports the style of its group, under the group's id.
    CHECK(only(group_check([](Group& g) { g.style.rigidity = 2; }), Problem::StyleOutOfRange,
               Entity::Group, 5));
    CHECK(is_exactly(group_check([](Group& g) {
        g.style.cohesion = nan_value;
        g.style.rigidity = 2;
        g.standoff = -1;
    }), {{Problem::NotFinite, Entity::Group, 5},
         {Problem::GroupOutOfRange, Entity::Group, 5},
         {Problem::StyleOutOfRange, Entity::Group, 5}}));
}

// --- contacts, waypoints, proxy spheres ------------------------------------------------

TEST_CASE("validate: contact checks", "[validate]") {
    CHECK(contact_check([](Contact&) {}).ok());
    CHECK(contact_check([](Contact& c) {
        c.kind = ContactKind::Traffic;
        c.velocity = {10, 0, 0};
        c.margin = 2;
        c.age = 0.4;
        c.velocity_uncertainty = 0.5;
        c.acceleration_bound = 0.2;
        c.proxy = {8, 0, 2};
    }).ok());

    const auto bad = [](const std::function<void(Contact&)>& change) {
        return only(contact_check(change), Problem::ContactOutOfRange, Entity::Contact, 77);
    };
    CHECK(bad([](Contact& c) { c.kind = static_cast<ContactKind>(2); }));
    CHECK(bad([](Contact& c) { c.margin = -1; }));
    CHECK(bad([](Contact& c) { c.age = -0.1; }));
    CHECK(bad([](Contact& c) { c.velocity_uncertainty = -0.1; }));
    CHECK(bad([](Contact& c) { c.acceleration_bound = -0.1; }));
    CHECK(bad([](Contact& c) { c.position.z = -1e13; }));

    CHECK(only(contact_check([](Contact& c) { c.orientation = {0.9, 0, 0, 0}; }),
               Problem::OrientationNotUnit, Entity::Contact, 77));
    CHECK(only(contact_check([](Contact& c) { c.proxy.radius = 0; }),
               Problem::RadiusNotPositive, Entity::Contact, 77));
    CHECK(only(contact_check([](Contact& c) { c.proxy.radius = -42; }),
               Problem::RadiusNotPositive, Entity::Contact, 77));
    CHECK(only(contact_check([](Contact& c) { c.proxy = {42, 0, 3}; }),
               Problem::ProxyRangeInvalid, Entity::Contact, 77));

    const std::vector<std::function<double&(Contact&)>> fields = {
            [](Contact& c) -> double& { return c.position.x; },
            [](Contact& c) -> double& { return c.velocity.z; },
            [](Contact& c) -> double& { return c.orientation.z; },
            [](Contact& c) -> double& { return c.angular_velocity.x; },
            [](Contact& c) -> double& { return c.proxy.radius; },
            [](Contact& c) -> double& { return c.margin; },
            [](Contact& c) -> double& { return c.age; },
            [](Contact& c) -> double& { return c.velocity_uncertainty; },
            [](Contact& c) -> double& { return c.acceleration_bound; },
    };
    for (const double value : {nan_value, infinity, -infinity}) {
        for (const auto& field : fields) {
            CHECK(only(contact_check([&](Contact& c) { field(c) = value; }),
                       Problem::NotFinite, Entity::Contact, 77));
        }
    }
}

TEST_CASE("validate: waypoint checks", "[validate]") {
    const auto check = [](const Waypoint& waypoint) {
        Validation v;
        d::check_waypoint(waypoint, 3, v);
        return v;
    };
    CHECK(check(Waypoint{}).ok());  // no corridor, no cap: both infinite
    CHECK(check(Waypoint{{1, 2, 3}, 30, 8}).ok());

    const Id index = 3;
    CHECK(only(check(Waypoint{{0, 0, 0}, 0, 8}), Problem::WaypointOutOfRange,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{0, 0, 0}, -30, 8}), Problem::WaypointOutOfRange,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{0, 0, 0}, 30, 0}), Problem::WaypointOutOfRange,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{0, 0, 0}, 30, -1}), Problem::WaypointOutOfRange,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{1e13, 0, 0}, 30, 8}), Problem::WaypointOutOfRange,
               Entity::Waypoint, index));

    CHECK(only(check(Waypoint{{nan_value, 0, 0}, 30, 8}), Problem::NotFinite,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{0, infinity, 0}, 30, 8}), Problem::NotFinite,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{0, 0, 0}, nan_value, 8}), Problem::NotFinite,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{0, 0, 0}, 30, nan_value}), Problem::NotFinite,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{0, 0, 0}, -infinity, 8}), Problem::NotFinite,
               Entity::Waypoint, index));
    CHECK(only(check(Waypoint{{0, 0, 0}, 30, -infinity}), Problem::NotFinite,
               Entity::Waypoint, index));
}

TEST_CASE("validate: proxy sphere checks", "[validate]") {
    const auto check = [](const ProxySphere& sphere) {
        Validation v;
        d::check_proxy_sphere(sphere, 4, v);
        return v;
    };
    const Id index = 4;
    CHECK(check(ProxySphere{{1, 2, 3}, 0.5}).ok());
    CHECK(only(check(ProxySphere{}), Problem::RadiusNotPositive, Entity::ProxySphere, index));
    CHECK(only(check(ProxySphere{{0, 0, 0}, -1}), Problem::RadiusNotPositive,
               Entity::ProxySphere, index));
    CHECK(only(check(ProxySphere{{0, 0, 0}, nan_value}), Problem::NotFinite,
               Entity::ProxySphere, index));
    CHECK(only(check(ProxySphere{{0, 0, 0}, infinity}), Problem::NotFinite,
               Entity::ProxySphere, index));
    CHECK(only(check(ProxySphere{{0, nan_value, 0}, 1}), Problem::NotFinite,
               Entity::ProxySphere, index));
    CHECK(only(check(ProxySphere{{-infinity, 0, 0}, 1}), Problem::NotFinite,
               Entity::ProxySphere, index));
    // No OutOfRange problem exists for a sphere: an absurd one is a bad proxy range.
    CHECK(only(check(ProxySphere{{1e300, 0, 0}, 1}), Problem::ProxyRangeInvalid,
               Entity::ProxySphere, index));
    CHECK(only(check(ProxySphere{{0, 0, 0}, 1e300}), Problem::ProxyRangeInvalid,
               Entity::ProxySphere, index));
}

// --- ids -------------------------------------------------------------------------------

namespace {

Validation ids_check(const World& w) {
    Validation v;
    d::check_ids(w.snapshot(), {}, {}, {}, v);
    return v;
}

}  // namespace

TEST_CASE("validate: ids without scratch", "[validate]") {
    World w = make_world();
    CHECK(ids_check(w).ok());
    CHECK(ids_check(World{}).ok());

    SECTION("the kinds have separate id spaces") {
        w.agents[0].id = 9;
        w.groups[0].id = 9;  // contact 9 exists as well
        CHECK(ids_check(w).ok());
    }
    SECTION("duplicate agent") {
        w.agents[3].id = 101;
        CHECK(only(ids_check(w), Problem::DuplicateId, Entity::Agent, 101));
    }
    SECTION("duplicate group") {
        w.groups[1].id = 1;
        CHECK(only(ids_check(w), Problem::DuplicateId, Entity::Group, 1));
    }
    SECTION("duplicate contact") {
        w.contacts[0].id = 10;
        CHECK(only(ids_check(w), Problem::DuplicateId, Entity::Contact, 10));
    }
    SECTION("an id that occurs many times is one report") {
        for (Agent& agent : w.agents) {
            agent.id = 5;
        }
        CHECK(only(ids_check(w), Problem::DuplicateId, Entity::Agent, 5));
    }
    SECTION("several duplicated ids come ascending, whatever the array order") {
        w.agents = {make_agent(30), make_agent(10), make_agent(20), make_agent(10),
                    make_agent(30), make_agent(5),  make_agent(20), make_agent(30)};
        CHECK(is_exactly(ids_check(w), {{Problem::DuplicateId, Entity::Agent, 10},
                                        {Problem::DuplicateId, Entity::Agent, 20},
                                        {Problem::DuplicateId, Entity::Agent, 30}}));
    }
    SECTION("no_id is invalid, once per kind, and not a duplicate") {
        w.agents[0].id = no_id;
        w.agents[2].id = no_id;
        w.groups[0].id = no_id;
        w.contacts[1].id = no_id;
        CHECK(is_exactly(ids_check(w), {{Problem::InvalidId, Entity::Agent, no_id},
                                        {Problem::InvalidId, Entity::Group, no_id},
                                        {Problem::InvalidId, Entity::Contact, no_id}}));
    }
    SECTION("duplicates first, then the invalid id") {
        w.agents = {make_agent(no_id), make_agent(4), make_agent(4)};
        CHECK(is_exactly(ids_check(w), {{Problem::DuplicateId, Entity::Agent, 4},
                                        {Problem::InvalidId, Entity::Agent, no_id}}));
    }
    SECTION("zero and the largest valid id are ordinary ids") {
        w.agents = {make_agent(no_id - 1), make_agent(0)};
        CHECK(ids_check(w).ok());
    }
    SECTION("scratch of the wrong size is ignored and left alone") {
        w.agents[3].id = 101;
        std::vector<std::uint32_t> wrong = {7, 7};
        Validation v;
        d::check_ids(w.snapshot(), wrong, {}, {}, v);
        CHECK(only(v, Problem::DuplicateId, Entity::Agent, 101));
        CHECK(wrong == std::vector<std::uint32_t>{7, 7});
    }
}

TEST_CASE("validate: ids with order scratch", "[validate][integration]") {
    if (!canonical_is_implemented()) {
        SKIP("module canonical is still a stub (order_by_id)");
    }
    World w = make_world();
    w.agents = {make_agent(30), make_agent(10), make_agent(20), make_agent(10),
                make_agent(no_id), make_agent(30)};
    w.groups[1].id = 1;
    std::vector<std::uint32_t> agent_order(w.agents.size(), 0);
    std::vector<std::uint32_t> group_order(w.groups.size(), 0);
    std::vector<std::uint32_t> contact_order(w.contacts.size(), 0);
    Validation v;
    d::check_ids(w.snapshot(), agent_order, group_order, contact_order, v);
    CHECK(is_exactly(v, {{Problem::DuplicateId, Entity::Agent, 10},
                         {Problem::DuplicateId, Entity::Agent, 30},
                         {Problem::InvalidId, Entity::Agent, no_id},
                         {Problem::DuplicateId, Entity::Group, 1}}));
    // The scratch holds the canonical order afterwards.
    CHECK(agent_order == std::vector<std::uint32_t>{1, 3, 2, 0, 5, 4});
    CHECK(contact_order == std::vector<std::uint32_t>{0, 1});

    // The same reports as without scratch.
    Validation plain;
    d::check_ids(w.snapshot(), {}, {}, {}, plain);
    CHECK(plain.count == v.count);
    CHECK(plain.problems == v.problems);
}

// --- capacity and storage --------------------------------------------------------------

TEST_CASE("validate: capacity against Memory", "[validate]") {
    const auto memory = fresh_memory();
    World w = make_world();

    SECTION("required is always filled") {
        Validation v;
        d::check_capacity(w.snapshot(), *memory, v);
        CHECK(v.ok());
        CHECK(v.required == Limits{4, 2, 2, 2});
        CHECK(v.required_workspace_bytes == workspace_bytes(Limits{4, 2, 2, 2}));
        CHECK(v.required_output == 4);
    }
    SECTION("exactly max_agents and max_groups fit") {
        w.agents.assign(max_agents, make_agent(1));
        w.groups.assign(max_groups, make_group(1));
        Validation v;
        d::check_capacity(w.snapshot(), *memory, v);
        CHECK(v.ok());
    }
    SECTION("too many agents") {
        w.agents.assign(max_agents + 1, make_agent(1));
        Validation v;
        d::check_capacity(w.snapshot(), *memory, v);
        CHECK(only(v, Problem::TooManyAgents, Entity::Memory));
        CHECK(v.status() == TickStatus::CapacityExceeded);
        CHECK(v.required.agents == max_agents + 1);
        CHECK(v.required_output == max_agents + 1);
    }
    SECTION("too many groups") {
        w.groups.assign(max_groups + 1, make_group(1));
        Validation v;
        d::check_capacity(w.snapshot(), *memory, v);
        CHECK(only(v, Problem::TooManyGroups, Entity::Memory));
        CHECK(v.status() == TickStatus::CapacityExceeded);
        CHECK(v.required.groups == max_groups + 1);
    }
    SECTION("both") {
        w.agents.assign(max_agents + 1, make_agent(1));
        w.groups.assign(max_groups + 1, make_group(1));
        Validation v;
        d::check_capacity(w.snapshot(), *memory, v);
        CHECK(is_exactly(v, {{Problem::TooManyAgents, Entity::Memory, no_id},
                             {Problem::TooManyGroups, Entity::Memory, no_id}}));
    }
    SECTION("agents that are remembered but gone still need event room") {
        auto remembered = started_memory(w.clock);
        remembered->agent_count = 20;
        CHECK(d::required_limits(w.snapshot(), *remembered) == Limits{20, 2, 2, 2});
        Validation v;
        d::check_capacity(w.snapshot(), *remembered, v);
        CHECK(v.ok());
        CHECK(v.required.agents == 20);
        CHECK(v.required_output == 4);  // one order per agent in the snapshot
        CHECK(v.required_workspace_bytes == workspace_bytes(Limits{20, 2, 2, 2}));

        // A Memory that is rejected is not read for it.
        remembered->version = memory_version + 1;
        CHECK(d::required_limits(w.snapshot(), *remembered) == Limits{4, 2, 2, 2});
    }
}

TEST_CASE("validate: insufficient workspace and output", "[validate]") {
    const auto memory = fresh_memory();
    const World w = make_world();
    const Snapshot s = w.snapshot();

    SECTION("unbound workspace") {
        const Workspace unbound;
        Validation v;
        d::check_storage(s, *memory, unbound, 4, v);
        CHECK(only(v, Problem::WorkspaceUnbound, Entity::Workspace));
        CHECK(v.status() == TickStatus::CapacityExceeded);
        CHECK(v.required == Limits{4, 2, 2, 2});
        CHECK(v.required_workspace_bytes == workspace_bytes(Limits{4, 2, 2, 2}));
        CHECK(v.required_output == 4);
    }
    SECTION("unbound workspace and too few output slots") {
        const Workspace unbound;
        Validation v;
        d::check_storage(s, *memory, unbound, 3, v);
        CHECK(is_exactly(v, {{Problem::WorkspaceUnbound, Entity::Workspace, no_id},
                             {Problem::OutputTooSmall, Entity::Output, no_id}}));
        CHECK(v.status() == TickStatus::CapacityExceeded);
    }
    SECTION("an empty snapshot needs no output") {
        const World empty;
        const Workspace unbound;
        Validation v;
        d::check_storage(empty.snapshot(), *memory, unbound, 0, v);
        CHECK(only(v, Problem::WorkspaceUnbound, Entity::Workspace));
        CHECK(v.required_output == 0);
    }
}

TEST_CASE("validate: a bound workspace", "[validate][integration]") {
    const auto memory = fresh_memory();
    const World w = make_world();
    const Snapshot s = w.snapshot();
    std::vector<std::byte> storage;
    Workspace workspace;
    if (!try_bind(workspace, storage, Limits{4, 2, 2, 2})) {
        SKIP("module arena is still a stub (Workspace::bind)");
    }

    SECTION("bound for exactly the snapshot") {
        Validation v;
        d::check_storage(s, *memory, workspace, 4, v);
        CHECK(v.ok());
        CHECK(validate(s, Config{}, *memory, workspace, 4).ok());
        CHECK(validate(s, Config{}, *memory, workspace, 100).ok());
    }
    SECTION("too few output slots") {
        Validation v;
        d::check_storage(s, *memory, workspace, 3, v);
        CHECK(only(v, Problem::OutputTooSmall, Entity::Output));
    }
    SECTION("each limit is checked") {
        for (const Limits& small : {Limits{3, 2, 2, 2}, Limits{4, 1, 2, 2}, Limits{4, 2, 1, 2},
                                    Limits{4, 2, 2, 1}, Limits{}}) {
            std::vector<std::byte> small_storage;
            Workspace small_workspace;
            REQUIRE(try_bind(small_workspace, small_storage, small));
            Validation v;
            d::check_storage(s, *memory, small_workspace, 4, v);
            CHECK(only(v, Problem::WorkspaceTooSmall, Entity::Workspace));
            CHECK(v.status() == TickStatus::CapacityExceeded);
            CHECK(v.required == Limits{4, 2, 2, 2});
        }
    }
    SECTION("bound for the snapshot but not for what Memory remembers") {
        auto remembered = started_memory(w.clock);
        remembered->agent_count = 5;
        Validation v;
        d::check_storage(s, *remembered, workspace, 4, v);
        CHECK(only(v, Problem::WorkspaceTooSmall, Entity::Workspace));
        CHECK(v.required.agents == 5);
    }
}

// --- validate() ------------------------------------------------------------------------

TEST_CASE("validate: a valid snapshot", "[validate]") {
    const World w = make_world();
    const auto memory = fresh_memory();
    const Validation v = validate(w.snapshot(), Config{}, *memory);
    CHECK(v.ok());
    CHECK(v.count == 0);
    CHECK(v.status() == TickStatus::Ok);
    CHECK(v.required == Limits{4, 2, 2, 2});
    CHECK(v.required_workspace_bytes == workspace_bytes(Limits{4, 2, 2, 2}));
    CHECK(v.required_output == 4);

    const auto started = started_memory(w.clock);
    CHECK(validate(w.snapshot(), Config{}, *started).ok());
}

TEST_CASE("validate: empty worlds, empty groups and a single drone are valid", "[validate]") {
    const auto memory = fresh_memory();
    World empty;
    empty.clock.dt = 0.05;
    const Validation none = validate(empty.snapshot(), Config{}, *memory);
    CHECK(none.ok());
    CHECK(none.required == Limits{});
    CHECK(none.required_workspace_bytes == workspace_bytes_fixed);

    World groups_only = empty;
    groups_only.groups = {make_group(1), make_group(2)};
    CHECK(validate(groups_only.snapshot(), Config{}, *memory).ok());

    World single = empty;
    single.agents = {make_agent(1)};
    CHECK(validate(single.snapshot(), Config{}, *memory).ok());

    // Unknown group, unknown anchor, no track: all handled inside a committed tick.
    World lost = empty;
    lost.agents = {make_agent(1, 99), make_agent(2, 5), make_agent(3, 6)};
    lost.groups = {make_group(5), make_group(6)};
    lost.groups[0].frame.anchor_kind = Entity::Contact;
    lost.groups[0].frame.anchor = 1234;
    lost.groups[1].frame.valid = false;
    CHECK(validate(lost.snapshot(), Config{}, *memory).ok());

    // Coincident centres are an UnavoidableConflict, not a rejection.
    World stacked = empty;
    stacked.agents = {make_agent(1), make_agent(2)};
    stacked.agents[1].position = stacked.agents[0].position;
    CHECK(validate(stacked.snapshot(), Config{}, *memory).ok());
}

TEST_CASE("validate: problems are listed in canonical order", "[validate]") {
    World w = make_world();
    w.clock.dt = -1;                                     // clock
    Config config;
    config.safety.speed_fraction = 3;                    // config
    auto memory = fresh_memory();
    memory->version = 99;                                // memory
    w.groups.assign(max_groups + 1, make_group(1));      // capacity; and a duplicate group id
    w.agents[2].id = 101;                                // ids: agent 101 twice
    w.agents[1].spacing = -1;                            // agent 102
    w.agents[0].proxy.radius = 0;                        // agent 101
    w.agents[3].velocity.x = nan_value;                  // agent 104
    w.groups[4].standoff = -1;                           // group 1
    w.contacts[1].margin = -1;                           // contact 10
    w.contacts[0].age = nan_value;                       // contact 9
    w.waypoints[1].speed_cap = 0;                        // waypoint 1
    w.spheres[0].radius = -1;                            // proxy sphere 0
    w.spheres[1].center.x = nan_value;                   // proxy sphere 1

    const Workspace unbound;
    const Validation v = validate(w.snapshot(), config, *memory, unbound, 1);
    CHECK(is_exactly(v, {{Problem::DtNotPositive, Entity::Clock, no_id},
                         {Problem::ConfigOutOfRange, Entity::Config, no_id},
                         {Problem::MemoryVersionMismatch, Entity::Memory, no_id},
                         {Problem::TooManyGroups, Entity::Memory, no_id},
                         {Problem::WorkspaceUnbound, Entity::Workspace, no_id},
                         {Problem::OutputTooSmall, Entity::Output, no_id},
                         {Problem::DuplicateId, Entity::Agent, 101},
                         {Problem::DuplicateId, Entity::Group, 1},
                         {Problem::RadiusNotPositive, Entity::Agent, 101},
                         {Problem::AgentOutOfRange, Entity::Agent, 102},
                         {Problem::NotFinite, Entity::Agent, 104},
                         {Problem::GroupOutOfRange, Entity::Group, 1},
                         {Problem::NotFinite, Entity::Contact, 9},
                         {Problem::ContactOutOfRange, Entity::Contact, 10},
                         {Problem::WaypointOutOfRange, Entity::Waypoint, 1},
                         {Problem::RadiusNotPositive, Entity::ProxySphere, 0},
                         {Problem::NotFinite, Entity::ProxySphere, 1}}));
    CHECK(v.status() == TickStatus::InvalidInput);

    // Without a workspace the same list minus the two storage entries.
    const Validation plain = validate(w.snapshot(), config, *memory);
    CHECK(plain.count == v.count - 2);
    CHECK_FALSE(has(plain, Problem::WorkspaceUnbound, Entity::Workspace));
    CHECK_FALSE(has(plain, Problem::OutputTooSmall, Entity::Output));
    CHECK(plain.problems[4] == v.problems[6]);
}

TEST_CASE("validate: capacity alone gives CapacityExceeded", "[validate]") {
    World w = make_world();
    const auto memory = fresh_memory();
    const Workspace unbound;

    Validation v = validate(w.snapshot(), Config{}, *memory, unbound, 4);
    CHECK(only(v, Problem::WorkspaceUnbound, Entity::Workspace));
    CHECK(v.status() == TickStatus::CapacityExceeded);

    v = validate(w.snapshot(), Config{}, *memory, unbound, 0);
    CHECK(v.count == 2);
    CHECK(v.status() == TickStatus::CapacityExceeded);

    // Too many agents, each with an id of its own so that nothing else is wrong.
    w.agents.clear();
    for (std::size_t k = 0; k <= max_agents; ++k) {
        w.agents.push_back(make_agent(Id{k}));
    }
    v = validate(w.snapshot(), Config{}, *memory);
    CHECK(only(v, Problem::TooManyAgents, Entity::Memory));
    CHECK(v.status() == TickStatus::CapacityExceeded);
    CHECK(v.required.agents == max_agents + 1);

    // One input problem on top makes it InvalidInput.
    w.agents[7].proxy.radius = 0;
    v = validate(w.snapshot(), Config{}, *memory);
    CHECK(v.count == 2);
    CHECK(v.status() == TickStatus::InvalidInput);
}

TEST_CASE("validate: the result does not depend on array order", "[validate]") {
    // Several problems spread over the entities, then every rotation and a reversal of the
    // arrays: the Validation must be identical, member for member.
    World w = make_world();
    w.agents.push_back(make_agent(100));
    w.agents.push_back(make_agent(107));
    w.agents.push_back(make_agent(107));
    w.agents.push_back(make_agent(no_id));
    w.agents[0].spacing = -1;
    w.agents[2].orientation = {0, 0, 0, 0};
    w.agents[4].position.x = nan_value;
    w.agents[5].proxy.radius = -1;       // one of the two 107s
    w.agents[6].ability.authority = 7;   // the other
    w.groups.push_back(make_group(0));
    w.groups[1].style.rigidity = 5;
    w.groups[2].arrival.hold_time = -1;
    w.contacts.push_back(make_contact(3));
    w.contacts[0].margin = -1;
    w.contacts[2].proxy.radius = 0;
    const auto memory = fresh_memory();

    const Validation reference = validate(w.snapshot(), Config{}, *memory);
    CHECK(is_exactly(reference, {{Problem::DuplicateId, Entity::Agent, 107},
                                 {Problem::InvalidId, Entity::Agent, no_id},
                                 {Problem::NotFinite, Entity::Agent, 100},
                                 {Problem::AgentOutOfRange, Entity::Agent, 101},
                                 {Problem::OrientationNotUnit, Entity::Agent, 103},
                                 {Problem::RadiusNotPositive, Entity::Agent, 107},
                                 {Problem::AbilityOutOfRange, Entity::Agent, 107},
                                 {Problem::GroupOutOfRange, Entity::Group, 0},
                                 {Problem::StyleOutOfRange, Entity::Group, 2},
                                 {Problem::RadiusNotPositive, Entity::Contact, 3},
                                 {Problem::ContactOutOfRange, Entity::Contact, 9}}));

    const auto same = [&](const World& shuffled) {
        const Validation v = validate(shuffled.snapshot(), Config{}, *memory);
        return v.count == reference.count && v.problems == reference.problems &&
               v.required == reference.required &&
               v.required_workspace_bytes == reference.required_workspace_bytes &&
               v.required_output == reference.required_output;
    };
    World shuffled = w;
    for (std::size_t turn = 0; turn < w.agents.size(); ++turn) {
        std::rotate(shuffled.agents.begin(), shuffled.agents.begin() + 1, shuffled.agents.end());
        std::rotate(shuffled.groups.begin(), shuffled.groups.begin() + 1, shuffled.groups.end());
        std::rotate(shuffled.contacts.begin(), shuffled.contacts.begin() + 1,
                    shuffled.contacts.end());
        CHECK(same(shuffled));
    }
    std::reverse(shuffled.agents.begin(), shuffled.agents.end());
    std::reverse(shuffled.groups.begin(), shuffled.groups.end());
    std::reverse(shuffled.contacts.begin(), shuffled.contacts.end());
    CHECK(same(shuffled));
    std::sort(shuffled.agents.begin(), shuffled.agents.end(),
              [](const Agent& a, const Agent& b) { return a.id < b.id; });
    CHECK(same(shuffled));
}

TEST_CASE("validate: more problems than can be listed", "[validate]") {
    World w = make_world();
    w.agents.clear();
    const std::uint32_t total = 100;
    for (std::uint32_t k = 0; k < total; ++k) {
        Agent agent = make_agent(Id{1000} - k);  // descending ids in the array
        agent.proxy.radius = 0;
        w.agents.push_back(agent);
    }
    const auto memory = fresh_memory();
    const Validation v = validate(w.snapshot(), Config{}, *memory);
    CHECK(v.count == total);
    CHECK(v.status() == TickStatus::InvalidInput);
    // The first max_problems in ascending id.
    for (std::uint32_t k = 0; k < max_problems; ++k) {
        const Id id = Id{1000} - (total - 1) + k;
        CHECK(v.problems[k] == ProblemReport{Problem::RadiusNotPositive, Entity::Agent, id});
    }
}

TEST_CASE("validate: check_snapshot with order scratch matches validate()",
          "[validate][integration]") {
    if (!canonical_is_implemented()) {
        SKIP("module canonical is still a stub (order_by_id)");
    }
    World w = make_world();
    w.agents = {make_agent(30), make_agent(10), make_agent(20), make_agent(10),
                make_agent(no_id), make_agent(5)};
    w.agents[0].spacing = -1;
    w.agents[1].proxy.radius = 0;
    w.agents[3].velocity.x = nan_value;
    w.groups = {make_group(8), make_group(2)};
    w.groups[0].standoff = -1;
    w.contacts = {make_contact(4), make_contact(1)};
    w.contacts[1].margin = -1;
    const auto memory = fresh_memory();
    const Snapshot s = w.snapshot();

    std::vector<std::uint32_t> agent_order(w.agents.size(), 0);
    std::vector<std::uint32_t> group_order(w.groups.size(), 0);
    std::vector<std::uint32_t> contact_order(w.contacts.size(), 0);
    Validation with_scratch;
    d::check_snapshot(s, Config{}, *memory, nullptr, 0, agent_order, group_order, contact_order,
                      with_scratch);
    const Validation plain = validate(s, Config{}, *memory);
    CHECK(plain.count == 7);
    CHECK(with_scratch.count == plain.count);
    CHECK(with_scratch.problems == plain.problems);
    CHECK(with_scratch.required == plain.required);
    CHECK(agent_order == std::vector<std::uint32_t>{5, 1, 3, 2, 0, 4});
    CHECK(group_order == std::vector<std::uint32_t>{1, 0});
    CHECK(contact_order == std::vector<std::uint32_t>{1, 0});
}

TEST_CASE("validate: every problem has a description", "[validate]") {
    for (unsigned p = 0; p <= static_cast<unsigned>(Problem::OutputTooSmall); ++p) {
        const char* text = describe(static_cast<Problem>(p));
        REQUIRE(text != nullptr);
        CHECK(text[0] != '\0');
    }
}
