// step() end to end: the whole pipeline behind the public interface, driven by a small
// acceleration-limited point-mass pilot that follows flightweave::reference().
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "flightweave/flightweave.h"

using namespace flightweave;

namespace {

bool finite(double x) { return std::isfinite(x); }
bool finite(Vec3 v) { return finite(v.x) && finite(v.y) && finite(v.z); }

// Every number of an order that must be finite (the three diagnosis times and gaps may be
// infinite by contract, but never NaN).
bool well_formed(const Guidance& g) {
    const bool numbers = finite(g.velocity) && finite(g.acceleration) && finite(g.commit_time) &&
                         finite(g.target_position) && finite(g.target_velocity) &&
                         finite(g.target_acceleration) && finite(g.target_offset) &&
                         finite(g.position_tolerance) && finite(g.velocity_tolerance) &&
                         finite(g.control_point) && finite(g.speed_cap) &&
                         finite(g.acceleration_cap) && finite(g.rest_velocity) &&
                         finite(g.fallback_brake);
    const bool diagnosis = !std::isnan(g.time_to_closest) && !std::isnan(g.closest_gap) &&
                           !std::isnan(g.time_to_violation);
    return numbers && diagnosis && g.valid_until_tick >= g.issued_tick;
}

// A world, its bodies and one coordinator. Bodies are point masses flown by a pilot that
// follows the reference motion of the last order at three physics steps per tick, within the
// agent's own acceleration limit.
struct Flight {
    static constexpr double dt = 0.05;
    static constexpr int substeps = 3;

    std::vector<Agent> agents;      // in id order here; `order` permutes what step() sees
    std::vector<Group> groups;
    std::vector<Contact> contacts;
    std::vector<std::size_t> agent_permutation;  // empty: as stored
    bool reverse_groups = false;
    bool reverse_contacts = false;

    Config config{};
    std::vector<Memory> memory = std::vector<Memory>(2);  // off the stack: a quarter megabyte
    int current = 0;
    std::vector<std::byte> storage;
    Workspace workspace;
    std::vector<Guidance> orders;       // ascending id, as written by step()
    std::vector<Guidance> in_force;     // per agent in `agents` order
    std::vector<double> order_age;      // s since each order in force was issued
    Tick tick = 0;
    std::uint64_t seed = 11;
    Result last{};

    void bind() {
        Limits limits;
        limits.agents = static_cast<std::uint32_t>(agents.size());
        limits.groups = static_cast<std::uint32_t>(groups.size());
        limits.contacts = static_cast<std::uint32_t>(contacts.size());
        storage.assign(workspace_bytes(limits) + 1, std::byte{0});
        // Deliberately misaligned storage: any alignment will do.
        REQUIRE(workspace.bind(std::span<std::byte>(storage).subspan(1), limits));
        orders.assign(agents.size(), Guidance{});
        in_force.assign(agents.size(), Guidance{});
        order_age.assign(agents.size(), 0.0);
    }

    const Memory& state() const { return memory[static_cast<std::size_t>(current)]; }

    // One coordination tick: snapshot, step, then one period of flight.
    Result advance() {
        ++tick;
        std::vector<Agent> seen;
        if (agent_permutation.empty()) {
            seen = agents;
        } else {
            for (std::size_t k : agent_permutation) seen.push_back(agents[k]);
        }
        std::vector<Group> seen_groups = groups;
        std::vector<Contact> seen_contacts = contacts;
        if (reverse_groups) std::reverse(seen_groups.begin(), seen_groups.end());
        if (reverse_contacts) std::reverse(seen_contacts.begin(), seen_contacts.end());

        Snapshot world;
        world.clock.tick = tick;
        world.clock.dt = dt;
        world.clock.seed = seed;
        world.agents = seen;
        world.groups = seen_groups;
        world.contacts = seen_contacts;

        const int from = current;
        const int to = 1 - current;
        last = step(world, config, memory[static_cast<std::size_t>(from)],
                    memory[static_cast<std::size_t>(to)], workspace, orders);
        if (last.committed) {
            current = to;
            for (std::size_t k = 0; k < agents.size(); ++k) {
                for (const Guidance& g : orders) {
                    if (g.id == agents[k].id) {
                        in_force[k] = g;
                        order_age[k] = 0.0;
                    }
                }
            }
        }
        fly();
        return last;
    }

    void fly() {
        const double h = dt / substeps;
        for (int s = 0; s < substeps; ++s) {
            for (std::size_t k = 0; k < agents.size(); ++k) {
                Agent& a = agents[k];
                const Guidance& g = in_force[k];
                Vec3 acceleration{};
                const Reference r = reference(g, dt, order_age[k] + h);
                if (a.state == FlightState::Active && r.thrust) {
                    Vec3 wanted = r.velocity;
                    if (r.has_position) {
                        Vec3 pull = (r.position - a.position) * 1.0;
                        const double cap = 0.5 * g.velocity_tolerance;
                        const double size = length(pull);
                        if (size > cap && size > 0) pull = pull * (cap / size);
                        wanted = wanted + pull;
                    }
                    acceleration = (wanted - a.velocity) * (1.0 / h);
                    const double limit = a.ability.max_acceleration;
                    const double size = length(acceleration);
                    if (size > limit) acceleration = acceleration * (limit / size);
                }
                a.position = a.position + a.velocity * h + acceleration * (0.5 * h * h);
                a.velocity = a.velocity + acceleration * h;
                order_age[k] += h;
            }
        }
        for (Contact& c : contacts) {
            c.position = c.position + c.velocity * dt;
        }
    }
};

Agent drone(Id id, Vec3 position) {
    Agent a;
    a.id = id;
    a.position = position;
    a.proxy.radius = 3.3;
    a.ability.max_speed = 14.0;
    a.ability.max_acceleration = 2.0;
    a.ability.max_braking = 2.0;
    return a;
}

Agent traveller(Id id, Vec3 position, Vec3 destination) {
    Agent a = drone(id, position);
    a.has_destination = true;
    a.destination = destination;
    return a;
}

// A small mixed scene: a school of six with slots, two ungrouped travellers crossing its
// path, an uncontrolled body, an obstacle and a traffic contact.
Flight mixed_scene() {
    Flight f;
    Group school;
    school.id = 40;
    school.mode = GroupMode::School;
    school.frame.valid = true;
    school.frame.position = Vec3{0, 150, 0};
    f.groups.push_back(school);
    Group idle;
    idle.id = 7;
    idle.frame.valid = true;
    f.groups.push_back(idle);

    Id id = 101;
    for (int row = 0; row < 2; ++row) {
        for (int column = 0; column < 3; ++column) {
            Agent a = drone(id++, Vec3{12.0 * (column - 1), -12.0 * row, 0});
            a.group = 40;
            a.has_slot = true;
            a.slot = Vec3{12.0 * (column - 1), -12.0 * row, 0};
            f.agents.push_back(a);
        }
    }
    f.agents.push_back(traveller(201, Vec3{-60, 60, 3}, Vec3{60, 60, 3}));
    f.agents.push_back(traveller(202, Vec3{60, 80, -3}, Vec3{-60, 80, -3}));
    Agent adrift = drone(300, Vec3{40, 20, 20});
    adrift.state = FlightState::Uncontrolled;
    adrift.velocity = Vec3{-0.5, 0, 0};
    f.agents.push_back(adrift);

    Contact rock;
    rock.id = 5;
    rock.kind = ContactKind::Obstacle;
    rock.position = Vec3{2, 75, 0};
    rock.proxy.radius = 10;
    f.contacts.push_back(rock);
    Contact vessel;
    vessel.id = 9;
    vessel.kind = ContactKind::Traffic;
    vessel.position = Vec3{-90, 110, 0};
    vessel.velocity = Vec3{3, 0, 0};
    vessel.proxy.radius = 4;
    f.contacts.push_back(vessel);
    f.bind();
    return f;
}

}  // namespace

TEST_CASE("step: an empty world commits", "[step]") {
    Flight f;
    f.bind();
    const Result r = f.advance();
    CHECK(r.committed);
    CHECK(r.status == TickStatus::Ok);
    CHECK(r.problem == Problem::None);
    CHECK(r.guidance_count == 0);
    CHECK(r.group_count == 0);
    CHECK(r.event_count == 0);
    CHECK(f.state().started);
    CHECK(f.state().tick == 1);
    CHECK(f.state().agent_count == 0);
    CHECK(f.workspace.group_reports().empty());
    CHECK(f.workspace.events().empty());
    // And again: an empty world can be stepped for ever.
    CHECK(f.advance().committed);
    CHECK(f.state().tick == 2);
}

TEST_CASE("step: a single agent reaches its destination and holds", "[step]") {
    Flight f;
    f.agents.push_back(traveller(1, Vec3{0, 0, 0}, Vec3{30, 120, -20}));
    f.bind();

    double peak_speed = 0;
    double peak_acceleration = 0;
    Status worst = Status::Valid;
    bool held = false;
    Tick arrived_at = 0;
    for (int k = 0; k < 1200; ++k) {
        const Vec3 before = f.agents[0].velocity;
        const Result r = f.advance();
        REQUIRE(r.committed);
        REQUIRE(r.guidance_count == 1);
        const Guidance& g = f.orders[0];
        REQUIRE(g.id == 1);
        REQUIRE(well_formed(g));
        REQUIRE(g.kind != OrderKind::None);
        CHECK(length(g.acceleration) <= g.acceleration_cap * (1 + 1e-9));
        if (static_cast<int>(g.status) > static_cast<int>(worst)) worst = g.status;
        peak_speed = std::max(peak_speed, length(f.agents[0].velocity));
        peak_acceleration =
                std::max(peak_acceleration, length(f.agents[0].velocity - before) / Flight::dt);
        if (g.kind == OrderKind::Hold) held = true;
        const double away = length(f.agents[0].position - Vec3{30, 120, -20});
        if (arrived_at == 0 && away < 0.5 && length(f.agents[0].velocity) < 0.1) {
            arrived_at = f.tick;
        }
    }
    INFO("arrived at tick " << arrived_at << ", peak speed " << peak_speed
                            << ", peak acceleration " << peak_acceleration);
    CHECK(worst == Status::Valid);
    CHECK(arrived_at > 0);
    CHECK(arrived_at < 800);  // 126 m: well inside 40 s
    CHECK(held);
    CHECK(length(f.agents[0].position - Vec3{30, 120, -20}) < 0.5);
    CHECK(length(f.agents[0].velocity) < 0.1);
    CHECK(peak_speed <= 0.95 * 14.0 + 1e-6);
    CHECK(peak_acceleration <= 0.9 * 2.0 + 1e-6);
    CHECK(f.state().agents[0].arrived);
}

TEST_CASE("step: a rejected tick changes nothing", "[step]") {
    Flight f = mixed_scene();
    for (int k = 0; k < 5; ++k) REQUIRE(f.advance().committed);

    // A Memory is a quarter megabyte: both copies live on the heap, not in this frame.
    const std::vector<Memory> saved(1, f.state());
    const Memory& before = saved[0];
    std::vector<Memory> scratch_memory(1);
    Memory& next = scratch_memory[0];
    next.tick = 12345;  // must be overwritten by previous
    const std::vector<GroupReport> reports(f.workspace.group_reports().begin(),
                                           f.workspace.group_reports().end());
    const std::vector<Event> events(f.workspace.events().begin(), f.workspace.events().end());
    REQUIRE(reports.size() == 2);

    Guidance sentinel;
    sentinel.id = 424242;
    sentinel.speed_cap = -7;
    std::vector<Guidance> output(f.agents.size(), sentinel);
    const auto untouched = [&] {
        for (const Guidance& g : output) {
            if (g.id != 424242 || g.speed_cap != -7.0) return false;
        }
        return true;
    };
    const auto reports_kept = [&] {
        const auto now = f.workspace.group_reports();
        if (now.size() != reports.size()) return false;
        for (std::size_t k = 0; k < reports.size(); ++k) {
            if (now[k].id != reports[k].id || now[k].members != reports[k].members ||
                now[k].remaining != reports[k].remaining) {
                return false;
            }
        }
        const auto seen = f.workspace.events();
        return std::equal(seen.begin(), seen.end(), events.begin(), events.end());
    };

    Snapshot world;
    world.clock.tick = f.tick + 1;
    world.clock.dt = Flight::dt;
    world.clock.seed = f.seed;
    std::vector<Agent> agents = f.agents;
    world.agents = agents;
    world.groups = f.groups;
    world.contacts = f.contacts;

    SECTION("a NaN is InvalidInput and names the agent") {
        agents[3].velocity.y = std::nan("");
        const Result r = step(world, f.config, before, next, f.workspace, output);
        CHECK_FALSE(r.committed);
        CHECK(r.status == TickStatus::InvalidInput);
        CHECK(r.problem == Problem::NotFinite);
        CHECK(r.offending_kind == Entity::Agent);
        CHECK(r.offending_id == agents[3].id);
        CHECK(r.problem_count == 1);
        const Validation v = validate(world, f.config, before, f.workspace, output.size());
        CHECK(v.problems[0].problem == r.problem);
        CHECK(v.count == r.problem_count);
        CHECK(untouched());
        CHECK(next == before);
        CHECK(reports_kept());
    }
    SECTION("the same tick again is rejected") {
        world.clock.tick = f.tick;
        const Result r = step(world, f.config, before, next, f.workspace, output);
        CHECK_FALSE(r.committed);
        CHECK(r.problem == Problem::TickNotIncreasing);
        CHECK(untouched());
        CHECK(next == before);
        CHECK(reports_kept());
    }
    SECTION("too few output slots is CapacityExceeded") {
        const Result r = step(world, f.config, before, next, f.workspace,
                              std::span<Guidance>(output).first(output.size() - 1));
        CHECK_FALSE(r.committed);
        CHECK(r.status == TickStatus::CapacityExceeded);
        CHECK(r.problem == Problem::OutputTooSmall);
        CHECK(r.required_output == agents.size());
        CHECK(untouched());
        CHECK(next == before);
        CHECK(reports_kept());
    }
    SECTION("an unbound workspace is CapacityExceeded") {
        Workspace unbound;
        const Result r = step(world, f.config, before, next, unbound, output);
        CHECK_FALSE(r.committed);
        CHECK(r.status == TickStatus::CapacityExceeded);
        CHECK(r.problem == Problem::WorkspaceUnbound);
        CHECK(r.required.agents == agents.size());
        CHECK(r.required_workspace_bytes == workspace_bytes(r.required));
        CHECK(untouched());
        CHECK(next == before);
    }
    SECTION("a workspace bound for fewer agents is CapacityExceeded") {
        Limits small;
        small.agents = 3;
        small.groups = 2;
        small.contacts = 2;
        std::vector<std::byte> block(workspace_bytes(small));
        Workspace little;
        REQUIRE(little.bind(block, small));
        const Result r = step(world, f.config, before, next, little, output);
        CHECK_FALSE(r.committed);
        CHECK(r.status == TickStatus::CapacityExceeded);
        CHECK(r.problem == Problem::WorkspaceTooSmall);
        CHECK(untouched());
        CHECK(next == before);
    }
    SECTION("previous and next the same object") {
        std::vector<Memory> one(1, before);
        const Result r = step(world, f.config, one[0], one[0], f.workspace, output);
        CHECK_FALSE(r.committed);
        CHECK(r.status == TickStatus::InvalidInput);
        CHECK(r.problem == Problem::MemoryAliased);
        CHECK(r.offending_kind == Entity::Memory);
        CHECK(untouched());
        CHECK(one[0] == before);
        CHECK(reports_kept());
    }
    SECTION("and the tick still commits afterwards") {
        agents[0].position.x = std::nan("");
        CHECK_FALSE(step(world, f.config, before, next, f.workspace, output).committed);
        agents[0] = f.agents[0];
        const Result r = step(world, f.config, before, next, f.workspace, output);
        CHECK(r.committed);
        CHECK(r.guidance_count == agents.size());
        CHECK(next.tick == f.tick + 1);
        for (std::size_t k = 1; k < output.size(); ++k) CHECK(output[k - 1].id < output[k].id);
    }
}

TEST_CASE("step: bind refuses storage that is too small or limits beyond Memory", "[step]") {
    Limits limits;
    limits.agents = 4;
    limits.groups = 1;
    std::vector<std::byte> block(workspace_bytes(limits));
    Workspace w;
    CHECK_FALSE(w.bound());
    CHECK_FALSE(w.bind(std::span<std::byte>(block).first(block.size() - 1), limits));
    CHECK_FALSE(w.bound());
    CHECK(w.bind(block, limits));
    CHECK(w.bound());
    CHECK(w.limits().agents == 4);
    Limits many = limits;
    many.agents = static_cast<std::uint32_t>(max_agents + 1);
    std::vector<std::byte> big(workspace_bytes(many));
    CHECK_FALSE(w.bind(big, many));
    CHECK_FALSE(w.bound());
}

TEST_CASE("step: orders, reports and Memory do not depend on input array order", "[step]") {
    Flight a = mixed_scene();
    Flight b = mixed_scene();
    b.agent_permutation = {4, 8, 0, 6, 2, 7, 1, 5, 3};
    b.reverse_groups = true;
    b.reverse_contacts = true;
    REQUIRE(b.agent_permutation.size() == b.agents.size());

    bool any_guided = false;
    for (int k = 0; k < 400; ++k) {
        const Result ra = a.advance();
        const Result rb = b.advance();
        REQUIRE(ra.committed);
        REQUIRE(rb.committed);
        REQUIRE(ra.guidance_count == rb.guidance_count);
        for (std::size_t i = 0; i < a.orders.size(); ++i) {
            REQUIRE(a.orders[i].id == b.orders[i].id);
            if (i > 0) REQUIRE(a.orders[i - 1].id < a.orders[i].id);
            REQUIRE(well_formed(a.orders[i]));
            any_guided = any_guided || a.orders[i].kind != OrderKind::None;
        }
        INFO("tick " << a.tick);
        REQUIRE(hash(std::span<const Guidance>(a.orders)) ==
                hash(std::span<const Guidance>(b.orders)));
        REQUIRE(a.state() == b.state());
        REQUIRE(hash(a.state()) == hash(b.state()));
        REQUIRE(ra.status == rb.status);
        REQUIRE(ra.worst == rb.worst);
        REQUIRE(ra.pair_checks == rb.pair_checks);
        REQUIRE(ra.candidates_evaluated == rb.candidates_evaluated);
        const auto pa = a.workspace.group_reports();
        const auto pb = b.workspace.group_reports();
        REQUIRE(pa.size() == 2);
        REQUIRE(pb.size() == 2);
        for (std::size_t g = 0; g < pa.size(); ++g) {
            REQUIRE(pa[g].id == pb[g].id);
            REQUIRE(pa[g].members == pb[g].members);
            REQUIRE(pa[g].remaining == pb[g].remaining);
            REQUIRE(pa[g].progress == pb[g].progress);
        }
        REQUIRE(pa[0].id < pa[1].id);
        const auto ea = a.workspace.events();
        const auto eb = b.workspace.events();
        REQUIRE(std::equal(ea.begin(), ea.end(), eb.begin(), eb.end()));
    }
    CHECK(any_guided);
    // The uncontrolled body got an order of kind None throughout.
    CHECK(a.orders.back().id == 300);
    CHECK(a.orders.back().kind == OrderKind::None);
    CHECK(a.orders.back().status == Status::NoControl);
}

TEST_CASE("step: the first tick reports who appeared", "[step]") {
    Flight f = mixed_scene();
    const Result r = f.advance();
    REQUIRE(r.committed);
    const auto events = f.workspace.events();
    // Nine Appeared, six Joined.
    CHECK(r.event_count == events.size());
    std::size_t appeared = 0;
    std::size_t joined = 0;
    for (const Event& e : events) {
        if (e.kind == EventKind::Appeared) ++appeared;
        if (e.kind == EventKind::Joined) ++joined;
    }
    CHECK(appeared == 9);
    CHECK(joined == 6);
    CHECK(r.guided == 8);
    CHECK(f.advance().event_count == 0);

    // One leaves the snapshot: Disappeared, and Memory shrinks.
    f.agents.erase(f.agents.begin() + 6);
    f.in_force.erase(f.in_force.begin() + 6);
    f.order_age.erase(f.order_age.begin() + 6);
    const Result gone = f.advance();
    REQUIRE(gone.committed);
    REQUIRE(f.workspace.events().size() == 1);
    CHECK(f.workspace.events()[0].kind == EventKind::Disappeared);
    CHECK(f.workspace.events()[0].agent == 201);
    CHECK(f.state().agent_count == 8);
}

TEST_CASE("step: save, restore and replay are bit-identical", "[step]") {
    Flight f = mixed_scene();
    for (int k = 0; k < 60; ++k) REQUIRE(f.advance().committed);

    // Save: Memory and the host's own state.
    const std::vector<Memory> saved_memory(1, f.state());
    const std::vector<Agent> saved_agents = f.agents;
    const std::vector<Contact> saved_contacts = f.contacts;
    const std::vector<Guidance> saved_in_force = f.in_force;
    const std::vector<double> saved_age = f.order_age;
    const Tick saved_tick = f.tick;

    std::vector<std::uint64_t> commands;
    std::vector<std::uint64_t> states;
    for (int k = 0; k < 120; ++k) {
        REQUIRE(f.advance().committed);
        commands.push_back(hash(std::span<const Guidance>(f.orders)));
        states.push_back(hash(f.state()));
    }

    // Restore into a different workspace and a different Memory slot.
    Flight g = mixed_scene();
    g.memory[0] = saved_memory[0];
    g.current = 0;
    g.agents = saved_agents;
    g.contacts = saved_contacts;
    g.in_force = saved_in_force;
    g.order_age = saved_age;
    g.tick = saved_tick;
    REQUIRE(g.state() == saved_memory[0]);
    for (int k = 0; k < 120; ++k) {
        REQUIRE(g.advance().committed);
        INFO("replayed tick " << g.tick);
        REQUIRE(hash(std::span<const Guidance>(g.orders)) == commands[static_cast<std::size_t>(k)]);
        REQUIRE(hash(g.state()) == states[static_cast<std::size_t>(k)]);
    }
    CHECK(g.state() == f.state());
}

TEST_CASE("step: debug records never change an outcome", "[step]") {
    Flight plain = mixed_scene();
    Flight watched = mixed_scene();
    std::vector<AgentDebug> sink(3);
    watched.workspace.set_debug_sink(sink);
    for (int k = 0; k < 100; ++k) {
        REQUIRE(plain.advance().committed);
        REQUIRE(watched.advance().committed);
        REQUIRE(hash(std::span<const Guidance>(plain.orders)) ==
                hash(std::span<const Guidance>(watched.orders)));
        REQUIRE(plain.state() == watched.state());
    }
    // Eight guided agents, three slots: truncated and counted.
    CHECK(watched.workspace.debug().size() == 3);
    CHECK(watched.workspace.debug_dropped() == 5);
    CHECK(watched.workspace.debug()[0].id == 101);
    CHECK(watched.workspace.debug()[0].tick == watched.tick);
    watched.workspace.set_debug_sink(sink, 202);
    REQUIRE(watched.advance().committed);
    REQUIRE(watched.workspace.debug().size() == 1);
    CHECK(watched.workspace.debug()[0].id == 202);
    CHECK(watched.workspace.debug_dropped() == 0);
}

TEST_CASE("step: degenerate scenes give finite, bounded orders", "[step]") {
    Flight f;
    // Two agents on the same spot, two head-on and too close to stop, one with no goal, one
    // naming a group that does not exist, one without authority, and a contact on top of one.
    f.agents.push_back(traveller(1, Vec3{0, 0, 0}, Vec3{50, 0, 0}));
    f.agents.push_back(traveller(2, Vec3{0, 0, 0}, Vec3{-50, 0, 0}));
    Agent c = traveller(3, Vec3{100, -5, 0}, Vec3{100, 80, 0});
    c.velocity = Vec3{0, 8, 0};
    f.agents.push_back(c);
    Agent d = traveller(4, Vec3{100, 5, 0}, Vec3{100, -80, 0});
    d.velocity = Vec3{0, -8, 0};
    f.agents.push_back(d);
    f.agents.push_back(drone(5, Vec3{-100, 0, 0}));
    Agent lost = drone(6, Vec3{-100, 40, 0});
    lost.group = 999;
    lost.velocity = Vec3{1, 0, 0};
    f.agents.push_back(lost);
    Agent dead = traveller(7, Vec3{-100, 80, 0}, Vec3{0, 80, 0});
    dead.ability.authority = 0;
    f.agents.push_back(dead);
    Contact on_top;
    on_top.id = 1;
    on_top.kind = ContactKind::Obstacle;
    on_top.position = Vec3{-100, 0, 0};
    on_top.proxy.radius = 2;
    f.contacts.push_back(on_top);
    f.bind();

    bool conflict_reported = false;
    for (int k = 0; k < 300; ++k) {
        const Result r = f.advance();
        REQUIRE(r.committed);
        REQUIRE(r.guidance_count == 7);
        for (const Guidance& g : f.orders) {
            INFO("tick " << f.tick << " agent " << g.id);
            REQUIRE(well_formed(g));
            REQUIRE(length(g.acceleration) <= 0.9 * 2.0 * (1 + 1e-9));
            if (g.status == Status::UnavoidableConflict) {
                conflict_reported = true;
                CHECK(g.host_assist);
            }
        }
        for (const Agent& a : f.agents) {
            REQUIRE(finite(a.position));
            REQUIRE(finite(a.velocity));
        }
        CHECK(f.orders[5].status == Status::MissingTarget);
        CHECK(f.orders[6].kind == OrderKind::None);
        CHECK(f.orders[6].status == Status::NoControl);
        if (k == 0) {
            CHECK(f.orders[4].status == Status::UnavoidableConflict);  // inside the contact
            CHECK(f.orders[0].status == Status::UnavoidableConflict);  // coincident centres
            CHECK(r.status == TickStatus::Degraded);
            CHECK(r.conflicts >= 3);
        }
    }
    CHECK(conflict_reported);
}

TEST_CASE("step: skipped ticks are accepted", "[step]") {
    Flight f;
    f.agents.push_back(traveller(1, Vec3{0, 0, 0}, Vec3{0, 200, 0}));
    f.agents.push_back(traveller(2, Vec3{20, 0, 0}, Vec3{20, 200, 0}));
    f.bind();
    for (int k = 0; k < 400; ++k) {
        if (k % 7 == 3) {
            // A missed coordination tick: the bodies fly on under the orders in force.
            ++f.tick;
            f.fly();
        }
        const Result r = f.advance();
        REQUIRE(r.committed);
        for (const Guidance& g : f.orders) REQUIRE(well_formed(g));
        REQUIRE(length(f.agents[0].position - f.agents[1].position) > 6.6 + 1.0);
    }
    CHECK(f.agents[0].position.y > 150);
}

TEST_CASE("step: the acceleration cap covers the expiry brake and the braking share",
          "[step]") {
    Flight f;
    Agent strong_brake = traveller(1, Vec3{0, 0, 0}, Vec3{0, 100, 0});
    strong_brake.ability.max_braking = 4.0;  // brakes harder than it accelerates
    f.agents.push_back(strong_brake);
    f.agents.push_back(traveller(2, Vec3{30, 0, 0}, Vec3{30, 100, 0}));
    f.bind();
    REQUIRE(f.advance().committed);
    CHECK(f.orders[0].fallback_brake == Catch::Approx(0.85 * 4.0));
    // A commit against the motion may use the planning share of the braking, 0.9 * 4, which
    // is more than the expiry brake: the cap has to cover it, or a pilot that enforces the
    // cap cuts the order back and reports saturation on every braking tick.
    CHECK(f.orders[0].acceleration_cap == Catch::Approx(0.9 * 4.0));
    CHECK(length(f.orders[0].acceleration) <= 0.9 * 2.0 * (1 + 1e-9));
    CHECK(f.orders[1].fallback_brake == Catch::Approx(0.85 * 2.0));
    CHECK(f.orders[1].acceleration_cap == Catch::Approx(0.9 * 2.0));
}

TEST_CASE("step: a latency of exactly the largest whole number of ticks is accepted", "[step]") {
    Flight f;
    Agent late = traveller(1, Vec3{0, 0, 0}, Vec3{0, 60, 0});
    late.ability.command_latency = 0.2;  // 4 ticks of 0.05 s; the quotient rounds above 4
    f.agents.push_back(late);
    f.bind();
    for (int k = 0; k < 40; ++k) {
        const Result r = f.advance();
        REQUIRE(r.committed);
        REQUIRE(well_formed(f.orders[0]));
    }
    CHECK(f.state().agents[0].schedule_count == max_latency_ticks + 1);
    f.agents[0].ability.command_latency = 0.2001;
    const Result r = f.advance();
    CHECK_FALSE(r.committed);
    CHECK(r.problem == Problem::LatencyTooLong);
}
