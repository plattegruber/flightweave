// Modules "progress" and "orders": the stall ladder, the arrival latch, and the step from a
// decision to an order and to the plan Memory keeps.
//
// The world is built by hand here (small local fakes of what resolve, preferred and select
// would produce). Three neighbouring modules are called by the code under test: path
// (commit_start, state_at), sides (find_side, flip_side) and arrival (inside_arrival,
// hold_allowance); a few checks also read the pilot's reference(). Those are the real modules:
// nothing here is conditional on what they do.
#include <algorithm>
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <span>
#include <vector>

#include "flightweave/flightweave.h"

#include "arrival.h"
#include "model.h"
#include "orders.h"
#include "path.h"
#include "progress.h"
#include "sides.h"

using namespace flightweave;
using namespace flightweave::detail;
using Catch::Approx;

namespace {

constexpr double dt = 0.05;

// --- A hand-built tick -------------------------------------------------------------------

struct Scene {
    Config config;
    Snapshot snapshot;
    std::vector<Agent> agent_in;
    std::vector<Contact> contact_in;
    std::vector<Group> group_in;
    std::vector<AgentView> agents;
    std::vector<ContactView> contacts;
    std::vector<GroupView> groups;
    std::vector<AgentMemory> memory;
    std::vector<Path> contingency;
    std::vector<Path> intent;
    std::vector<std::uint8_t> decided;
    World world;

    // Agents 101 and 102 in group 5, contact 7 (obstacle) and contact 9 (traffic).
    explicit Scene(Tick tick = 100) {
        group_in.resize(1);
        group_in[0].id = 5;
        group_in[0].arrival.position_tolerance = 0.4;
        group_in[0].arrival.speed_tolerance = 0.08;
        groups.resize(1);
        groups[0].in = &group_in[0];

        agent_in.resize(2);
        agents.resize(2);
        memory.resize(2);
        for (std::size_t k = 0; k < 2; ++k) {
            Agent& in = agent_in[k];
            in.id = 101 + k;
            in.group = 5;
            in.proxy.radius = 3.3;
            in.control_point = {0.1, 0, 0};
            AgentView& view = agents[k];
            view.in = &in;
            view.group = 0;
            view.guided = true;
            view.body = true;
            view.position = {12.0 * static_cast<double>(k), 0, 0};
            view.velocity = {0, 10, 0};
            view.point = view.position;
            view.point_velocity = view.velocity;
            view.radius = 3.3;
            view.planning.speed_cap = 13.3;
            view.planning.acceleration = 1.8;
            view.planning.contingency_brake = 1.7;
            view.planning.arrival_brake = 1.2;
            view.planning.response_delay = 0.02;
            view.target.status = Status::Valid;
            view.target.has_goal = true;
            view.target.position = view.position + Vec3{0, 500, 0};
            view.target.velocity = {0, 0.5, 0};
            view.target.acceleration = {0, 0, 0.25};
            view.target.offset = {1, 2, 3};
            view.target.rest_velocity = {0, 0.5, 0};
            view.target.anchor_kind = Entity::Contact;
            view.target.anchor = 9;
            memory[k].id = in.id;
            memory[k].group = 5;
            memory[k].lateral_axis = {1, 0, 0};
        }

        contact_in.resize(2);
        contacts.resize(2);
        contact_in[0].id = 7;
        contact_in[0].kind = ContactKind::Obstacle;
        contacts[0].in = &contact_in[0];
        contacts[0].position = {0, 250, 0};
        contacts[0].radius = 42;
        contacts[0].obstacle = true;
        contact_in[1].id = 9;
        contact_in[1].kind = ContactKind::Traffic;
        contacts[1].in = &contact_in[1];
        contacts[1].position = {-80, 370, 0};
        contacts[1].radius = 8;

        contingency.resize(2);
        intent.resize(2);
        decided.assign(2, 1);

        snapshot.clock.tick = tick;
        snapshot.clock.dt = dt;
        world.snapshot = &snapshot;
        world.config = &config;
        world.tick = tick;
        world.dt = dt;
        world.fresh = false;
        world.agents = agents;
        world.contacts = contacts;
        world.groups = groups;
        world.memory = memory;
        world.contingency = contingency;
        world.intent = intent;
        world.decided = decided;
    }
};

Candidate candidate_of(std::uint8_t index, Vec3 acceleration, Tick brake_tick) {
    Candidate c;
    c.index = index;
    c.valid = true;
    c.acceleration = acceleration;
    c.intent_velocity = {0, 11, 0};
    c.rest_velocity = {0, 0.5, 0};
    c.brake_tick = brake_tick;
    return c;
}

Evaluation clear_evaluation() {
    Evaluation e;
    e.tier = tier::clear;
    return e;
}

// A decision in open space: the preferred candidate, nothing near.
Decision open_decision(Tick tick) {
    Decision d;
    d.chosen = candidate_of(candidate::preferred, {0, 1.5, 0}, tick + 2);
    d.evaluation = clear_evaluation();
    d.preferred = clear_evaluation();
    return d;
}

Preference transit_preference() {
    Preference p;
    p.velocity = {0, 13, 0};
    p.cruise = 13.0;
    p.phase = Phase::Transit;
    p.reason = Reason::None;
    return p;
}

// An evaluation that came within the comfort gap of `body`.
Evaluation near_evaluation(BodyRef body) {
    Evaluation e = clear_evaluation();
    e.limiter = body;
    e.closest_time = 3.0;
    e.closest_gap = 2.0;
    e.required_gap = 1.5;
    return e;
}

// Runs the ladder from `first` to `last` inclusive and returns the last stage.
std::uint8_t run_stall(const AgentView& agent, AgentMemory& memory, const Config& config,
                       Tick first, Tick last) {
    std::uint8_t stage = 0;
    for (Tick tick = first; tick <= last; ++tick) {
        stage = update_stall(agent, memory, config, tick, dt);
    }
    return stage;
}

}  // namespace

// ============================================================================ progress ====

TEST_CASE("stall: the first tick of a leg is progress", "[progress]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    REQUIRE(m.best_remaining == infinity);
    CHECK(update_stall(s.agents[0], m, s.config, 100, dt) == 0);
    CHECK(m.best_remaining == Approx(500.0));
    CHECK(m.progress_tick == 100);
    CHECK(m.stall_stage == 0);
}

TEST_CASE("stall: the ladder climbs at the configured times and resets on progress",
          "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    update_stall(a, m, s.config, 100, dt);

    // Defaults: 2 s, 4 s, 8 s, 15 s at 20 Hz are 40, 80, 160 and 300 ticks.
    CHECK(run_stall(a, m, s.config, 101, 139) == 0);
    CHECK(update_stall(a, m, s.config, 140, dt) == 1);
    CHECK(run_stall(a, m, s.config, 141, 179) == 1);
    CHECK(update_stall(a, m, s.config, 180, dt) == 2);
    CHECK(run_stall(a, m, s.config, 181, 259) == 2);
    CHECK(update_stall(a, m, s.config, 260, dt) == 3);
    CHECK(run_stall(a, m, s.config, 261, 399) == 3);
    CHECK(update_stall(a, m, s.config, 400, dt) == 4);
    CHECK(m.stall_stage == 4);
    CHECK(m.progress_tick == 100);
    CHECK(m.best_remaining == Approx(500.0));

    SECTION("less than epsilon closer is not progress") {
        a.point = a.position + Vec3{0, 0.49, 0};
        CHECK(update_stall(a, m, s.config, 401, dt) == 4);
        CHECK(m.best_remaining == Approx(500.0));
    }
    SECTION("epsilon closer resets everything") {
        a.point = a.position + Vec3{0, 0.51, 0};
        CHECK(update_stall(a, m, s.config, 401, dt) == 0);
        CHECK(m.stall_stage == 0);
        CHECK(m.progress_tick == 401);
        CHECK(m.best_remaining == Approx(499.49));
        // ... and the count starts again from there.
        CHECK(run_stall(a, m, s.config, 402, 440) == 0);
        CHECK(update_stall(a, m, s.config, 441, dt) == 1);
    }
    SECTION("drifting away is not progress and does not move the record") {
        // 30 m, at 0.4 m a tick: no more than a body can drift.
        for (Tick tick = 401; tick <= 475; ++tick) {
            a.point = a.position - Vec3{0, 0.4 * static_cast<double>(tick - 400), 0};
            REQUIRE(update_stall(a, m, s.config, tick, dt) == 4);
        }
        CHECK(length(a.point - a.position) == Approx(30.0));
        CHECK(m.progress_tick == 100);
        CHECK(m.best_remaining == Approx(500.0));
    }
    SECTION("30 m further in one tick: the target was moved, and the record starts afresh") {
        // Nothing flies 30 m in a twentieth of a second. Whichever of the two was put
        // somewhere else, the record against the old place says nothing about the new one.
        a.point = a.position - Vec3{0, 30, 0};
        CHECK(update_stall(a, m, s.config, 401, dt) == 0);
        CHECK(m.progress_tick == 401);
        CHECK(m.best_remaining == Approx(530.0));
        CHECK(run_stall(a, m, s.config, 402, 440) == 0);
        CHECK(update_stall(a, m, s.config, 441, dt) == 1);
    }
}

TEST_CASE("stall: skipped ticks count as time", "[progress]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    update_stall(s.agents[0], m, s.config, 100, dt);
    CHECK(update_stall(s.agents[0], m, s.config, 185, dt) == 2);  // 4.25 s later
}

TEST_CASE("stall: an agent within epsilon of its target is never stalled", "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    a.point = a.target.position - Vec3{0, 0.45, 0};
    a.point_velocity = a.target.velocity;  // settled on it: what is left to fly is the distance
    CHECK(run_stall(a, m, s.config, 100, 600) == 0);
    CHECK(m.progress_tick == 600);
    CHECK(m.best_remaining == Approx(0.45));

    // Pushed out beyond epsilon it can stall again, measured from the push: 1.55 m in one
    // tick at no speed is more than flying accounts for, so the 2 s count from the tick that
    // saw it (601), not from the last tick inside (600).
    a.point = a.target.position - Vec3{0, 2.0, 0};
    CHECK(run_stall(a, m, s.config, 601, 640) == 0);
    CHECK(update_stall(a, m, s.config, 641, dt) == 1);
    // Back inside ends it.
    a.point = a.target.position - Vec3{0, 0.3, 0};
    CHECK(update_stall(a, m, s.config, 641, dt) == 0);
    CHECK(m.best_remaining == Approx(0.3));
}

TEST_CASE("stall: progress is what is left to fly, not the bare distance", "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    a.planning.arrival_brake = 1.2;
    a.target.velocity = {};
    const Vec3 target = a.target.position;

    SECTION("a normal approach is measured by its distance") {
        // Straight at the target, slow enough to stop there: 5^2 / 2.4 = 10.4 m to stop.
        a.point = target - Vec3{0, 100, 0};
        a.point_velocity = {0, 5, 0};
        update_stall(a, m, s.config, 100, dt);
        CHECK(m.best_remaining == Approx(100.0));
    }
    SECTION("flying straight away adds the way out and back") {
        a.point = target - Vec3{0, 100, 0};
        a.point_velocity = {0, -6, 0};  // 15 m to stop
        update_stall(a, m, s.config, 100, dt);
        CHECK(m.best_remaining == Approx(130.0));
    }
    SECTION("too fast to stop adds the overshoot and the way back") {
        a.point = target - Vec3{0, 10, 0};
        a.point_velocity = {0, 6, 0};  // 15 m to stop, 5 m beyond
        update_stall(a, m, s.config, 100, dt);
        CHECK(m.best_remaining == Approx(20.0));
    }
    SECTION("the target's own velocity is taken out") {
        a.point = target - Vec3{0, 100, 0};
        a.point_velocity = {3, 5, 0};
        a.target.velocity = {3, 0, 0};
        update_stall(a, m, s.config, 100, dt);
        CHECK(m.best_remaining == Approx(100.0));
    }
    SECTION("an agent sent back the way it came is not stalled while it turns round") {
        // 10 m/s away from a target 150 m behind it, braking at 1.8 m/s^2 and then
        // returning: the distance grows for 5.6 s, what is left to fly falls throughout.
        Vec3 position = target + Vec3{0, 150, 0};
        Vec3 velocity{0, 10, 0};
        std::uint8_t worst = 0;
        double furthest = 0;
        for (Tick tick = 100; tick < 100 + 400; ++tick) {
            a.point = position;
            a.point_velocity = velocity;
            worst = std::max(worst, update_stall(a, m, s.config, tick, dt));
            furthest = std::max(furthest, length(position - target));
            velocity.y = std::max(velocity.y - 1.8 * dt, -10.0);
            position = position + velocity * dt;
        }
        CHECK(furthest > 170.0);
        CHECK(worst == 0);
    }
    SECTION("passing the target at speed leaves no record it cannot beat") {
        // Through a point 0.3 m beside the target at 7 m/s, then braking and coming back.
        Vec3 position = target + Vec3{0.3, -7, 0};
        Vec3 velocity{0, 7, 0};
        std::uint8_t worst = 0;
        double nearest = infinity;
        for (Tick tick = 100; tick < 100 + 300; ++tick) {
            a.point = position;
            a.point_velocity = velocity;
            worst = std::max(worst, update_stall(a, m, s.config, tick, dt));
            nearest = std::min(nearest, length(position - target));
            velocity.y = std::max(velocity.y - 1.8 * dt, -3.0);
            position = position + velocity * dt;
            if (position.y < target.y && velocity.y < 0) break;  // back abeam of it
        }
        CHECK(nearest < 0.5);  // it was inside epsilon on the way through
        CHECK(worst == 0);
    }
    SECTION("an agent that really is stuck still climbs the ladder") {
        a.point = target - Vec3{0, 30, 0};
        a.point_velocity = {};
        update_stall(a, m, s.config, 100, dt);
        CHECK(run_stall(a, m, s.config, 101, 400) == 4);
    }
}

TEST_CASE("stall: holding, goal-less, target-less and unguided agents never stall",
          "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    update_stall(a, m, s.config, 100, dt);
    REQUIRE(run_stall(a, m, s.config, 101, 200) == 2);

    SECTION("holding") { m.holding = true; }
    SECTION("no goal") { a.target.has_goal = false; }
    SECTION("stale target") { a.target.status = Status::StaleTarget; }
    SECTION("missing target") { a.target.status = Status::MissingTarget; }
    SECTION("not guided") { a.guided = false; }

    CHECK(run_stall(a, m, s.config, 201, 900) == 0);
    CHECK(m.stall_stage == 0);
    CHECK(m.progress_tick == 900);
    CHECK(m.best_remaining == infinity);
}

TEST_CASE("stall: stage 3 flips the detour side once, and respects the cooldown",
          "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    m.limiter_kind = Entity::Contact;
    m.limiter_id = 7;
    m.detour_obstacle = 7;
    m.detour_normal = {0, 0, 1};
    m.side_count = 1;
    m.sides[0] = {Entity::Contact, 7, {1, 0, 0}, 90, false};

    update_stall(a, m, s.config, 100, dt);
    run_stall(a, m, s.config, 101, 259);
    CHECK(m.detour_normal == Vec3{0, 0, 1});
    CHECK_FALSE(m.has_flipped);

    CHECK(update_stall(a, m, s.config, 260, dt) == 3);
    CHECK(m.detour_normal == Vec3{0, 0, -1});
    CHECK(m.has_flipped);
    CHECK(m.flip_tick == 260);
    {
        // The latched side goes with the detour plane.
        CHECK(m.sides[0].side == Vec3{-1, 0, 0});
        CHECK(m.sides[0].flipped);
    }

    // Once per stall: it stays flipped through stage 3 and into stage 4.
    CHECK(run_stall(a, m, s.config, 261, 420) == 4);
    CHECK(m.detour_normal == Vec3{0, 0, -1});
    CHECK(m.flip_tick == 260);

    // A second stall whose flip time falls inside the cooldown of the first flip waits for
    // it. Ladder shortened so that the flip is due 1 s into the stall.
    Config quick = s.config;
    quick.progress.waiting_after = 0.25;
    quick.progress.sidestep_after = 0.5;
    quick.progress.flip_after = 1.0;
    quick.progress.blocked_after = 30.0;
    a.point = a.position + Vec3{0, 5, 0};
    CHECK(update_stall(a, m, quick, 300, dt) == 0);  // progress at 2 s after the flip
    CHECK(update_stall(a, m, quick, 320, dt) == 3);  // flip due, cooldown runs to tick 360
    CHECK(m.detour_normal == Vec3{0, 0, -1});
    CHECK(update_stall(a, m, quick, 359, dt) == 3);
    CHECK(m.detour_normal == Vec3{0, 0, -1});
    CHECK(update_stall(a, m, quick, 360, dt) == 3);  // 5 s after the first flip
    CHECK(m.detour_normal == Vec3{0, 0, 1});
    CHECK(m.flip_tick == 360);
    CHECK(update_stall(a, m, quick, 361, dt) == 3);
    CHECK(m.detour_normal == Vec3{0, 0, 1});
}

TEST_CASE("stall: with nothing to flip stage 3 is reached without a flip, and the flip "
          "follows when a limiter appears",
          "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    update_stall(a, m, s.config, 100, dt);
    CHECK(run_stall(a, m, s.config, 101, 280) == 3);
    CHECK_FALSE(m.has_flipped);

    // A limiter that is not the detour obstacle and has no latched side: still nothing.
    m.limiter_kind = Entity::Agent;
    m.limiter_id = 102;
    m.detour_obstacle = 7;
    m.detour_normal = {0, 0, 1};
    CHECK(update_stall(a, m, s.config, 281, dt) == 3);
    CHECK_FALSE(m.has_flipped);
    CHECK(m.detour_normal == Vec3{0, 0, 1});

    m.side_count = 1;
    m.sides[0] = {Entity::Agent, 102, {0, 0, 1}, 280, false};
    CHECK(update_stall(a, m, s.config, 282, dt) == 3);
    {
        CHECK(m.has_flipped);
        CHECK(m.flip_tick == 282);
        CHECK(m.sides[0].side == Vec3{0, 0, -1});
        // The detour of another obstacle is left alone.
        CHECK(m.detour_normal == Vec3{0, 0, 1});
        CHECK(update_stall(a, m, s.config, 283, dt) == 3);
        CHECK(m.sides[0].side == Vec3{0, 0, -1});
    }
}

TEST_CASE("sidestep: zero below stage 2 and without a limiter or side", "[progress]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    m.limiter_kind = Entity::Contact;
    m.limiter_id = 7;
    m.detour_obstacle = 7;
    m.detour_normal = {0, 0, 1};
    const Vec3 aim{0, 1, 0};

    m.stall_stage = 1;
    CHECK(stall_sidestep(s.world, 0, m, aim, 10.0) == Vec3{});
    m.stall_stage = 2;
    CHECK(stall_sidestep(s.world, 0, m, aim, 10.0) != Vec3{});
    CHECK(stall_sidestep(s.world, 0, m, aim, 0.0) == Vec3{});

    m.limiter_kind = Entity::None;
    CHECK(stall_sidestep(s.world, 0, m, aim, 10.0) == Vec3{});
    m.limiter_kind = Entity::Agent;  // an agent with no latched side
    m.limiter_id = 102;
    CHECK(stall_sidestep(s.world, 0, m, aim, 10.0) == Vec3{});
    m.limiter_kind = Entity::Contact;  // a contact that is not the detour obstacle
    m.limiter_id = 9;
    CHECK(stall_sidestep(s.world, 0, m, aim, 10.0) == Vec3{});
}

TEST_CASE("sidestep: follows the detour plane, sideways only, at the configured size",
          "[progress]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    m.stall_stage = 2;
    m.limiter_kind = Entity::Contact;
    m.limiter_id = 7;
    m.detour_obstacle = 7;
    // Obstacle dead ahead along +Y; plane normal +Z: n = unit(m x c) = unit(z x y) = -x.
    m.detour_normal = {0, 0, 1};

    const Vec3 step = stall_sidestep(s.world, 0, m, {0, 1, 0}, 10.0);
    CHECK(step.x == Approx(-3.0));
    CHECK(step.y == Approx(0.0).margin(1e-12));
    CHECK(step.z == Approx(0.0).margin(1e-12));

    // An aim that is not along the line to the obstacle: still perpendicular to the aim and
    // still 0.3 * cruise long, on the same side.
    const Vec3 aim = normalized(Vec3{-0.6, 0.8, 0});
    const Vec3 skew = stall_sidestep(s.world, 0, m, aim, 10.0);
    CHECK(dot(skew, aim) == Approx(0.0).margin(1e-12));
    CHECK(length(skew) == Approx(3.0));
    CHECK(skew.x < 0);

    // The flip of stage 3 reverses it.
    m.detour_normal = {0, 0, -1};
    CHECK(stall_sidestep(s.world, 0, m, {0, 1, 0}, 10.0).x == Approx(3.0));

    // The aim need not be a unit vector, and the size follows the configuration.
    s.config.progress.sidestep_fraction = 0.5;
    CHECK(length(stall_sidestep(s.world, 0, m, {0, 7, 0}, 8.0)) == Approx(4.0));
}

TEST_CASE("sidestep: uses the latched side against the limiter", "[progress]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    m.stall_stage = 3;
    m.limiter_kind = Entity::Agent;
    m.limiter_id = 102;
    m.side_count = 1;
    m.sides[0] = {Entity::Agent, 102, normalized(Vec3{0.6, 0.8, 0}), 99, false};

    const Vec3 step = stall_sidestep(s.world, 0, m, {0, 1, 0}, 10.0);
    CHECK(step.x == Approx(3.0));  // the sideways part, at full size
    CHECK(step.y == Approx(0.0).margin(1e-12));

    // A side along the aim has no sideways part: the lateral axis decides.
    m.sides[0].side = {0, 1, 0};
    m.lateral_axis = {0, 0, 1};
    const Vec3 fallback = stall_sidestep(s.world, 0, m, {0, 1, 0}, 10.0);
    CHECK(fallback.z == Approx(3.0));
    CHECK(fallback.x == Approx(0.0).margin(1e-12));
}

TEST_CASE("stand-off: one of two stalled agents backs out, for a while and once",
          "[progress][stand-off]") {
    Scene s;
    AgentMemory& senior = s.memory[0];  // 101
    AgentMemory& junior = s.memory[1];  // 102
    const auto stalled = [](AgentMemory& m, Id limiter) {
        m.stall_stage = 3;
        m.limiter_kind = Entity::Agent;
        m.limiter_id = limiter;
        m.progress_tick = 100;
    };
    stalled(senior, 102);
    stalled(junior, 101);
    const auto at = [&](double seconds) {
        s.world.tick = 100 + static_cast<Tick>(seconds / dt + 0.5);
        for (std::uint32_t k = 0; k < 2; ++k) {
            update_stand_off(s.world, k, s.memory[k]);
        }
    };
    const Progress& progress = s.config.progress;
    const double early = 0.5 * (progress.flip_after + progress.blocked_after);
    const double lasts = 2.0 * progress.flip_cooldown;

    at(early - dt);
    CHECK_FALSE(backing_out(s.world, senior));
    CHECK_FALSE(backing_out(s.world, junior));
    CHECK(stand_off_away(s.world, 1, junior) == Vec3{});

    // The junior first, straight away from the other.
    at(early);
    CHECK_FALSE(backing_out(s.world, senior));
    REQUIRE(backing_out(s.world, junior));
    CHECK(junior.stand_off_id == 101);
    CHECK(stand_off_away(s.world, 1, junior) == Vec3{1, 0, 0});

    // It ends by itself, and is not begun again for the same agent, not in another stall.
    at(early + lasts - dt);
    CHECK(backing_out(s.world, junior));
    at(early + lasts);
    CHECK_FALSE(backing_out(s.world, junior));
    junior.progress_tick = s.world.tick;
    s.world.tick += 2000;
    update_stand_off(s.world, 1, junior);
    CHECK_FALSE(backing_out(s.world, junior));

    // The senior did its part when the junior's did not help.
    CHECK(senior.stand_off_id == 102);

    // On station the record is forgotten.
    junior.holding = true;
    update_stand_off(s.world, 1, junior);
    CHECK(junior.stand_off_id == no_id);
}

TEST_CASE("stand-off: only between two stalled agents in one frame", "[progress][stand-off]") {
    const auto begins = [](auto&& change) {
        Scene s;
        for (std::size_t k = 0; k < 2; ++k) {
            s.memory[k].stall_stage = 4;
            s.memory[k].limiter_kind = Entity::Agent;
            s.memory[k].limiter_id = k == 0 ? 102 : 101;
            s.memory[k].progress_tick = 1;
        }
        s.world.tick = 5000;
        change(s);
        update_stand_off(s.world, 1, s.memory[1]);
        return backing_out(s.world, s.memory[1]);
    };
    CHECK(begins([](Scene&) {}));
    CHECK_FALSE(begins([](Scene& s) { s.memory[0].stall_stage = 2; }));
    CHECK_FALSE(begins([](Scene& s) { s.memory[0].holding = true; }));  // a parked one stays
    CHECK_FALSE(begins([](Scene& s) { s.memory[1].stall_stage = 2; }));
    CHECK_FALSE(begins([](Scene& s) { s.memory[1].limiter_kind = Entity::Contact; }));
    CHECK_FALSE(begins([](Scene& s) { s.memory[1].limiter_id = 900; }));  // not there
    CHECK_FALSE(begins([](Scene& s) { s.agents[0].rest_velocity = {1, 0, 0}; }));
}

TEST_CASE("stand-off: the one that is as good as at its berth stays", "[progress][stand-off]") {
    // 102 is the junior and would back out first. 0.83 m from its berth it went 37 m away from
    // it for an agent that had its own berth 27 m off, and never got back in.
    Scene s;
    for (std::size_t k = 0; k < 2; ++k) {
        s.memory[k].stall_stage = 3;
        s.memory[k].limiter_kind = Entity::Agent;
        s.memory[k].limiter_id = k == 0 ? 102 : 101;
        s.memory[k].progress_tick = 100;
    }
    const Progress& progress = s.config.progress;
    const auto at = [&](double seconds) {
        s.world.tick = 100 + static_cast<Tick>(seconds / dt + 0.5);
        for (std::uint32_t k = 0; k < 2; ++k) {
            update_stand_off(s.world, k, s.memory[k]);
        }
    };
    const double early = 0.5 * (progress.flip_after + progress.blocked_after);

    SECTION("the senior backs out for it, and as early as a junior would") {
        s.agents[1].target.position = s.agents[1].point + Vec3{0, 0.83, 0};
        at(early - dt);
        CHECK_FALSE(backing_out(s.world, s.memory[0]));
        at(early);
        CHECK(backing_out(s.world, s.memory[0]));
        CHECK_FALSE(backing_out(s.world, s.memory[1]));
        at(progress.blocked_after + 60.0);
        CHECK(s.memory[1].stand_off_id == no_id);
    }
    SECTION("but not for one that a third keeps where it is") {
        // The other one's limiter is somebody else (a holder, say): it will not make room.
        s.agents[1].target.position = s.agents[1].point + Vec3{0, 0.83, 0};
        s.memory[0].limiter_id = 900;
        at(progress.blocked_after - dt);
        CHECK_FALSE(backing_out(s.world, s.memory[1]));
        at(progress.blocked_after);
        CHECK(backing_out(s.world, s.memory[1]));
        CHECK_FALSE(backing_out(s.world, s.memory[0]));
    }
    SECTION("both of them: rank decides") {
        for (std::size_t k = 0; k < 2; ++k) {
            s.agents[k].target.position = s.agents[k].point + Vec3{0, 0.83, 0};
        }
        at(early);
        CHECK_FALSE(backing_out(s.world, s.memory[0]));
        CHECK(backing_out(s.world, s.memory[1]));
    }
    SECTION("further than its own radius is not at its berth") {
        s.agents[1].target.position = s.agents[1].point + Vec3{0, 3.4, 0};
        at(early);
        CHECK_FALSE(backing_out(s.world, s.memory[0]));
        CHECK(backing_out(s.world, s.memory[1]));
    }
}

TEST_CASE("stand-off: it backs out as far as it takes and no further", "[progress][stand-off]") {
    Scene s;
    AgentMemory& m = s.memory[1];
    m.stand_off_id = 101;
    m.stand_off_tick = 100;
    s.world.tick = 110;
    // Three times both radii, centre to centre: 19.8 m. They are 12 m apart.
    CHECK(stand_off_room(s.world, 1, m) == Approx(7.8));
    s.agents[1].position.x = 30.0;
    CHECK(stand_off_room(s.world, 1, m) == 0.0);
    CHECK(backing_out(s.world, m));  // and waits there: the way it opened stays open
    m.stand_off_id = 900;            // not in the snapshot
    CHECK(stand_off_room(s.world, 1, m) == 0.0);
}

TEST_CASE("stall: an agent gives up when everything has been tried", "[progress]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    const Progress& progress = s.config.progress;
    m.progress_tick = 100;
    m.stall_stage = 4;
    // The senior's stand-off begins at blocked_after and lasts two cooldowns; one more to use
    // the room: 30 s with the defaults.
    const double last = progress.blocked_after + 3.0 * progress.flip_cooldown;
    s.world.tick = 100 + static_cast<Tick>(last / dt + 0.5) - 1;
    CHECK_FALSE(has_given_up(s.world, m));
    ++s.world.tick;
    CHECK(has_given_up(s.world, m));
    m.stall_stage = 3;  // not Blocked: no
    CHECK_FALSE(has_given_up(s.world, m));
    m.stall_stage = 4;
    m.progress_tick = s.world.tick;  // it has moved on
    CHECK_FALSE(has_given_up(s.world, m));
}

TEST_CASE("moved target: noticed by where it is, not by what is left to fly",
          "[progress][retarget]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    // It flies at 8 m/s relative to the target, across the line to it.
    a.point_velocity = a.target.velocity + Vec3{8, 0, 0};
    m.best_remaining = 3.0;
    m.stand_off_id = 102;
    m.stand_off_tick = 90;
    const auto fly_on = [&](std::uint32_t ticks) {
        a.point = a.point + a.point_velocity * (ticks * dt);
        a.target.position = a.target.position + a.target.velocity * (ticks * dt);
        notice_moved_target(a, m, s.config, ticks, dt);
    };
    notice_moved_target(a, m, s.config, 1, dt);  // nothing to compare with yet
    for (int i = 0; i < 40; ++i) {
        fly_on(1);
    }
    fly_on(4);  // three ticks were missed
    CHECK(m.best_remaining == 3.0);
    REQUIRE(m.stand_off_id == 102);

    SECTION("a berth just as far away, on the other side") {
        // What is left to fly does not change by a millimetre.
        const Vec3 to = a.target.position - a.point;
        a.target.position = a.point + Vec3{-to.x, to.y, to.z};
        REQUIRE(std::fabs(2.0 * to.x) > 1.0);
        fly_on(1);
        CHECK(m.stand_off_id == no_id);
        CHECK(m.stand_off_tick == 0);
        CHECK(m.best_remaining == infinity);
    }
    SECTION("0.7 m, with the defaults") {
        a.target.position.z += 0.7;
        fly_on(1);
        CHECK(m.stand_off_id == no_id);
        CHECK(m.best_remaining == infinity);
    }
    SECTION("0.4 m is not noticed") {
        a.target.position.z += 0.4;
        fly_on(1);
        CHECK(m.stand_off_id == 102);
        CHECK(m.best_remaining == 3.0);
    }
    SECTION("nothing is carried over a hold") {
        m.holding = true;
        fly_on(1);
        CHECK(m.last_to_target == AgentMemory{}.last_to_target);
        m.holding = false;
        a.target.position.z += 100.0;
        fly_on(1);
        CHECK(m.best_remaining == 3.0);  // no last tick to compare with
    }
}

TEST_CASE("arrival: holding follows the choice; arrived drops off station", "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];  // 500 m from its target: outside whatever arrival says
    AgentMemory& m = s.memory[0];
    const ArrivalPolicy policy;

    update_arrival(a, policy, false, m, 100, dt);
    CHECK_FALSE(m.inside);
    CHECK_FALSE(m.holding);
    CHECK_FALSE(m.arrived);

    // Arrived and still holding: stays arrived although it is outside the tolerances.
    m.arrived = true;
    update_arrival(a, policy, true, m, 101, dt);
    CHECK(m.holding);
    CHECK(m.arrived);
    CHECK_FALSE(m.inside);

    // Gives up the hold while outside: no longer arrived.
    update_arrival(a, policy, false, m, 102, dt);
    CHECK_FALSE(m.holding);
    CHECK_FALSE(m.arrived);
}

TEST_CASE("arrival: an agent without a valid target or a goal is never inside",
          "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    a.point = a.target.position;
    a.point_velocity = a.target.velocity;
    m.inside = true;
    m.arrived = true;

    SECTION("stale") { a.target.status = Status::StaleTarget; }
    SECTION("missing") { a.target.status = Status::MissingTarget; }
    SECTION("no goal") { a.target.has_goal = false; }

    update_arrival(a, ArrivalPolicy{}, false, m, 100, dt);
    CHECK_FALSE(m.inside);
    CHECK_FALSE(m.arrived);
}

TEST_CASE("arrival: latches after the hold time without a break", "[progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    const ArrivalPolicy policy;  // 0.5 m, 0.1 m/s, 2 s = 40 ticks
    const Vec3 on_station = a.target.position - Vec3{0, 0.2, 0};
    const Vec3 off_station = a.target.position - Vec3{0, 3.0, 0};
    a.point_velocity = a.target.velocity;

    a.point = on_station;
    update_arrival(a, policy, false, m, 100, dt);
    CHECK(m.inside);
    CHECK(m.hold_since == 100);
    CHECK_FALSE(m.arrived);
    for (Tick tick = 101; tick <= 139; ++tick) {
        update_arrival(a, policy, true, m, tick, dt);
    }
    CHECK_FALSE(m.arrived);
    CHECK(m.hold_since == 100);
    update_arrival(a, policy, true, m, 140, dt);
    CHECK(m.arrived);
    CHECK(m.holding);

    // A break before the latch restarts the stay.
    AgentMemory n = s.memory[1];
    update_arrival(a, policy, false, n, 100, dt);
    a.point = off_station;
    update_arrival(a, policy, false, n, 120, dt);
    CHECK_FALSE(n.inside);
    a.point = on_station;
    update_arrival(a, policy, false, n, 121, dt);
    CHECK(n.hold_since == 121);
    update_arrival(a, policy, false, n, 160, dt);
    CHECK_FALSE(n.arrived);
    update_arrival(a, policy, false, n, 161, dt);
    CHECK(n.arrived);

    // Too fast is not inside.
    a.point_velocity = a.target.velocity + Vec3{0.3, 0, 0};
    update_arrival(a, policy, false, n, 162, dt);
    CHECK_FALSE(n.inside);
    CHECK_FALSE(n.arrived);

    // A zero hold time latches at once.
    a.point_velocity = a.target.velocity;
    ArrivalPolicy instant;
    instant.hold_time = 0;
    AgentMemory k;
    update_arrival(a, instant, false, k, 500, dt);
    CHECK(k.arrived);
}

// ============================================================================== orders ====

TEST_CASE("no_control_order: kind None with the reason for it", "[orders]") {
    Scene s;
    s.agent_in[0].state = FlightState::Uncontrolled;
    Guidance g = no_control_order(s.agents[0], 100);
    CHECK(g.id == 101);
    CHECK(g.kind == OrderKind::None);
    CHECK(g.status == Status::NoControl);
    CHECK(g.reason == Reason::NotGuided);
    CHECK(g.phase == Phase::Inactive);
    CHECK_FALSE(g.host_assist);
    CHECK(g.issued_tick == 100);
    CHECK(g.valid_until_tick == 100);
    CHECK(g.velocity == Vec3{});
    CHECK(g.acceleration == Vec3{});
    CHECK(g.group == no_id);

    s.agent_in[0].state = FlightState::Excluded;
    CHECK(no_control_order(s.agents[0], 100).reason == Reason::NotGuided);

    s.agent_in[0].state = FlightState::Active;  // authority 0 or the pilot said NoControl
    s.agent_in[0].ability.authority = 0;
    g = no_control_order(s.agents[0], 100);
    CHECK(g.reason == Reason::ControlLost);
    CHECK(g.kind == OrderKind::None);
    CHECK(reference(g, dt, 1.0).thrust == false);
}

TEST_CASE("make_order: a velocity order in open space", "[orders]") {
    Scene s;
    const Decision d = open_decision(100);
    const Guidance g = make_order(s.world, 0, transit_preference(), d, s.memory[0], false);

    CHECK(g.id == 101);
    CHECK(g.kind == OrderKind::Velocity);
    CHECK(g.status == Status::Valid);
    CHECK(g.reason == Reason::None);
    CHECK(g.phase == Phase::Transit);
    CHECK_FALSE(g.host_assist);
    CHECK(g.acceleration == Vec3{0, 1.5, 0});
    CHECK(g.commit_time == dt);
    // Target and anchor, for every kind.
    CHECK(g.target_position == s.agents[0].target.position);
    CHECK(g.target_velocity == Vec3{0, 0.5, 0});
    CHECK(g.target_acceleration == Vec3{0, 0, 0.25});
    CHECK(g.target_offset == Vec3{1, 2, 3});
    CHECK(g.position_tolerance == 0.4);  // the group's policy
    CHECK(g.velocity_tolerance == 0.08);
    CHECK(g.group == 5);
    CHECK(g.anchor_kind == Entity::Contact);
    CHECK(g.anchor == 9);
    CHECK(g.control_point == Vec3{0.1, 0, 0});
    // Caps and expiry.
    CHECK(g.speed_cap == 13.0);
    CHECK(g.acceleration_cap == 1.8);
    CHECK(g.rest_velocity == Vec3{0, 0.5, 0});
    CHECK(g.fallback_brake == 1.7);
    CHECK(g.issued_tick == 100);
    CHECK(g.valid_until_tick == 102);
    CHECK_FALSE(g.has_orientation);
    // Nothing near.
    CHECK(g.limiting_kind == Entity::None);
    CHECK(g.limiting_id == no_id);
    CHECK(g.time_to_closest == infinity);
    CHECK(g.closest_gap == infinity);
    CHECK(g.time_to_violation == infinity);

    // The velocity at second 0 is where the commit starts.
    PlanStart start;
    start.position = s.agents[0].position;
    start.velocity = s.agents[0].velocity;
    start.dt = dt;
    start.radius = 3.3;
    CHECK(g.velocity == commit_start(start).velocity);
    {
        CHECK(g.velocity == Vec3{0, 10, 0});
    }
    {
        // The pilot's reference at the end of the commit is the planned velocity.
        const Reference r = reference(g, dt, dt);
        CHECK(r.velocity.y == Approx(10.0 + 1.5 * dt));
    }

    // Same inputs, same order, bit for bit.
    const Guidance again = make_order(s.world, 0, transit_preference(), d, s.memory[0], false);
    const std::array<Guidance, 1> first{g};
    const std::array<Guidance, 1> second{again};
    CHECK(hash(std::span<const Guidance>(first)) == hash(std::span<const Guidance>(second)));
}

TEST_CASE("make_order: the kind follows the candidate", "[orders]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    m.has_plan = true;
    m.plan_tick = 99;
    m.brake_tick = 101;
    m.schedule_count = 1;
    m.fallback_brake = 1.25;  // certified when the old plan was made
    m.rest_velocity = {0, 0.25, 0};
    Decision d = open_decision(100);
    const Preference p = transit_preference();

    SECTION("exactly zero acceleration is a Coast") {
        d.chosen = candidate_of(candidate::coast, {}, 102);
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.kind == OrderKind::Coast);
        CHECK(g.acceleration == Vec3{});
        CHECK(g.commit_time == 0);
        CHECK(g.valid_until_tick == 102);
        CHECK(g.fallback_brake == 1.7);
    }
    SECTION("a preferred candidate inside the deadband is a Coast too") {
        d.chosen = candidate_of(candidate::preferred, {0, -0.0, 0}, 102);
        CHECK(make_order(s.world, 0, p, d, m, false).kind == OrderKind::Coast);
    }
    SECTION("any other acceleration is a Velocity order") {
        d.chosen = candidate_of(candidate::axis + 3, {0, 0, -1e-9}, 102);
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.kind == OrderKind::Velocity);
        CHECK(g.acceleration == Vec3{0, 0, -1e-9});
        CHECK(g.commit_time == dt);
    }
    SECTION("hold") {
        d.chosen = candidate_of(candidate::hold, {}, 102);
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.kind == OrderKind::Hold);
        CHECK(g.phase == Phase::Hold);
        CHECK(g.acceleration == Vec3{});
        CHECK(g.commit_time == 0);
        CHECK(g.target_position == s.agents[0].target.position);
        CHECK(g.target_offset == Vec3{1, 2, 3});
        CHECK(g.position_tolerance == 0.4);
        CHECK(g.valid_until_tick == 102);
    }
    SECTION("brake is a Stop: no commit, the expiry branch from second 0") {
        d.chosen = candidate_of(candidate::brake, {0, -1.7, 0}, 100);
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.kind == OrderKind::Stop);
        CHECK(g.acceleration == Vec3{});
        CHECK(g.commit_time == 0);
        CHECK(g.fallback_brake == 1.7);
        CHECK(g.rest_velocity == Vec3{0, 0.5, 0});
        CHECK(g.valid_until_tick == 100);
    }
    SECTION("keep before its brake tick is a Coast that expires when the old order would") {
        Candidate keep = candidate_of(candidate::keep, {}, 101);
        keep.rest_velocity = m.rest_velocity;
        d.chosen = keep;
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.kind == OrderKind::Coast);
        CHECK(g.valid_until_tick == 101);
        CHECK(g.rest_velocity == Vec3{0, 0.25, 0});
        CHECK(g.fallback_brake == 1.25);  // the remembered brake, not this tick's
        CHECK(g.status == Status::Valid);
        CHECK(g.reason == Reason::ContingencyKept);
        CHECK(g.phase == Phase::Recover);
    }
    SECTION("keep once its brake tick has come is a Stop") {
        Candidate keep = candidate_of(candidate::keep, {0, -1.25, 0}, 100);
        keep.rest_velocity = m.rest_velocity;
        d.chosen = keep;
        Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.kind == OrderKind::Stop);
        CHECK(g.acceleration == Vec3{});
        CHECK(g.fallback_brake == 1.25);
        CHECK(g.valid_until_tick == 100);

        // A brake tick in the past never yields a validity that ends before the issue.
        d.chosen.brake_tick = 97;
        g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.kind == OrderKind::Stop);
        CHECK(g.issued_tick == 100);
        CHECK(g.valid_until_tick == 100);
    }
}

TEST_CASE("make_order: without a usable target the target fields stay empty", "[orders]") {
    Scene s;
    AgentView& a = s.agents[0];
    Decision d = open_decision(100);
    d.chosen = candidate_of(candidate::coast, {}, 102);
    Preference p = transit_preference();

    SECTION("missing target") {
        a.target = Target{};
        const Guidance g = make_order(s.world, 0, p, d, s.memory[0], false);
        CHECK(g.status == Status::MissingTarget);
        CHECK(g.reason == Reason::TargetMissing);
        CHECK(g.kind == OrderKind::Coast);
        CHECK(g.target_position == Vec3{});
        CHECK(g.position_tolerance == 0);
        CHECK(g.anchor_kind == Entity::None);
        CHECK(g.anchor == no_id);
        CHECK(g.group == 5);
        CHECK_FALSE(g.host_assist);
    }
    SECTION("stale target") {
        a.target.status = Status::StaleTarget;
        const Guidance g = make_order(s.world, 0, p, d, s.memory[0], false);
        CHECK(g.status == Status::StaleTarget);
        CHECK(g.reason == Reason::TargetStale);
        CHECK(g.target_position == Vec3{});
    }
    SECTION("active, ungrouped, no destination") {
        s.agent_in[0].group = no_id;
        a.group = npos;
        a.target = Target{};
        a.target.status = Status::Valid;
        a.target.has_goal = false;
        Guidance g = make_order(s.world, 0, p, d, s.memory[0], false);
        CHECK(g.status == Status::Valid);
        CHECK(g.reason == Reason::NoGoal);
        CHECK(g.group == no_id);
        CHECK(g.target_position == Vec3{});
        p.reason = Reason::NoGoal;  // as the preference reports it itself
        g = make_order(s.world, 0, p, d, s.memory[0], false);
        CHECK(g.reason == Reason::NoGoal);
    }
    SECTION("an ungrouped agent with a destination uses the default arrival policy") {
        s.agent_in[0].group = no_id;
        a.group = npos;
        const Guidance g = make_order(s.world, 0, p, d, s.memory[0], false);
        CHECK(g.position_tolerance == ArrivalPolicy{}.position_tolerance);
        CHECK(g.velocity_tolerance == ArrivalPolicy{}.speed_tolerance);
        CHECK(g.target_position == a.target.position);
    }
}

TEST_CASE("make_order: the most severe status wins, with its cause", "[orders]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    Decision d = open_decision(100);
    Preference p = transit_preference();
    p.reason = Reason::SpeedCap;

    // Everything at once: conflict outranks the rest.
    m.stall_stage = 4;
    a.target.status = Status::StaleTarget;
    d.kept_rest_velocity = true;
    d.evaluation.tier = tier::invariant_lost;
    d.evaluation.limiter = {Entity::Agent, 1};
    d.evaluation.violation_time = 0.4;
    d.evaluation.closest_time = 0.9;
    d.evaluation.closest_gap = -0.2;
    Guidance g = make_order(s.world, 0, p, d, m, true);
    CHECK(g.status == Status::UnavoidableConflict);
    CHECK(g.reason == Reason::InvariantLost);
    CHECK(g.phase == Phase::Recover);
    CHECK(g.host_assist);
    CHECK(g.time_to_violation == 0.4);
    CHECK(g.limiting_kind == Entity::Agent);
    CHECK(g.limiting_id == 102);
    CHECK(g.time_to_closest == 0.9);
    CHECK(g.closest_gap == -0.2);
    // The order itself is still the bounded candidate.
    CHECK(g.acceleration == Vec3{0, 1.5, 0});
    CHECK(g.acceleration_cap == 1.8);

    // Tier 4 against an obstacle, and tier 3, are conflicts with something that will not yield.
    d.evaluation.limiter = {Entity::Contact, 0};
    g = make_order(s.world, 0, p, d, m, true);
    CHECK(g.reason == Reason::ConflictImminent);
    CHECK(g.limiting_kind == Entity::Contact);
    CHECK(g.limiting_id == 7);
    d.evaluation.tier = tier::conflict;
    d.evaluation.limiter = {Entity::Contact, 1};
    g = make_order(s.world, 0, p, d, m, true);
    CHECK(g.status == Status::UnavoidableConflict);
    CHECK(g.reason == Reason::ConflictImminent);
    CHECK(g.limiting_id == 9);
    CHECK(g.host_assist);

    // No conflict: Blocked is next.
    d.evaluation = clear_evaluation();
    g = make_order(s.world, 0, p, d, m, true);
    CHECK(g.status == Status::Blocked);
    CHECK(g.reason == Reason::Stalled);
    CHECK(g.phase == Phase::Yield);
    CHECK(g.host_assist);
    CHECK(g.time_to_violation == infinity);
    p.route_blocked = true;
    CHECK(make_order(s.world, 0, p, d, m, true).reason == Reason::RouteBlocked);
    p.goal_inside_keep_out = true;
    CHECK(make_order(s.world, 0, p, d, m, true).reason == Reason::GoalInsideKeepOut);
    p.route_blocked = false;
    p.goal_inside_keep_out = false;
    // A goal that can be held but has no detour round its obstacle: the cause of a stall.
    p.goal_near_obstacle = true;
    CHECK(make_order(s.world, 0, p, d, m, true).reason == Reason::GoalInsideKeepOut);
    p.goal_near_obstacle = false;

    // Then the target.
    m.stall_stage = 3;
    g = make_order(s.world, 0, p, d, m, true);
    CHECK(g.status == Status::StaleTarget);
    CHECK(g.reason == Reason::TargetStale);
    CHECK_FALSE(g.host_assist);
    a.target.status = Status::MissingTarget;
    CHECK(make_order(s.world, 0, p, d, m, true).status == Status::MissingTarget);
    a.target.status = Status::Valid;

    // Then authority.
    g = make_order(s.world, 0, p, d, m, true);
    CHECK(g.status == Status::LimitedAuthority);
    CHECK(g.reason == Reason::AuthorityReduced);
    CHECK(g.phase == Phase::Yield);  // it is still stalled underneath
    s.agent_in[0].feedback.status = PilotStatus::Saturated;
    CHECK(make_order(s.world, 0, p, d, m, true).reason == Reason::PilotSaturated);

    // Then Waiting: a kept rest velocity is named before the stall it may have caused.
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.status == Status::Waiting);
    CHECK(g.reason == Reason::RestTransition);
    CHECK(g.phase == Phase::Yield);
    d.kept_rest_velocity = false;

    // Stage 3 without a flip having happened is plain Stalled.
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.status == Status::Waiting);
    CHECK(g.reason == Reason::Stalled);
    m.has_flipped = true;
    m.progress_tick = 40;
    m.flip_tick = 30;  // a flip of an earlier stall
    CHECK(make_order(s.world, 0, p, d, m, false).reason == Reason::Stalled);
    m.flip_tick = 90;
    CHECK(make_order(s.world, 0, p, d, m, false).reason == Reason::SideFlipped);
    m.stall_stage = 1;
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.status == Status::Waiting);
    CHECK(g.reason == Reason::Stalled);
    CHECK_FALSE(g.host_assist);

    // And Valid, with the preference's own reason.
    m.stall_stage = 0;
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.status == Status::Valid);
    CHECK(g.reason == Reason::SpeedCap);
    CHECK(g.phase == Phase::Transit);
}

TEST_CASE("make_order: a valid order says what it deviates for", "[orders]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    Decision d = open_decision(100);
    Preference p = transit_preference();
    p.phase = Phase::Approach;
    p.reason = Reason::ArrivalBraking;
    d.chosen = candidate_of(candidate::tangent, {1.0, 0.5, 0}, 102);

    SECTION("a cooperating agent") {
        d.preferred = near_evaluation({Entity::Agent, 1});
        d.evaluation = clear_evaluation();
        Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.status == Status::Valid);
        CHECK(g.reason == Reason::AvoidAgent);
        CHECK(g.phase == Phase::Avoid);
        // Higher right of way on the other side.
        s.agent_in[1].priority = 2;
        CHECK(make_order(s.world, 0, p, d, m, false).reason == Reason::YieldPriority);
        s.agent_in[1].priority = -1;
        CHECK(make_order(s.world, 0, p, d, m, false).reason == Reason::AvoidAgent);
        // An agent nobody flies is traffic.
        s.agents[1].guided = false;
        g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.reason == Reason::AvoidTraffic);
    }
    SECTION("an obstacle and traffic") {
        d.preferred = near_evaluation({Entity::Contact, 0});
        CHECK(make_order(s.world, 0, p, d, m, false).reason == Reason::AvoidObstacle);
        d.preferred = near_evaluation({Entity::Contact, 1});
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.reason == Reason::AvoidTraffic);
        CHECK(g.phase == Phase::Avoid);
    }
    SECTION("a preferred manoeuvre that failed a check") {
        d.preferred = clear_evaluation();
        d.preferred.tier = tier::correct_later;
        d.preferred.limiter = {Entity::Contact, 1};
        d.preferred.closest_gap = 40.0;  // far now, but the intent check failed
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.reason == Reason::AvoidTraffic);
        CHECK(g.phase == Phase::Avoid);
    }
    SECTION("the comfort gap grows with the closing speed") {
        d.preferred = near_evaluation({Entity::Contact, 1});
        d.preferred.closest_gap = 3.6;  // beyond required 1.5 + comfort 2.0 ...
        CHECK(make_order(s.world, 0, p, d, m, false).reason == Reason::ArrivalBraking);
        d.preferred.closing_speed = 5.0;  // ... but inside it with 0.1 s * 5 m/s on top
        CHECK(make_order(s.world, 0, p, d, m, false).reason == Reason::AvoidTraffic);
    }
    SECTION("another candidate chosen on cost alone keeps the preference's reason") {
        d.preferred = clear_evaluation();
        d.preferred.limiter = {Entity::Agent, 1};
        d.preferred.closest_gap = 30.0;  // someone is about, far outside comfort
        d.preferred.required_gap = 1.5;
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.reason == Reason::ArrivalBraking);
        CHECK(g.phase == Phase::Approach);
    }
    SECTION("repeat and coast because of a limiter give the reason but not the Avoid phase") {
        d.preferred = near_evaluation({Entity::Agent, 1});
        d.chosen = candidate_of(candidate::repeat, {0, 1, 0}, 102);
        Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.reason == Reason::AvoidAgent);
        CHECK(g.phase == Phase::Approach);
        d.chosen = candidate_of(candidate::coast, {}, 102);
        g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.kind == OrderKind::Coast);
        CHECK(g.phase == Phase::Approach);
    }
    SECTION("the preferred candidate itself never reports avoidance") {
        d.chosen = candidate_of(candidate::preferred, {0, 1.5, 0}, 102);
        d.preferred = near_evaluation({Entity::Agent, 1});
        d.evaluation = d.preferred;
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.reason == Reason::ArrivalBraking);
        CHECK(g.phase == Phase::Approach);
        // ... but the diagnosis names who is near.
        CHECK(g.limiting_kind == Entity::Agent);
        CHECK(g.limiting_id == 102);
        CHECK(g.time_to_closest == 3.0);
        CHECK(g.closest_gap == 2.0);
        CHECK(g.time_to_violation == infinity);
    }
    SECTION("tier 1 is Valid with NoCleanStop") {
        d.preferred = near_evaluation({Entity::Contact, 1});
        d.evaluation = near_evaluation({Entity::Contact, 1});
        d.evaluation.tier = tier::no_clean_stop;
        d.evaluation.violation_time = 6.0;
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.status == Status::Valid);
        CHECK(g.reason == Reason::NoCleanStop);
        CHECK_FALSE(g.host_assist);
        CHECK(g.time_to_violation == infinity);  // finite only for UnavoidableConflict
    }
}

TEST_CASE("make_order: with no limiter the diagnosis names what shaped the preference",
          "[orders]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    const Decision d = open_decision(100);
    Preference p = transit_preference();

    m.detour_obstacle = 7;
    Guidance g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.limiting_kind == Entity::None);  // latched, but the preference is not on a detour

    p.phase = Phase::Detour;
    p.reason = Reason::Detour;
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.limiting_kind == Entity::Contact);
    CHECK(g.limiting_id == 7);
    CHECK(g.time_to_closest == infinity);
    CHECK(g.reason == Reason::Detour);
    CHECK(g.phase == Phase::Detour);

    p.route_blocker = {Entity::Contact, 1};
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.limiting_id == 9);

    // An index outside the world names nothing.
    Decision bad = d;
    bad.evaluation.limiter = {Entity::Agent, 17};
    p = transit_preference();
    m.detour_obstacle = no_id;
    g = make_order(s.world, 0, p, bad, m, false);
    CHECK(g.limiting_kind == Entity::None);
    CHECK(g.limiting_id == no_id);
}

// Found in the crowded benchmark scenes: an agent stood 2 m short of its berth because a
// stranded neighbour sat inside the comfort gap of the way in. Standing still met nothing,
// so its Waiting and Blocked orders named no limiter, and the stall ladder, which steps round
// and flips against the remembered limiter, had nothing to work with.
TEST_CASE("make_order: a stalled agent that meets nothing itself names what its preference "
          "ran into",
          "[orders]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    Decision d = open_decision(100);
    const Preference p = transit_preference();
    d.chosen = candidate_of(candidate::repeat, {}, 102);  // stands still, clear of everything
    d.evaluation = clear_evaluation();
    d.preferred = near_evaluation({Entity::Agent, 1});  // moving on would crowd agent 102

    // Not stalled: the diagnosis is the chosen manoeuvre's, as it always was.
    Guidance g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.status == Status::Valid);
    CHECK(g.limiting_kind == Entity::None);
    CHECK(g.limiting_id == no_id);

    for (std::uint8_t stage = 1; stage <= 4; ++stage) {
        m.stall_stage = stage;
        g = make_order(s.world, 0, p, d, m, false);
        CHECK(g.status == (stage == 4 ? Status::Blocked : Status::Waiting));
        CHECK(g.limiting_kind == Entity::Agent);
        CHECK(g.limiting_id == 102);
        // The closest approach stays that of the order given: nothing is near it.
        CHECK(g.time_to_closest == infinity);
        CHECK(g.closest_gap == infinity);
        // ... and it is what the ladder remembers for its sidestep and its flip.
        AgentMemory after = m;
        commit_plan(s.world, 0, d, g, after);
        CHECK(after.limiter_kind == Entity::Agent);
        CHECK(after.limiter_id == 102);
    }

    // A preference that failed a check against a contact is named the same way.
    d.preferred = clear_evaluation();
    d.preferred.tier = tier::correct_later;
    d.preferred.limiter = {Entity::Contact, 1};
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.status == Status::Blocked);
    CHECK(g.limiting_kind == Entity::Contact);
    CHECK(g.limiting_id == 9);

    // What the chosen manoeuvre itself comes close to still comes first.
    d.evaluation = near_evaluation({Entity::Contact, 0});
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.limiting_kind == Entity::Contact);
    CHECK(g.limiting_id == 7);
    CHECK(g.closest_gap == 2.0);

    // With nothing in the way of either, a stall names nothing: there is nothing to name.
    d.evaluation = clear_evaluation();
    d.preferred = clear_evaluation();
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.status == Status::Blocked);
    CHECK(g.limiting_kind == Entity::None);
    CHECK(g.limiting_id == no_id);
}

TEST_CASE("make_order: the start velocity includes what is still in flight", "[orders]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    a.planning.latency_ticks = 2;
    m.has_plan = true;
    m.plan_tick = 99;
    m.schedule_count = 3;
    m.schedule = {Vec3{9, 9, 9}, Vec3{1, 0, 0}, Vec3{0, 0, 2}};  // [0] was flown last tick

    const Guidance g = make_order(s.world, 0, transit_preference(), open_decision(100), m, false);

    const std::array<Vec3, 2> flying{Vec3{1, 0, 0}, Vec3{0, 0, 2}};
    PlanStart start;
    start.position = a.position;
    start.velocity = a.velocity;
    start.in_flight = flying;
    start.dt = dt;
    start.radius = a.radius;
    CHECK(g.velocity == commit_start(start).velocity);
    {
        CHECK(g.velocity.x == Approx(1.0 * dt));
        CHECK(g.velocity.y == Approx(10.0));
        CHECK(g.velocity.z == Approx(2.0 * dt));
    }
}

TEST_CASE("commit_plan: the plan repeats the order and the checked path", "[orders]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    m.limiter_kind = Entity::Contact;  // stale values that must be replaced
    m.limiter_id = 9;
    m.response_delay = 0.5;
    const AgentMemory before = m;

    // The path selection published for this agent.
    Path& path = s.contingency[0];
    path.position = a.position;
    path.velocity = a.velocity;
    path.segments[0] = {dt, {0, 1.5, 0}};
    path.count = 1;
    path.rest_time = dt;

    Decision d = open_decision(100);
    d.preferred = near_evaluation({Entity::Agent, 1});
    d.evaluation = near_evaluation({Entity::Agent, 1});
    const Guidance g = make_order(s.world, 0, transit_preference(), d, m, false);
    commit_plan(s.world, 0, d, g, m);

    CHECK(m.guided);
    CHECK(m.has_plan);
    CHECK(m.order == OrderKind::Velocity);
    CHECK(m.plan_tick == 100);
    CHECK(m.brake_tick == g.valid_until_tick);
    CHECK(m.schedule_count == 1);
    CHECK(m.schedule[0] == g.acceleration);
    CHECK(m.rest_velocity == g.rest_velocity);
    CHECK(m.fallback_brake == g.fallback_brake);
    CHECK(m.response_delay == 0.02);
    CHECK(m.hold_allowance == 0);
    CHECK(m.intent_velocity == d.chosen.intent_velocity);
    CHECK(m.candidate_index == candidate::preferred);
    CHECK(m.limiter_kind == Entity::Agent);
    CHECK(m.limiter_id == 102);
    CHECK(m.phase == g.phase);
    CHECK(m.status == g.status);
    CHECK(m.reason == g.reason);

    const PathState ahead = state_at(path, dt);
    CHECK(m.planned_position == ahead.position);
    CHECK(m.planned_velocity == ahead.velocity);
    {
        CHECK(m.planned_velocity.y == Approx(10.0 + 1.5 * dt));
        CHECK(m.planned_position.y == Approx(10.0 * dt + 0.75 * dt * dt));
    }
    {
        // What the pilot's reference reaches is what Memory expects to see next tick.
        CHECK(reference(g, dt, dt).velocity.y == Approx(m.planned_velocity.y));
    }

    // Nothing else moved: identity, latches, sides, progress, arrival, authority.
    AgentMemory expected = before;
    expected.guided = m.guided;
    expected.has_plan = m.has_plan;
    expected.order = m.order;
    expected.plan_tick = m.plan_tick;
    expected.brake_tick = m.brake_tick;
    expected.schedule_count = m.schedule_count;
    expected.schedule = m.schedule;
    expected.rest_velocity = m.rest_velocity;
    expected.fallback_brake = m.fallback_brake;
    expected.response_delay = m.response_delay;
    expected.hold_allowance = m.hold_allowance;
    expected.planned_position = m.planned_position;
    expected.planned_velocity = m.planned_velocity;
    expected.intent_velocity = m.intent_velocity;
    expected.candidate_index = m.candidate_index;
    expected.limiter_kind = m.limiter_kind;
    expected.limiter_id = m.limiter_id;
    expected.phase = m.phase;
    expected.status = m.status;
    expected.reason = m.reason;
    CHECK(expected == m);
}

TEST_CASE("commit_plan: the schedule shifts by one period per tick", "[orders]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    a.planning.latency_ticks = 2;
    const Preference p = transit_preference();

    // Tick 100, nothing in flight yet: two periods of nothing, then this order.
    Decision d = open_decision(100);
    d.chosen.acceleration = {1, 0, 0};
    Guidance g = make_order(s.world, 0, p, d, m, false);
    commit_plan(s.world, 0, d, g, m);
    REQUIRE(m.schedule_count == 3);
    CHECK(m.schedule[0] == Vec3{});
    CHECK(m.schedule[1] == Vec3{});
    CHECK(m.schedule[2] == Vec3{1, 0, 0});

    // Tick 101.
    s.world.tick = 101;
    d = open_decision(101);
    d.chosen.acceleration = {0, 2, 0};
    g = make_order(s.world, 0, p, d, m, false);
    commit_plan(s.world, 0, d, g, m);
    REQUIRE(m.schedule_count == 3);
    CHECK(m.schedule[0] == Vec3{});
    CHECK(m.schedule[1] == Vec3{1, 0, 0});
    CHECK(m.schedule[2] == Vec3{0, 2, 0});
    CHECK(m.plan_tick == 101);

    // Tick 102.
    s.world.tick = 102;
    d = open_decision(102);
    d.chosen.acceleration = {0, 0, 3};
    g = make_order(s.world, 0, p, d, m, false);
    commit_plan(s.world, 0, d, g, m);
    CHECK(m.schedule[0] == Vec3{1, 0, 0});
    CHECK(m.schedule[1] == Vec3{0, 2, 0});
    CHECK(m.schedule[2] == Vec3{0, 0, 3});

    SECTION("a skipped tick uses up two entries; the gap is flown at constant velocity") {
        s.world.tick = 104;
        d = open_decision(104);
        d.chosen.acceleration = {4, 0, 0};
        g = make_order(s.world, 0, p, d, m, false);
        commit_plan(s.world, 0, d, g, m);
        REQUIRE(m.schedule_count == 3);
        CHECK(m.schedule[0] == Vec3{0, 0, 3});
        CHECK(m.schedule[1] == Vec3{});
        CHECK(m.schedule[2] == Vec3{4, 0, 0});
    }
    SECTION("a shorter latency: the new order arrives first and replaces what was behind it") {
        a.planning.latency_ticks = 1;
        s.world.tick = 103;
        d = open_decision(103);
        d.chosen.acceleration = {4, 0, 0};
        g = make_order(s.world, 0, p, d, m, false);
        commit_plan(s.world, 0, d, g, m);
        REQUIRE(m.schedule_count == 2);
        CHECK(m.schedule[0] == Vec3{0, 2, 0});
        CHECK(m.schedule[1] == Vec3{4, 0, 0});
        CHECK(m.schedule[2] == Vec3{});  // unused entries are cleared, so Memory compares equal
    }
    SECTION("a longer latency: padded with constant velocity") {
        a.planning.latency_ticks = 4;
        s.world.tick = 103;
        d = open_decision(103);
        d.chosen.acceleration = {4, 0, 0};
        g = make_order(s.world, 0, p, d, m, false);
        commit_plan(s.world, 0, d, g, m);
        REQUIRE(m.schedule_count == 5);
        CHECK(m.schedule[0] == Vec3{0, 2, 0});
        CHECK(m.schedule[1] == Vec3{0, 0, 3});
        CHECK(m.schedule[2] == Vec3{});
        CHECK(m.schedule[3] == Vec3{});
        CHECK(m.schedule[4] == Vec3{4, 0, 0});
    }
    SECTION("long after the plan ran out nothing is in flight") {
        s.world.tick = 5000;
        d = open_decision(5000);
        d.chosen.acceleration = {4, 0, 0};
        g = make_order(s.world, 0, p, d, m, false);
        commit_plan(s.world, 0, d, g, m);
        CHECK(m.schedule[0] == Vec3{});
        CHECK(m.schedule[1] == Vec3{});
        CHECK(m.schedule[2] == Vec3{4, 0, 0});
    }
}

TEST_CASE("commit_plan: a Stop keeps the candidate's braking in the schedule", "[orders]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    Decision d = open_decision(100);
    d.chosen = candidate_of(candidate::brake, {0, -1.7, 0}, 100);
    d.chosen.intent_velocity = {0, 0.5, 0};
    const Guidance g = make_order(s.world, 0, transit_preference(), d, m, false);
    REQUIRE(g.kind == OrderKind::Stop);
    REQUIRE(g.acceleration == Vec3{});
    commit_plan(s.world, 0, d, g, m);
    CHECK(m.order == OrderKind::Stop);
    CHECK(m.schedule_count == 1);
    CHECK(m.schedule[0] == Vec3{0, -1.7, 0});  // the checked path brakes through the commit
    CHECK(m.brake_tick == 100);
    CHECK(m.candidate_index == candidate::brake);
    CHECK(m.intent_velocity == Vec3{0, 0.5, 0});
}

TEST_CASE("commit_plan: keep carries the old expiry branch on unchanged", "[orders]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    const Preference p = transit_preference();

    // Tick 100: an ordinary order, certified with the limits of that tick.
    Decision d = open_decision(100);
    Guidance g = make_order(s.world, 0, p, d, m, false);
    commit_plan(s.world, 0, d, g, m);
    REQUIRE(m.brake_tick == 102);
    REQUIRE(m.fallback_brake == 1.7);
    REQUIRE(m.response_delay == 0.02);

    // Tick 101: the limits have dropped and the target's rest velocity has changed, but the
    // agent keeps its last plan.
    a.planning.contingency_brake = 1.1;
    a.planning.response_delay = 0.3;
    a.target.rest_velocity = {3, 0, 0};
    s.world.tick = 101;
    d = open_decision(101);
    d.chosen = candidate_of(candidate::keep, {}, m.brake_tick);
    d.chosen.rest_velocity = m.rest_velocity;
    d.kept_rest_velocity = true;
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.kind == OrderKind::Coast);
    CHECK(g.status == Status::Waiting);
    CHECK(g.reason == Reason::RestTransition);
    CHECK(g.phase == Phase::Recover);
    CHECK(g.valid_until_tick == 102);
    CHECK(g.fallback_brake == 1.7);
    CHECK(g.rest_velocity == Vec3{0, 0.5, 0});
    commit_plan(s.world, 0, d, g, m);
    CHECK(m.order == OrderKind::Coast);
    CHECK(m.plan_tick == 101);
    CHECK(m.brake_tick == 102);
    CHECK(m.fallback_brake == 1.7);
    CHECK(m.response_delay == 0.02);
    CHECK(m.rest_velocity == Vec3{0, 0.5, 0});
    CHECK(m.schedule_count == 1);
    CHECK(m.schedule[0] == Vec3{});

    // Tick 102: its brake tick has come; keeping now is a Stop, still on the old branch.
    s.world.tick = 102;
    d.chosen = candidate_of(candidate::keep, {0, -1.7, 0}, m.brake_tick);
    d.chosen.rest_velocity = m.rest_velocity;
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.kind == OrderKind::Stop);
    CHECK(g.fallback_brake == 1.7);
    commit_plan(s.world, 0, d, g, m);
    CHECK(m.order == OrderKind::Stop);
    CHECK(m.brake_tick == 102);
    CHECK(m.schedule[0] == Vec3{0, -1.7, 0});
    CHECK(m.response_delay == 0.02);

    // Tick 103: and stays one (the remembered brake tick is still in the past).
    s.world.tick = 103;
    d.chosen = candidate_of(candidate::keep, {0, -1.7, 0}, m.brake_tick);
    d.chosen.rest_velocity = m.rest_velocity;
    g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.kind == OrderKind::Stop);
    CHECK(g.valid_until_tick == 103);
    commit_plan(s.world, 0, d, g, m);
    CHECK(m.brake_tick == 103);

    // A new ordinary order adopts this tick's limits again.
    s.world.tick = 104;
    d = open_decision(104);
    d.chosen.rest_velocity = {3, 0, 0};
    g = make_order(s.world, 0, p, d, m, false);
    commit_plan(s.world, 0, d, g, m);
    CHECK(m.fallback_brake == 1.1);
    CHECK(m.response_delay == 0.3);
    CHECK(m.rest_velocity == Vec3{3, 0, 0});
}

TEST_CASE("commit_plan: a Hold remembers its allowance and no acceleration", "[orders]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    Decision d = open_decision(100);
    d.chosen = candidate_of(candidate::hold, {}, 102);
    d.chosen.intent_velocity = {0, 0.5, 0};
    Guidance g = make_order(s.world, 0, transit_preference(), d, m, false);
    commit_plan(s.world, 0, d, g, m);
    CHECK(m.order == OrderKind::Hold);
    CHECK(m.schedule_count == 1);
    CHECK(m.schedule[0] == Vec3{});
    CHECK(m.hold_allowance == hold_allowance(s.group_in[0].arrival, s.config));
    {
        CHECK(m.hold_allowance == Approx(1.5 * 0.4));
    }

    // Leaving the hold drops the allowance.
    s.world.tick = 101;
    d = open_decision(101);
    g = make_order(s.world, 0, transit_preference(), d, m, false);
    commit_plan(s.world, 0, d, g, m);
    CHECK(m.order == OrderKind::Velocity);
    CHECK(m.hold_allowance == 0);
}

TEST_CASE("clear_plan: drops the plan and keeps who the agent is", "[orders]") {
    Scene s;
    AgentMemory& m = s.memory[0];
    Decision d = open_decision(100);
    const Guidance g = make_order(s.world, 0, transit_preference(), d, m, false);
    commit_plan(s.world, 0, d, g, m);
    m.group_revision = 3;
    m.side_count = 1;
    m.sides[0] = {Entity::Agent, 102, {0, 0, 1}, 99, true};
    m.has_virtual_slot = true;
    m.virtual_slot = {1, 2, 3};
    m.waypoint_index = 2;
    m.leg_length = 480;
    m.detour_obstacle = 7;
    m.detour_normal = {0, 0, 1};
    m.authority_scale = 0.64;
    m.derated = true;
    m.derated_tick = 80;
    m.has_flipped = true;
    m.flip_tick = 70;
    m.best_remaining = 120;
    m.progress_tick = 60;
    m.stall_stage = 3;
    m.holding = true;
    m.inside = true;
    m.arrived = true;
    m.hold_since = 50;
    m.coasting = true;

    clear_plan(m);

    // Exactly a fresh memory, but for what is kept.
    AgentMemory expected;
    expected.id = 101;
    expected.group = 5;
    expected.group_revision = 3;
    expected.lateral_axis = {1, 0, 0};
    expected.side_count = 1;
    expected.sides[0] = {Entity::Agent, 102, {0, 0, 1}, 99, true};
    expected.has_virtual_slot = true;
    expected.virtual_slot = {1, 2, 3};
    expected.waypoint_index = 2;
    expected.leg_length = 480;
    expected.detour_obstacle = 7;
    expected.detour_normal = {0, 0, 1};
    expected.authority_scale = 0.64;
    expected.derated = true;
    expected.derated_tick = 80;
    expected.has_flipped = true;
    expected.flip_tick = 70;
    CHECK(m == expected);
    CHECK_FALSE(m.guided);
    CHECK_FALSE(m.has_plan);
    CHECK(m.status == Status::NoControl);
    CHECK(m.phase == Phase::Inactive);

    // Idempotent.
    clear_plan(m);
    CHECK(m == expected);
}

TEST_CASE("orders and progress together: a blocked agent asks for help, then recovers",
          "[orders][progress]") {
    Scene s;
    AgentView& a = s.agents[0];
    AgentMemory& m = s.memory[0];
    const Preference p = transit_preference();
    Decision d = open_decision(100);
    d.chosen = candidate_of(candidate::brake, {}, 100);
    d.preferred = near_evaluation({Entity::Contact, 0});
    d.preferred.tier = tier::correct_later;
    d.evaluation = near_evaluation({Entity::Contact, 0});

    Status last = Status::Valid;
    bool flipped_reported = false;
    Tick first_waiting = 0;
    Tick first_blocked = 0;
    for (Tick tick = 100; tick <= 420; ++tick) {
        s.world.tick = tick;
        d.chosen.brake_tick = tick;
        update_stall(a, m, s.config, tick, dt);
        const Guidance g = make_order(s.world, 0, p, d, m, false);
        commit_plan(s.world, 0, d, g, m);
        update_arrival(a, ArrivalPolicy{}, false, m, tick, dt);
        CHECK(static_cast<int>(g.status) >= static_cast<int>(last));  // only ever escalates
        last = g.status;
        if (g.status == Status::Waiting && first_waiting == 0) {
            first_waiting = tick;
        }
        if (g.status == Status::Blocked && first_blocked == 0) {
            first_blocked = tick;
        }
        flipped_reported = flipped_reported || g.reason == Reason::SideFlipped;
        CHECK(g.host_assist == (g.status == Status::Blocked));
        CHECK(m.limiter_kind == Entity::Contact);
        CHECK(m.limiter_id == 7);
    }
    CHECK(first_waiting == 140);
    CHECK(first_blocked == 400);
    // The limiter that commit_plan recorded is what the ladder flipped against: only a
    // latched side or a detour round it can be flipped, and here there is neither.
    CHECK_FALSE(flipped_reported);
    CHECK_FALSE(m.has_flipped);

    // The way opens: progress, and the next order is Valid again.
    a.point = a.position + Vec3{0, 1, 0};
    s.world.tick = 421;
    update_stall(a, m, s.config, 421, dt);
    d = open_decision(421);
    const Guidance g = make_order(s.world, 0, p, d, m, false);
    CHECK(g.status == Status::Valid);
    CHECK_FALSE(g.host_assist);
    CHECK(g.phase == Phase::Transit);
}
