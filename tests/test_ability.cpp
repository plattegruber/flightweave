// Ability, flown: agents whose limits are not the school drone's.
//
// The school's drones accelerate and brake alike, in every direction, at once. Here are the
// others: one that brakes harder than it accelerates and one that brakes less, one with a
// body-axis box, one whose orders take four ticks to take hold and whose thrust needs time to
// swing. Each is flown on realised trajectories, alone, in a crossing and among the school,
// with a pilot that enforces its real limits (the reference pilot, or LaggedPilot for the slow
// one). What is asked of every flight: the pilot never has to cut an order back (no
// saturation), the library never derates the agent for being what its Ability says, and the
// host's swept clearance check holds.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include "flight_mini.h"
#include "flight_support.h"
#include "lagged_pilot.h"
#include "planning_limits.h"

using Catch::Approx;
using flightweave::Ability;
using flightweave::Status;
using flightweave::Vec3;
using flightweave::length;

namespace {

using namespace flight_test;

// --- The abilities ----------------------------------------------------------------------------

Ability school_ability() {
    return mini::drone(1, Vec3{}, Vec3{}).ability;
}

Ability hard_braking() {
    Ability a = school_ability();
    a.max_braking = 4.0;
    return a;
}

Ability soft_braking() {
    Ability a = school_ability();
    a.max_braking = 1.0;
    return a;
}

// Weak along body Z, and weaker backward than forward along body X.
Ability boxed() {
    Ability a = school_ability();
    a.has_axis_limits = true;
    a.axis_positive = Vec3{2.0, 2.0, 0.8};
    a.axis_negative = Vec3{1.0, 2.0, 0.8};
    return a;
}

// Four ticks of latency at 20 Hz, and a thrust that needs `response` seconds to swing.
Ability slow(double response = 0.3) {
    Ability a = school_ability();
    a.command_latency = 0.2;
    a.response_time = response;
    return a;
}

bool is_slow(const Ability& a) {
    return a.command_latency > 0.0 || a.response_time > 0.0;
}

std::unique_ptr<fwhost::Pilot> pilot_for(const Ability& a) {
    if (is_slow(a)) {
        return std::make_unique<LaggedPilot>(a.command_latency, a.response_time);
    }
    return std::make_unique<fwhost::ReferencePilot>();
}

// What every flight of the small host must show for every agent.
void check_clean(const mini::World& w) {
    REQUIRE(w.rejected == 0);
    for (std::size_t i = 0; i < w.agents.size(); ++i) {
        INFO("agent " << w.agents[i].id);
        CHECK(w.saturated_ticks[i] == 0);
        CHECK(w.lowest_scale[i] == 1.0);
        // A moving order is flown as the reference motion says: to rounding by the reference
        // pilot, within the lag of its thrust by the slow one.
        CHECK(w.tracking_error[i] <= (is_slow(w.agents[i].ability) ? 0.05 : 1e-6));
    }
    CHECK(w.count_status(Status::LimitedAuthority) == 0);
    CHECK(w.count_status(Status::UnavoidableConflict) == 0);
    CHECK(w.count_status(Status::Blocked) == 0);
}

// The realised acceleration of agent `i` stays inside `ability` at every physics step: the
// ellipse between acceleration and braking, and the box (identity attitude).
double worst_excess(const mini::World& w, std::size_t i, const Ability& ability) {
    double worst = -flightweave::infinity;
    for (std::size_t f = 0; f + 1 < w.frames.size(); ++f) {
        const Vec3 before = w.frames[f][i].velocity;
        const Vec3 a = (w.frames[f + 1][i].velocity - before) * static_cast<double>(mini::World::physics_hz);
        const double size = length(a);
        if (size > 1e-9) {
            const double limit = fwhost::attainable_acceleration(ability, a * (1.0 / size), before);
            worst = std::max(worst, size - limit);
        }
    }
    return worst;
}

// --- Scenes -----------------------------------------------------------------------------------

// One agent flying +Y at `speed` whose destination is 200 m behind it: it brakes, passes
// through rest and comes back.
mini::World turn_back(const Ability& ability, double speed = 10.0) {
    mini::World w;
    w.agents.push_back(mini::drone(1, Vec3{}, Vec3{0, -200, 0}));
    w.agents[0].velocity = Vec3{0, speed, 0};
    w.agents[0].ability = ability;
    w.pilot_factory = [ability](std::size_t) { return pilot_for(ability); };
    w.start();
    w.run_until(70.0);
    return w;
}

// Three drones whose straight lines all cross at the origin at the same time. The first has
// the ability under test, the other two are school drones.
mini::World crossing(const Ability& ability) {
    mini::World w;
    w.agents.push_back(mini::drone(1, Vec3{0, -150, 0}, Vec3{0, 150, 0}));
    w.agents.push_back(mini::drone(2, Vec3{0, 150, 0}, Vec3{0, -150, 0}));
    w.agents.push_back(mini::drone(3, Vec3{-150, 0, 0}, Vec3{150, 0, 0}));
    w.agents[0].ability = ability;
    w.pilot_factory = [ability](std::size_t i) {
        return i == 0 ? pilot_for(ability) : std::make_unique<fwhost::ReferencePilot>();
    };
    w.start();
    w.run_until(90.0);
    return w;
}

void check_crossing(const mini::World& w) {
    check_clean(w);
    const mini::Gap gap = w.smallest_gap();
    INFO("smallest swept gap " << gap.gap << " m at " << gap.time << " s (" << gap.first << ", "
                               << gap.second << ")");
    CHECK(gap.gap >= 1.0);
    CHECK(w.settled(0, Vec3{0, 150, 0}));
    CHECK(w.settled(1, Vec3{0, -150, 0}));
    CHECK(w.settled(2, Vec3{150, 0, 0}));
    CHECK(w.count_status(Status::Valid) == 3 * w.orders.size());
}

// The school with five of its drones replaced.
fwhost::Scenario mixed_school(bool with_intruder) {
    fwhost::Scenario scenario = fwhost::with_crossing(school(), with_intruder);
    // The acceptance limit of the scene has to admit the hard brake; every agent is still
    // held to its own Ability, whichever is less.
    scenario.acceleration_limit = 4.0;
    for (fwhost::AgentSpec& a : scenario.agents) {
        if (a.id == 104) a.ability = slow(0.3);
        if (a.id == 107) a.ability = soft_braking();
        if (a.id == 113) a.ability = hard_braking();
        if (a.id == 119) a.ability = boxed();
        if (a.id == 125) {
            a.ability.max_acceleration = 1.0;
            a.ability.max_braking = 3.0;
        }
    }
    return scenario;
}

Flight fly_mixed(const fwhost::Scenario& scenario) {
    fwhost::SimOptions options;
    options.pilot_factory = [](const fwhost::AgentSpec& spec) { return pilot_for(spec.ability); };
    return fly(scenario, options);
}

double lowest_scale(const Flight& flight) {
    double lowest = 1.0;
    for (const flightweave::AgentDebug& record : flight.debug) {
        lowest = record.authority_scale < lowest ? record.authority_scale : lowest;
    }
    return lowest;
}

}  // namespace

// --- Braking harder than accelerating ---------------------------------------------------------

TEST_CASE("ability: an acceleration is kept up for the whole period or shortened",
          "[ability][limits]") {
    using namespace flightweave::detail;
    const flightweave::Config config;
    flightweave::Agent agent = mini::drone(1, Vec3{}, Vec3{});
    agent.ability = hard_braking();
    const Planning planning =
            planning_limits(agent, flightweave::AgentMemory{}, config, 0.05, 0.0, Vec3{});
    const double dt = 0.05;
    const double forward = 0.9 * 2.0;
    const double braking = 0.9 * 4.0;
    const Vec3 against{0, -10, 0};

    // Fast: braking all the way through the period, the whole braking share.
    Vec3 out = sustained_acceleration(agent, planning, config, against, Vec3{0, 10, 0}, dt);
    CHECK(out.y == Approx(-braking).epsilon(1e-12));
    // Slow: 3.6 m/s^2 for 0.05 s would take 0.1 m/s through rest and out the other side at a
    // rate the body only has for braking. What lasts is the acceleration that ends the
    // period at rest, 0.1 / 0.05 = 2 m/s^2 ...
    out = sustained_acceleration(agent, planning, config, against, Vec3{0, 0.1, 0}, dt);
    CHECK(out.y == Approx(-2.0).epsilon(1e-5));
    CHECK(out.y >= -2.0);
    CHECK(out.x == 0.0);
    // ... or, if even the forward share passes rest, the forward share.
    out = sustained_acceleration(agent, planning, config, against, Vec3{0, 0.05, 0}, dt);
    CHECK(out.y == Approx(-forward).epsilon(1e-12));
    // Exactly to rest keeps its braking rate: that is the brake candidate's last step.
    out = sustained_acceleration(agent, planning, config, Vec3{0, -0.17 / dt, 0}, Vec3{0, 0.17, 0},
                                 dt);
    CHECK(out.y == Approx(-3.4).epsilon(1e-12));
    // At rest, and along the motion, there is nothing to brake: the forward share.
    out = sustained_acceleration(agent, planning, config, against, Vec3{}, dt);
    CHECK(out.y == Approx(-forward).epsilon(1e-12));
    out = sustained_acceleration(agent, planning, config, Vec3{0, 10, 0}, Vec3{0, 0.1, 0}, dt);
    CHECK(out.y == Approx(forward).epsilon(1e-12));

    // Obliquely the heading comes round during the period, and the limit falls with it: the
    // result is what is attainable at the heading the period ends with, and it is parallel to
    // the request.
    const Vec3 request{3, -4, 0};
    const Vec3 velocity{0, 0.3, 0};
    out = sustained_acceleration(agent, planning, config, request, velocity, dt);
    const Vec3 at_start = clamp_acceleration(agent, planning, config, request, Vec3{0, 1, 0});
    CHECK(length(out) < length(at_start));
    CHECK(length(out) > forward);
    CHECK(out.x * request.y - out.y * request.x == Approx(0.0).margin(1e-12));
    const Vec3 end = velocity + out * dt;
    CHECK(length(out) <= 0.9 * attainable_acceleration(agent, planning.scale, request, end) + 1e-12);
    CHECK(length(out) == Approx(0.9 * attainable_acceleration(agent, planning.scale, request, end))
                                 .epsilon(1e-4));

    // An agent that does not brake harder than it accelerates is clamped exactly as before.
    flightweave::Agent plain = mini::drone(2, Vec3{}, Vec3{});
    plain.ability = soft_braking();
    const Planning theirs =
            planning_limits(plain, flightweave::AgentMemory{}, config, 0.05, 0.0, Vec3{});
    for (const Vec3 v : {Vec3{0, 10, 0}, Vec3{0, 0.01, 0}, Vec3{0.2, -0.1, 0.3}, Vec3{}}) {
        for (const Vec3 a : {Vec3{0, -10, 0}, Vec3{3, -4, 12}, Vec3{0.1, 0.2, 0}, Vec3{-5, 5, 5}}) {
            CHECK(sustained_acceleration(plain, theirs, config, a, v, dt) ==
                  clamp_acceleration(plain, theirs, config, a, flightweave::normalized(v)));
        }
    }
}

TEST_CASE("ability flight: braking harder than accelerating, through rest and back",
          "[ability][flight]") {
    // The defects this flight found: the order's acceleration cap was the expiry brake
    // (0.85 of the braking) while a commit against the motion asked for 0.9 of it, so the
    // pilot cut back every braking order, reported saturation and the library derated the
    // agent to its floor within eight ticks; and a brake carried through rest asked for the
    // braking rate in what had become the forward direction.
    for (const double braking : {4.0, 6.0, 16.0}) {
        Ability ability = school_ability();
        ability.max_braking = braking;
        if (braking > 4.0) {
            ability.max_acceleration = braking == 6.0 ? 1.0 : 0.5;
        }
        const mini::World w = turn_back(ability);
        INFO("acceleration " << ability.max_acceleration << ", braking " << braking);
        check_clean(w);
        CHECK(w.settled(0, Vec3{0, -200, 0}));
        // It really used its brake, and never more than the body has.
        CHECK(w.peak_acceleration(0) == Approx(0.9 * braking).epsilon(1e-6));
        CHECK(worst_excess(w, 0, ability) <= 1e-9);
        for (const std::vector<flightweave::Guidance>& tick : w.orders) {
            REQUIRE(length(tick[0].acceleration) <= tick[0].acceleration_cap * (1 + 1e-12));
        }
    }
}

TEST_CASE("ability flight: braking less than accelerating", "[ability][flight]") {
    // (From 5 m/s: receding from its destination for much longer than that, an agent is
    // reported Blocked by the stall ladder, which is not what this flight is about.)
    const mini::World w = turn_back(soft_braking(), 5.0);
    check_clean(w);
    CHECK(w.settled(0, Vec3{0, -200, 0}));
    CHECK(worst_excess(w, 0, soft_braking()) <= 1e-9);
    // Against the motion it never had more than its brake's share: 5 m/s take over 5.5 s.
    std::size_t reversed = 0;
    while (reversed < w.frames.size() && w.frames[reversed][0].velocity.y > 0.0) {
        ++reversed;
    }
    CHECK(static_cast<double>(reversed) / mini::World::physics_hz >= 5.0 / 0.9);
    CHECK(static_cast<double>(reversed) / mini::World::physics_hz <= 5.0 / 0.9 + 0.5);
}

TEST_CASE("ability flight: each kind of agent in a three-way crossing", "[ability][flight]") {
    SECTION("school drones") { check_crossing(crossing(school_ability())); }
    SECTION("brakes harder than it accelerates") { check_crossing(crossing(hard_braking())); }
    SECTION("brakes less than it accelerates") { check_crossing(crossing(soft_braking())); }
    SECTION("a body-axis box") {
        const mini::World w = crossing(boxed());
        check_crossing(w);
        CHECK(worst_excess(w, 0, boxed()) <= 1e-9);
    }
    SECTION("four ticks of latency and a slow thrust") { check_crossing(crossing(slow(0.3))); }
    SECTION("four ticks of latency and a very slow thrust") { check_crossing(crossing(slow(1.0))); }
}

// --- The body-axis box ------------------------------------------------------------------------

TEST_CASE("ability: the expiry brake fits inside the body-axis box", "[ability][limits]") {
    using namespace flightweave::detail;
    const flightweave::Config config;
    flightweave::Agent agent = mini::drone(1, Vec3{}, Vec3{});
    agent.ability = boxed();
    const Planning planning =
            planning_limits(agent, flightweave::AgentMemory{}, config, 0.05, 0.0, Vec3{});
    // The brake acts against whatever the velocity is at expiry: only the smallest face is
    // attainable in every direction.
    CHECK(planning.contingency_brake == Approx(0.85 * 0.8));
    CHECK(planning.arrival_brake == Approx(0.60 * 0.8));
    CHECK(planning.acceleration == Approx(0.9 * 2.0));
    for (const Vec3 d : {Vec3{1, 0, 0}, Vec3{-1, 0, 0}, Vec3{0, 0, 1}, Vec3{0.6, 0, -0.8},
                         Vec3{-0.5, 0.5, 0.7071}}) {
        CHECK(planning.contingency_brake <=
              attainable_acceleration(agent, planning.scale, d, d * -1.0) + 1e-12);
    }
    // A box that is wider than the braking limit changes nothing.
    agent.ability.axis_positive = Vec3{5, 5, 5};
    agent.ability.axis_negative = Vec3{5, 5, 5};
    CHECK(planning_limits(agent, flightweave::AgentMemory{}, config, 0.05, 0.0, Vec3{})
                  .contingency_brake == Approx(0.85 * 2.0));
}

TEST_CASE("ability flight: a boxed agent flies its expiry brake without saturating",
          "[ability][flight]") {
    // Climbing diagonally at cruise speed, then the coordination stops: the order in force
    // expires and the pilot flies its Stop branch. The brake points down and back along body
    // X, where the box allows 0.8 and 1.0 m/s^2; 0.85 of the nominal braking would be 1.7.
    mini::World w;
    w.agents.push_back(mini::drone(1, Vec3{}, Vec3{-600, 300, 500}));
    w.agents[0].ability = boxed();
    w.start();
    w.run_until(30.0);
    const double speed = length(w.frames.back()[0].velocity);
    REQUIRE(speed > 12.0);
    w.silent = true;
    w.run_until(60.0);
    CHECK(w.saturated_ticks[0] == 0);
    CHECK(w.tracking_error[0] <= 1e-6);
    CHECK(length(w.frames.back()[0].velocity) <= 1e-9);
    CHECK(worst_excess(w, 0, boxed()) <= 1e-9);
    CHECK(w.orders.back()[0].fallback_brake == Approx(0.85 * 0.8));
}

// --- Latency and response ---------------------------------------------------------------------

TEST_CASE("ability: a pilot is given its response time before its acceleration is judged",
          "[ability][limits]") {
    using namespace flightweave::detail;
    const flightweave::Config config;
    const double dt = 0.05;
    flightweave::Agent in = mini::drone(1, Vec3{}, Vec3{});
    in.ability.response_time = 0.2;  // four periods
    in.feedback.has_achieved_acceleration = true;
    in.feedback.status = flightweave::PilotStatus::Tracking;
    AgentView view;
    view.in = &in;

    // A plan that orders `a` for the period after `tick`, as commit_plan leaves it.
    const auto plan = [](flightweave::AgentMemory& m, flightweave::Tick tick, Vec3 a) {
        m.has_plan = true;
        m.order = flightweave::OrderKind::Velocity;
        m.plan_tick = tick;
        m.schedule_count = 1;
        m.schedule[0] = a;
        m.planned_position = Vec3{};
    };
    flightweave::AgentMemory memory;
    const Vec3 order{0, 1.8, 0};
    // The order steps from nothing to 1.8 m/s^2 at tick 10. The thrust swings up over four
    // periods; the mean acceleration of each is what the host reports.
    const double achieved[] = {0.2, 0.7, 1.2, 1.6, 1.8, 1.8};
    for (int k = 0; k < 6; ++k) {
        const flightweave::Tick tick = 10 + static_cast<flightweave::Tick>(k);
        plan(memory, tick, order);
        in.feedback.achieved_acceleration = Vec3{0, achieved[k], 0};
        INFO("period " << k);
        CHECK_FALSE(update_authority(view, memory, config, tick + 1, 1, dt));
        CHECK(memory.settling);
        CHECK(memory.settled_tick == 10);
        CHECK(memory.settled_order == order);
    }
    CHECK(memory.authority_scale == 1.0);

    // Once the response time has passed a shortfall counts: the order began to act at tick
    // 10, so the first period that is judged is the one that began at tick 14.
    for (int k = 0; k < 6; ++k) {
        flightweave::AgentMemory fresh;
        bool derated = false;
        for (int j = 0; j <= k; ++j) {
            const flightweave::Tick tick = 10 + static_cast<flightweave::Tick>(j);
            plan(fresh, tick, order);
            in.feedback.achieved_acceleration = Vec3{0, 0.5, 0};
            derated = update_authority(view, fresh, config, tick + 1, 1, dt);
        }
        INFO("a pilot stuck at 0.5 m/s^2, period " << k);
        CHECK(derated == (k >= 4));
    }

    // A change of order starts the wait again; a drift inside the band does not.
    flightweave::AgentMemory drifting;
    for (int k = 0; k < 8; ++k) {
        const flightweave::Tick tick = 10 + static_cast<flightweave::Tick>(k);
        plan(drifting, tick, order + Vec3{0.005 * k, 0, 0});
        in.feedback.achieved_acceleration = order;
        CHECK_FALSE(update_authority(view, drifting, config, tick + 1, 1, dt));
    }
    CHECK(drifting.settled_tick == 10);
    plan(drifting, 18, Vec3{0, -1.8, 0});
    in.feedback.achieved_acceleration = Vec3{0, 1.2, 0};  // still swinging round
    CHECK_FALSE(update_authority(view, drifting, config, 19, 1, dt));
    CHECK(drifting.settled_tick == 18);
    CHECK(drifting.settled_order == (Vec3{0, -1.8, 0}));

    // Saturation is the pilot's own word and is never waited for.
    flightweave::AgentMemory saturated;
    plan(saturated, 10, order);
    in.feedback.status = flightweave::PilotStatus::Saturated;
    CHECK(update_authority(view, saturated, config, 11, 1, dt));
    in.feedback.status = flightweave::PilotStatus::Tracking;

    // Without a response time every period is judged, as it always was.
    in.ability.response_time = 0.0;
    flightweave::AgentMemory prompt;
    plan(prompt, 10, order);
    in.feedback.achieved_acceleration = Vec3{0, 0.5, 0};
    CHECK(update_authority(view, prompt, config, 11, 1, dt));

    // A Hold has no ordered acceleration: nothing is judged and the run ends.
    flightweave::AgentMemory holding = drifting;
    holding.order = flightweave::OrderKind::Hold;
    holding.plan_tick = 19;
    CHECK_FALSE(update_authority(view, holding, config, 20, 1, dt));
    CHECK_FALSE(holding.settling);
}

TEST_CASE("ability flight: a slow agent stops inside its certified contingency",
          "[ability][flight]") {
    // Cruising, then the coordination stops. What was certified at the last tick: the four
    // orders still on their way, the commit, one tick of grace plus the response time, and
    // the expiry brake. The pilot with the declared latency and response must come to rest
    // no further on than that, and not before the orders on their way have been flown.
    for (const double response : {0.0, 0.3, 1.0}) {
        const Ability ability = slow(response);
        mini::World w;
        w.agents.push_back(mini::drone(1, Vec3{}, Vec3{0, 2000, 0}));
        w.agents[0].ability = ability;
        w.pilot_factory = [ability](std::size_t) { return pilot_for(ability); };
        w.start();
        w.run_until(25.0);
        const mini::Sample last = w.frames.back()[0];
        const flightweave::Guidance order = w.orders.back()[0];
        REQUIRE(length(last.velocity) > 12.0);
        // The last coordination tick was one period before this instant.
        const mini::Sample at_order = w.frames[w.frames.size() - 1 - mini::World::ratio][0];
        w.silent = true;
        w.run_until(60.0);
        INFO("response time " << response << " s");
        CHECK(w.saturated_ticks[0] == 0);
        CHECK(w.lowest_scale[0] == 1.0);
        CHECK(length(w.frames.back()[0].velocity) <= 1e-6);

        const double dt = 1.0 / mini::World::coordination_hz;
        const double speed = length(at_order.velocity);
        const double flown = length(w.frames.back()[0].position - at_order.position);
        const double grace = static_cast<double>(order.valid_until_tick - order.issued_tick) * dt;
        const double brake = speed * speed / (2.0 * order.fallback_brake);
        const double certified = speed * (4 * dt + grace + response) + brake;
        INFO("flown " << flown << " m, certified " << certified << " m");
        CHECK(order.fallback_brake == Approx(0.85 * 2.0));
        CHECK(flown <= certified + 1e-6);
        CHECK(flown >= speed * (4 * dt + grace) + brake - 1e-6);
    }
}

TEST_CASE("ability flight: a slow, latent agent among the school", "[ability][flight][a01]") {
    // Agent 113 flies in the middle of the school. Its orders take hold four ticks after
    // they are issued and its thrust needs 0.3 s to swing; everyone else is a school drone.
    // The defect this flight found: the achieved acceleration was compared with the order of
    // the same period, so every change of order derated the agent for the lag it had
    // declared (to 0.42 of its limits and 20 LimitedAuthority ticks in this flight).
    for (const bool with_intruder : {false, true}) {
        fwhost::Scenario scenario = fwhost::with_crossing(school(), with_intruder);
        for (fwhost::AgentSpec& a : scenario.agents) {
            if (a.id == 113) a.ability = slow(0.3);
        }
        const Flight flight = fly_mixed(scenario);
        INFO((with_intruder ? "crossing" : "baseline"));
        INFO(failures_of(flight.summary));
        REQUIRE(flight.summary.passed());
        CHECK(flight.summary.arrived == 30);
        CHECK(flight.summary.min_gap.gap >= 1.0);
        CHECK(flight.summary.saturation_ticks == 0);
        CHECK(lowest_scale(flight) == 1.0);
        CHECK(count_status(flight, Status::Valid) ==
              30 * flight.recording.coordination.size());
        const fwhost::AgentOutcome& slow_one = flight.summary.agents[index_of(flight, 113)];
        CHECK(slow_one.arrived);
        CHECK(slow_one.peak_acceleration <= 1.8 * (1 + 1e-9));
        CHECK(slow_one.min_gap >= 1.0);
        // It is flown with four orders on their way from the first tick to the last.
        for (const flightweave::AgentDebug& record : flight.debug) {
            if (record.id == 113) {
                REQUIRE(record.tracking_error <= 0.01);
            }
        }
        if (with_intruder) {
            CHECK(flight.summary.min_gap_intruder.gap >= 1.0);
            CHECK(flight.summary.min_gap_intruder.gap < 50.0);
        }
    }
}

TEST_CASE("ability flight: five different agents among the school", "[ability][flight][a01]") {
    // 104 slow and latent, 107 with half the brake, 113 with twice the brake, 119 with a
    // body-axis box, 125 with half the acceleration and one and a half times the brake.
    for (const bool with_intruder : {false, true}) {
        const Flight flight = fly_mixed(mixed_school(with_intruder));
        INFO((with_intruder ? "crossing" : "baseline"));
        INFO(failures_of(flight.summary));
        REQUIRE(flight.summary.passed());
        CHECK(flight.summary.arrived == 30);
        CHECK(flight.summary.min_gap.gap >= 1.0);
        CHECK(flight.summary.saturation_ticks == 0);
        CHECK(lowest_scale(flight) == 1.0);
        CHECK(count_status(flight, Status::LimitedAuthority) == 0);
        CHECK(count_status(flight, Status::UnavoidableConflict) == 0);
        CHECK(count_status(flight, Status::Blocked) == 0);
        // The hard brake was used, inside the planning share of what the body has.
        const fwhost::AgentOutcome& hard = flight.summary.agents[index_of(flight, 113)];
        CHECK(hard.peak_acceleration > 2.0);
        CHECK(hard.peak_acceleration <= 0.9 * 4.0 * (1 + 1e-9));
        CHECK(flight.summary.agents[index_of(flight, 107)].peak_acceleration <= 1.8 * (1 + 1e-9));
        // The box, step by step: body axes are the reference axes in this host.
        const std::size_t boxed_one = index_of(flight, 119);
        double worst = -flightweave::infinity;
        for (std::size_t f = 0; f + 1 < flight.recording.frames.size(); ++f) {
            const Vec3 a = (flight.recording.frames[f + 1].agents[boxed_one].velocity -
                            flight.recording.frames[f].agents[boxed_one].velocity) *
                           static_cast<double>(flight.scenario.physics_hz);
            worst = std::max({worst, std::abs(a.z) - 0.8, -a.x - 1.0, a.x - 2.0, std::abs(a.y) - 2.0});
        }
        CHECK(worst <= 1e-9);
    }
}

// Prints the figures docs/design.md quotes for these flights. Hidden: run with "[.figures]".
TEST_CASE("ability flights: figures for the design record", "[.figures]") {
    const char* names[] = {"school drone", "2 / 4", "2 / 1", "boxed", "latency 4, response 0.3",
                           "latency 4, response 1.0"};
    const Ability abilities[] = {school_ability(), hard_braking(), soft_braking(), boxed(),
                                 slow(0.3), slow(1.0)};
    for (std::size_t k = 0; k < 6; ++k) {
        const mini::World w = crossing(abilities[k]);
        const mini::Gap gap = w.smallest_gap();
        std::printf("crossing, %s: smallest swept gap %.3f m at %.2f s (%u, %u); peak "
                    "acceleration %.3f m/s^2; tracking error %.2e m\n",
                    names[k], gap.gap, gap.time, static_cast<unsigned>(gap.first),
                    static_cast<unsigned>(gap.second), w.peak_acceleration(0), w.tracking_error[0]);
    }
    for (const bool with_intruder : {false, true}) {
        fwhost::Scenario scenario = fwhost::with_crossing(school(), with_intruder);
        for (fwhost::AgentSpec& a : scenario.agents) {
            if (a.id == 113) a.ability = slow(0.3);
        }
        const Flight one = fly_mixed(scenario);
        const Flight five = fly_mixed(mixed_school(with_intruder));
        for (const Flight* f : {&one, &five}) {
            double planned = 0;
            for (const flightweave::AgentDebug& record : f->debug) {
                planned = record.tracking_error > planned ? record.tracking_error : planned;
            }
            std::printf("%s, %s: arrived %u, last %.2f s; gaps %.3f / obstacle %.3f / intruder "
                        "%.3f m; saturated %llu; lowest scale %.3f; planned-position error %.4f "
                        "m; 113 arrives %.2f s, peak %.3f m/s^2; 119 arrives %.2f s\n",
                        f == &one ? "113 slow" : "five different",
                        with_intruder ? "crossing" : "baseline", f->summary.arrived,
                        f->summary.arrival_time, f->summary.min_gap_agents.gap,
                        f->summary.min_gap_obstacle.gap, f->summary.min_gap_intruder.gap,
                        static_cast<unsigned long long>(f->summary.saturation_ticks),
                        lowest_scale(*f), planned,
                        f->summary.agents[index_of(*f, 113)].arrival_time,
                        f->summary.agents[index_of(*f, 113)].peak_acceleration,
                        f->summary.agents[index_of(*f, 119)].arrival_time);
        }
    }
}
