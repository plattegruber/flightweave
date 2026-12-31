// Module "approach": one agent in one corridor, in the harbour of approach_rig.h.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>

#include "approach_rig.h"

namespace {

using namespace approach_rig;
using Catch::Approx;

// A sphere of 10 m that flies at 3 m/s, with one socket on its x axis, and an agent on station.
Harbour calm(double spin = 0) {
    Harbour h;
    h.add_owner(10, {3, 0, 0}, {0, 0, spin});
    h.add_socket(1, {10, 0, 0}, {1, 0, 0});
    h.add_docker(1, 1);
    return h;
}

// In the corridor already, at `depth`, with a turn of select_dock() behind it that chose freely.
Harbour inside(double depth, double spin = 0) {
    Harbour h = calm(spin);
    h.look();
    REQUIRE(h.decide(0).taken);
    h.put_at_depth(0, depth, std::min(0.4, 0.5 * depth));
    ++h.tick;
    h.look();
    const Harbour::Choice c = h.decide(0);
    REQUIRE(c.taken);
    REQUIRE(c.decision.evaluation.tier == tier::clear);
    h.send(0, c.order);
    h.fly_tick(0, h.docks[0].keep_out);
    return h;
}

void check_near(Vec3 a, Vec3 b, double tolerance) {
    CHECK(length(a - b) <= tolerance);
}

}  // namespace

TEST_CASE("approach: it flies in, wherever the orders stop it gets out", "[approach]") {
    int entered = 0;
    int arrived = 0;
    int cuts = 0;
    for (std::uint64_t seed = 0; seed < 60; ++seed) {
        Trial trial;
        trial.seed = seed;
        trial.lost_share = seed % 3 == 0 ? 0.15 : 0.0;
        const Flight f = fly_trial(trial);
        CAPTURE(seed);
        CHECK(f.uncertified == 0);
        CHECK(f.least >= 0);
        CHECK(f.least_cut >= 0);
        CHECK(f.not_outside == 0);
        entered += f.entered;
        arrived += f.arrived && f.left;
        cuts += f.cuts;
    }
    CHECK(entered > 40);
    CHECK(arrived > 40);
    CHECK(cuts > 3000);
}

TEST_CASE("approach: more than was declared is found out", "[approach]") {
    int pushed = 0;
    int late = 0;
    for (std::uint64_t seed = 0; seed < 30; ++seed) {
        Trial trial;
        trial.seed = seed;
        trial.exaggerate = 1.5;
        pushed += fly_trial(trial).least_cut < 0;
        trial.exaggerate = 1;
        trial.undeclared_delay = 0.3;
        late += fly_trial(trial).least_cut < 0;
    }
    CHECK(pushed > 3);
    CHECK(late > 3);
}

TEST_CASE("approach: the order is the path that was certified, second for second", "[approach]") {
    // Something crosses in front of the socket, or comes to stand there, so that every kind of
    // candidate has its turn; now and then ticks are lost.
    std::array<int, candidate::count> chosen{};
    for (std::uint64_t seed = 0; seed < 160; ++seed) {
        Random random(seed + 500);
        Harbour h = random_harbour(random);
        const RigidState o = h.owner_now();
        const Vec3 axis = rotate(o.orientation, h.socket_inputs[0].axis);
        const double far = h.owner().proxy.radius + random.in(4, 14);
        const double when = random.in(2, 12);
        const double past = random.in(0.5, 3);
        const Vec3 across = cross(axis, random.direction()) * past +
                            cross(o.angular_velocity, axis * far);
        h.add_contact(200, ContactKind::Traffic, o.position + axis * far - across * when,
                      o.velocity + across, 1.0, 0.05);
        const double lost = seed % 4 == 0 ? 0.3 : 0.0;
        bool in = false;
        for (int n = 0; n < 500; ++n) {
            if (in && random.chance(lost)) {
                h.send_nothing(0);
                h.fly_tick(0, 1);
                continue;
            }
            h.look();
            const Harbour::Choice c = h.decide(0);
            if (!c.taken) {
                if (in) {
                    break;
                }
                h.send_nothing(0);
                h.put_at_depth(0, h.docks[0].staging_depth);
                h.memory[0].plan_tick = h.tick;
                h.memory[0].brake_tick = h.tick + 4;
                h.fly_tick(0, 1);
                h.put_at_depth(0, h.docks[0].staging_depth);
                continue;
            }
            in = true;
            ++chosen[c.decision.chosen.index];
            const Path& path = h.contingency[0];
            const double lead = h.agents[0].planning.latency_ticks * h.dt;
            CAPTURE(seed, n, static_cast<int>(c.decision.chosen.index));
            CHECK(c.order.kind == OrderKind::Approach);
            CHECK(c.order.retreat_time == h.dock_memory[0].retreat_time);
            double off = 0;
            double fast = 0;
            double hard = 0;
            for (double s = 0; s < path.rest_time - lead + 1; s += 0.0237) {
                const PathState truth = state_at(path, lead + s);
                const Reference r = reference(c.order, h.dt, s);
                off = std::max({off, length(r.position - truth.position),
                                length(r.velocity - truth.velocity)});
                fast = std::max(fast, length(r.velocity - h.owner().velocity));
                hard = std::max(hard, length(r.acceleration));
            }
            CHECK(off < 1e-9);
            CHECK(fast <= c.order.speed_cap + 1e-9);
            CHECK(hard <= c.order.acceleration_cap + 1e-9);
            // And the plan in Memory is that order: what is left of it one tick on, if nothing
            // interferes, is the rest of the path.
            Harbour next = h;
            next.send(0, c.order);
            const PathState ahead = state_at(path, h.dt);
            next.fly_tick(0, 1);
            next.agent_inputs[0].position = ahead.position;
            next.agent_inputs[0].velocity = ahead.velocity;
            next.look();
            double apart = 0;
            for (double s = 0; s < path.rest_time + 1; s += 0.0931) {
                apart = std::max(apart, length(state_at(next.contingency[0], s).position -
                                               state_at(path, h.dt + s).position));
            }
            // The schedule has one number per period. For a keep in whose period the retreat or the
            // brake ends it is the mean, off by A dt^2 / 3 at most (approach.h, slip), for each of
            // the periods in flight.
            const bool keep = c.decision.chosen.index == candidate::keep;
            const double mean = h.dt * h.dt / 3 * h.agents[0].planning.latency_ticks *
                                std::max(length(c.order.retreat_acceleration),
                                         c.order.fallback_brake);
            CHECK(apart < 1e-9 + (keep ? mean : 0.0));
            h.send(0, c.order);
            h.fly_tick(0, 1);
        }
    }
    CHECK(chosen[candidate::preferred] > 1000);
    CHECK(chosen[candidate::coast] > 0);
    CHECK(chosen[candidate::brake] > 0);
    CHECK(chosen[candidate::keep] > 0);
}

TEST_CASE("approach: after gap upon gap it knows what the old orders still do", "[approach]") {
    // A pilot flies the changes its orders ask for; what it is pushed to besides stays. An order
    // that brakes therefore ends beside its rest velocity, by as much as the body was off when it
    // began, and the next plan has to know that. Pushed until the orders stop, and not after.
    double velocity = 0;
    double position = 0;
    int compared = 0;
    for (std::uint64_t seed = 0; seed < 120; ++seed) {
        Random random(seed + 9000);
        Harbour h = random_harbour(random);
        const Vec3 way = random.direction();
        bool in = false;
        for (int n = 0; n < 400; ++n) {
            if (in && random.chance(0.55)) {
                h.send_nothing(0);
                h.fly_tick(0, 1);
                continue;
            }
            h.look();
            const Harbour::Choice c = h.decide(0);
            if (!c.taken) {
                break;
            }
            in = true;
            h.pilots[0].push = way * h.docks[0].uncertainty;
            h.send(0, c.order);
            if (random.chance(0.1)) {
                const Path& path = h.contingency[0];
                Harbour alone = h;
                alone.pilots[0].push = {};
                const int ticks = static_cast<int>(std::ceil(path.rest_time / h.dt)) + 1;
                for (int k = 0; k < ticks; ++k) {
                    alone.fly_tick(0, 1);
                    alone.send_nothing(0);
                }
                const PathState there = state_at(path, ticks * h.dt);
                const Agent& body = alone.agent_inputs[0];
                velocity = std::max(velocity, length(body.velocity - there.velocity));
                position = std::max(position, length(body.position - there.position));
                ++compared;
            }
            h.fly_tick(0, 1);
        }
    }
    CAPTURE(velocity, position);
    CHECK(compared > 500);
    CHECK(velocity < 1e-6);  // 0.08 m/s when the brake was taken from the body's velocity
    CHECK(position < 0.02);  // a period with several stages in it is flown as their mean
}

TEST_CASE("approach: nobody is let in who is not ready", "[approach]") {
    const auto refused = [](Harbour& h, Reason reason, DockStage stage) {
        h.look();
        const AgentMemory before = h.memory[0];
        const Harbour::Choice c = h.decide(0);
        CHECK_FALSE(c.taken);
        CHECK(h.docks[0].reason == reason);
        CHECK(h.dock_memory[0].stage == stage);
        CHECK(h.memory[0] == before);
        CHECK(h.agents[0].rest_velocity == before.rest_velocity);
        CHECK(h.decided[0] == 0);
        CHECK(c.decision.generated == 0);
    };
    Harbour h = calm(0.1);
    h.look();
    CHECK(h.decide(0).taken);
    CHECK(h.dock_memory[0].stage == DockStage::Inside);
    CHECK_FALSE(h.dock_memory[0].front);
    CHECK_FALSE(h.dock_memory[0].cleared);
    CHECK(h.dock_memory[0].turn_tick == h.tick);
    CHECK(h.dock_memory[0].approach_speed == 0.5);
    CHECK(h.decided[0] == 1);

    h = calm(0.1);
    h.dock_memory[0].front = false;
    refused(h, Reason::None, DockStage::Transit);

    h = calm(0.1);
    h.agent_inputs[0].position.z += 0.3;
    refused(h, Reason::None, DockStage::Transit);
    h = calm(0.1);
    h.agent_inputs[0].velocity.z += 0.15;
    refused(h, Reason::None, DockStage::Transit);

    h = calm(0.1);
    h.tilts.assign(1, rotation({0.02, 0, 0}));
    h.turn_with_owner(0);
    refused(h, Reason::Aligning, DockStage::Staged);
    h = calm(0.1);
    h.agent_inputs[0].angular_velocity.x += 0.02;
    refused(h, Reason::Aligning, DockStage::Staged);

    h = calm(0.1);
    h.dock_memory[0].cleared = false;
    refused(h, Reason::OwnerCrowded, DockStage::Staged);

    // A pilot that answers after two seconds is carried out of any funnel.
    h = calm(0.2);
    h.agent_inputs[0].ability.response_time = 2;
    refused(h, Reason::NoWayOut, DockStage::Staged);
    CHECK(h.dock_memory[0].approach_speed == 0);

    // Something comes that will be there before it is latched.
    h = calm();
    h.add_contact(200, ContactKind::Traffic, {16, -30, 0}, {3, 1.5, 0}, 1);
    refused(h, Reason::CorridorSwept, DockStage::Staged);
}

TEST_CASE("approach: one at a time in a corridor", "[approach]") {
    Harbour h;
    h.add_owner(10, {3, 0, 0}, {0, 0, 0.05});
    h.add_socket(1, {10, 0, 0}, {1, 0, 0}).corridor = 7;
    h.add_socket(2, {0, 10, 0}, {0, 1, 0}).corridor = 7;
    h.add_docker(1, 1);
    h.add_docker(2, 2);
    h.dock_memory[0].corridor = h.dock_memory[1].corridor = 7;
    h.look();
    CHECK(h.decide(0).taken);
    CHECK_FALSE(h.decide(1).taken);
    CHECK(h.docks[1].reason == Reason::CorridorTaken);
    CHECK(h.docks[1].blocker == BodyRef{Entity::Agent, 0});

    // Each its own: both go in, on the same tick.
    h.socket_inputs[0].corridor = h.socket_inputs[1].corridor = no_id;
    for (DockMemory& m : h.dock_memory) {
        m.corridor = no_id;
        m.stage = DockStage::Transit;
        m.front = m.cleared = true;
    }
    h.look();
    CHECK(h.decide(0).taken);
    CHECK(h.decide(1).taken);
}

TEST_CASE("approach: what is let in slower than the socket allows", "[approach]") {
    // Whatever speed entry_test() settles for, closer looks along the axis find it certified too,
    // or it is one that select_dock() has to deal with tick by tick. Here: how often.
    int in = 0;
    int slower = 0;
    int gaps = 0;
    int looks = 0;
    for (std::uint64_t seed = 0; seed < 150; ++seed) {
        Random random(seed + 9000);
        Harbour h = random_harbour(random);
        h.agent_inputs[0].ability.response_time = random.in(0, 0.6);
        h.look();
        DockView dock = h.docks[0];
        DockMemory& m = h.dock_memory[0];
        const double asked = h.socket_inputs[0].approach_speed;
        const bool passed = entry_test(h.world, dock, m);
        CHECK(m.approach_speed == dock.approach_speed);
        CHECK(passed == (dock.approach_speed > 0));
        if (!passed) {
            continue;
        }
        ++in;
        // All of it, or one of the steps of an eighth to the half, and of a sixteenth to a quarter.
        const double share = 16 * dock.approach_speed / asked;
        const std::array<double, 9> steps{16, 14, 12, 10, 8, 7, 6, 5, 4};
        CHECK(std::any_of(steps.begin(), steps.end(),
                          [&](double step) { return std::fabs(share - step) < 1e-9; }));
        slower += dock.approach_speed < asked;
        // On the axis, at rest: the way out from every centimetre.
        for (double depth = 0; depth < 5; depth += 0.05) {
            h.put_at_depth(0, depth);
            h.look();
            const DockView here = h.docks[0];
            RetreatQuery q;
            q.position = h.agents[0].position;
            q.velocity = h.agents[0].velocity;
            q.dt = h.dt;
            const Vec3 w = here.owner.angular_velocity;
            q.commit = cross(w, cross(w, q.position - here.owner.position));
            q.commit_time = h.dt * (1 + h.agents[0].planning.latency_ticks);
            q.coast_time = h.config.safety.order_grace_ticks * h.dt;
            q.response = h.agents[0].planning.response_delay;
            q.owner = here.owner;
            q.shape = here.shape;
            q.arm = rotate(here.orientation, h.agent_inputs[0].control_point);
            q.keep_out = here.keep_out;
            q.brake = h.agents[0].planning.contingency_brake;
            q.push = h.agents[0].planning.retreat_push;
            q.speed_cap = h.agents[0].planning.speed_cap;
            q.uncertainty = here.uncertainty;
            q.dwell = h.config.safety.traffic_dwell;
            ++looks;
            gaps += !plan_retreat(q).certified;
        }
    }
    CHECK(in > 75);
    CHECK(slower > 0);
    CHECK(looks > 7000);
    CHECK(gaps * 200 < looks);  // none at all, or next to none
}

TEST_CASE("approach: when does something come into the corridor", "[approach]") {
    Harbour h = calm();
    h.put_at_depth(0, 3.0);
    h.look();
    CHECK(corridor_forecast(h.world, h.docks[0], 0.5) == infinity);
    // Across the body's own place, 1.5 m/s: it is met when the gap of a contact is used up.
    h.add_contact(200, ContactKind::Traffic, {10 + 1.67 + 3, -30, 0}, {3, 1.5, 0}, 1);
    h.look();
    const double gap = required_gap(h.world, 0, BodyRef{Entity::Contact, 1});
    const double comes = corridor_forecast(h.world, h.docks[0], 0);
    // It stays latch_time, 10 s, and the body takes (30 - 4.3 - gap) / 1.5 s.
    CHECK((30 - 4.3 - gap) / 1.5 > 10);
    CHECK(comes == infinity);
    h.contact_inputs[1].position.y = -15;
    h.look();
    const double soon = corridor_forecast(h.world, h.docks[0], 0);
    CHECK(soon >= (15 - 4.3 - gap) / 1.5 - 1e-9);
    CHECK(soon <= (15 - 4.3 - gap) / 1.5 + 0.25);
    // Going in it takes longer, and then the first one is met as well.
    h.contact_inputs[1].position = {10 + 1.67, -30, 0};
    h.look();
    CHECK(corridor_forecast(h.world, h.docks[0], 0.3) < infinity);

    // Fast, small: here on one side of it, a quarter of a second later on the other.
    h.contact_inputs[1].position = {10 + 1.67 + 3, -100 * 1.125, 0};
    h.contact_inputs[1].velocity = {3, 100, 0};
    h.look();
    CHECK(corridor_forecast(h.world, h.docks[0], 0.5) < 1.6);

    // One of ours that nobody guides counts; one that is guided does not.
    h = calm();
    h.put_at_depth(0, 3.0);
    h.add_agent(2, {10 + 1.67 + 3, -15, 0}, {3, 1.5, 0}, {});
    h.agent_inputs[1].has_destination = false;
    h.look();
    CHECK(corridor_forecast(h.world, h.docks[0], 0) == infinity);
    h.agent_inputs[1].state = FlightState::Uncontrolled;
    h.look();
    CHECK(corridor_forecast(h.world, h.docks[0], 0) < infinity);
}

TEST_CASE("approach: it leaves before something comes", "[approach]") {
    Harbour h = inside(3.0);
    h.add_contact(200, ContactKind::Traffic, {17 + h.owner().position.x, -26, 0}, {3, 1.5, 0}, 1);
    double nearest = infinity;
    int swept = 0;
    bool left = false;
    for (int n = 0; n < 600 && !left; ++n) {
        h.look();
        const Harbour::Choice c = h.decide(0);
        REQUIRE(c.taken);
        swept += h.docks[0].swept;
        CHECK(h.docks[0].retreat_margin >= 0);
        CHECK(c.decision.evaluation.tier < tier::conflict);
        h.send(0, c.order);
        CHECK(h.fly_tick(0, h.docks[0].keep_out) >= 0);
        nearest = std::min(nearest, length(h.agent_inputs[0].position -
                                           h.contact_inputs[1].position) - 4.3);
        left = h.dock_memory[0].stage == DockStage::Leaving &&
               h.dock_memory[0].retreat_time == 0;
    }
    CHECK(swept > 0);
    CHECK(left);
    CHECK(nearest > 1);
}

TEST_CASE("approach: with the way out blocked it keeps to the corridor", "[approach]") {
    // The body stands on the axis, so near that there is no place outside S that is clear of it.
    // The corridor itself is free.
    for (const int variant : {0, 1, 2, 3}) {
        const bool inward = variant % 2 == 0;
        // Of an obstacle it is certain that it stays there; traffic is only predicted.
        const bool certain = variant < 2;
        CAPTURE(inward, certain);
        Harbour h = inside(1.0);
        const double out = 10 + 1.67 + 6.5;
        h.add_contact(200, certain ? ContactKind::Obstacle : ContactKind::Traffic,
                      h.owner().position + Vec3{out, 0, 0}, {3, 0, 0}, 1);
        h.dock_memory[0].stage = inward ? DockStage::Inside : DockStage::Leaving;
        double depth = 0;
        for (int n = 0; n < 200; ++n) {
            h.look();
            const Harbour::Choice c = h.decide(0);
            REQUIRE(c.taken);
            CHECK(h.docks[0].retreat_margin >= 0);
            if (n == 0) {
                // It says what it is worth, and which body it is.
                CHECK(c.decision.evaluation.tier >=
                      (certain ? tier::invariant_lost : tier::no_clean_stop));
                CHECK(c.decision.evaluation.limiter == BodyRef{Entity::Contact, 1});
                CHECK(c.decision.chosen.index ==
                      (inward ? candidate::preferred : candidate::coast));
            }
            h.send(0, c.order);
            CHECK(h.fly_tick(0, h.docks[0].keep_out) >= 0);
            depth = h.docks[0].shoe.depth;
        }
        if (inward) {
            CHECK(std::fabs(depth) < 0.03);  // it got there
        } else {
            CHECK(depth < 1.05);  // it stayed
        }
        // It was a little nearer than one should be when that body appeared, and came no nearer.
        CHECK(length(h.agent_inputs[0].position - h.contact_inputs[1].position) > 4.3 + 1.19);

        // The body goes away: now it can go where it wants to.
        h.contact_inputs[1].velocity = {3, 5, 0};
        bool left = false;
        for (int n = 0; n < 400 && !left; ++n) {
            h.dock_memory[0].stage = DockStage::Leaving;
            h.look();
            const Harbour::Choice c = h.decide(0);
            REQUIRE(c.taken);
            h.send(0, c.order);
            CHECK(h.fly_tick(0, h.docks[0].keep_out) >= 0);
            left = h.dock_memory[0].retreat_time == 0 &&
                   length(h.agent_inputs[0].position - h.owner().position) >
                           h.docks[0].keep_out;
        }
        CHECK(left);
    }

    // Traffic far enough out that there is room for it between S and that body: it leaves.
    Harbour h = inside(1.0);
    h.dock_memory[0].stage = DockStage::Leaving;
    h.add_contact(200, ContactKind::Traffic, h.owner().position + Vec3{20.7, 0, 0}, {3, 0, 0}, 1);
    double nearest = infinity;
    for (int n = 0; n < 200; ++n) {
        h.look();
        h.send(0, h.decide(0).order);
        h.fly_tick(0, h.docks[0].keep_out);
        nearest = std::min(nearest, length(h.agent_inputs[0].position -
                                           h.contact_inputs[1].position) - 4.3);
    }
    CHECK(length(h.agent_inputs[0].position - h.owner().position) > h.docks[0].keep_out);
    CHECK(nearest > 1);
}

TEST_CASE("approach: beside the axis it does not swing back at one who stands there",
          "[approach]") {
    // It fled out of the corridor and stands beside the axis. An idle drone stands on the other
    // side, and the owner carries the corridor slowly towards that one. Every plan reads "no clean
    // stop" or worse. What was compared was a drone that is on the axis already, and so it went
    // back there, and in the worst of these the two overlapped by 1.47 m.
    int flights = 0;
    double nearest = infinity;
    for (const double depth : {12.5, 13.5, 14.0}) {
        for (const double side : {1.5, 2.2, 3.0}) {
            for (const double pace : {0.05, 0.1}) {
                for (const double gap : {1.8, 2.2, 2.8}) {
                    for (const double ahead : {0.0, 2.0}) {
                        CAPTURE(depth, side, pace, gap, ahead);
                        Harbour h;
                        h.add_owner(5, {0, -pace, 0}, {});
                        h.add_socket(1, {5, 0, 0}, {1, 0, 0});
                        h.add_docker(1, 1, 2.5);
                        h.dock_memory[0].stage = DockStage::Inside;
                        h.dock_memory[0].approach_speed = 0.5;
                        h.memory[0].has_plan = false;
                        h.put_at_depth(0, depth, 0, {0, side, 0});
                        const double centres = 6.6 + gap;
                        const Vec3 off{ahead, -std::sqrt(centres * centres - ahead * ahead), 0};
                        h.add_agent(50, h.agent_inputs[0].position + off, {}, {});
                        h.agent_inputs[1].has_destination = false;
                        double least = infinity;
                        for (int n = 0; n < 60; ++n) {  // 3 s
                            h.look();
                            const Harbour::Choice c = h.decide(0);
                            REQUIRE(c.taken);
                            h.send(0, c.order);
                            h.fly_tick(0, h.docks[0].keep_out);
                            least = std::min(least, length(h.agent_inputs[0].position -
                                                           h.agent_inputs[1].position) - 6.6);
                        }
                        // Where it stands it would be carried 3 * pace nearer at most.
                        CHECK(least > 1);
                        nearest = std::min(nearest, least);
                        ++flights;
                    }
                }
            }
        }
    }
    CHECK(flights == 108);
    CHECK(nearest < 2.8);  // the corridor does come nearer
}

TEST_CASE("approach: the decision does not depend on where a body is in the arrays",
          "[approach]") {
    // The same bodies under other ids, so in another order.
    std::array<Vec3, 2> accelerations{};
    for (int k = 0; k < 2; ++k) {
        Harbour h = inside(4.0, 0.1);
        const Vec3 here = h.owner().position;
        const Vec3 a = here + Vec3{18, 25, 0};
        const Vec3 b = here + Vec3{5, 0, 40};
        h.add_contact(200, ContactKind::Traffic, k == 0 ? a : b, {3, -1, 0}, 1);
        h.add_contact(201, ContactKind::Traffic, k == 0 ? b : a, {3, -1, 0}, 1);
        h.look();
        const Harbour::Choice c = h.decide(0);
        REQUIRE(c.taken);
        accelerations[static_cast<std::size_t>(k)] = c.order.acceleration;
    }
    CHECK(accelerations[0] == accelerations[1]);
}

namespace {

// Four locked in a row of seats 10 m apart on the underside of a hull, all told to withdraw.
Harbour crew(double spin, double apart = 10) {
    Harbour h;
    h.add_owner(15, {3, 0, 0}, {0, 0, spin});
    for (int k = 0; k < 4; ++k) {
        const Vec3 at{(k % 2 == 0 ? 0.5 : -0.5) * apart, (k < 2 ? 0.5 : -0.5) * apart, -5.65};
        const Id id = static_cast<Id>(k + 1);
        h.add_socket(id, at, {0, 0, -1});
        const std::uint32_t agent = h.add_agent(id, {}, {}, {});
        Agent& a = h.agent_inputs[agent];
        a.has_destination = false;
        a.control_point = {0, 0, 1.67};
        a.docking = {id, DockingCommand::Withdraw};
        h.put_at_depth(agent, 0);
        a.state = FlightState::Excluded;
    }
    return h;
}

std::vector<Id> granted(Harbour& h) {
    h.look();
    std::vector<Guidance> orders(h.agents.size());
    const std::vector<AgentView> before = h.agents;
    grant_releases(h.world, h.scratch, orders);
    std::vector<Id> out;
    for (std::size_t k = 0; k < orders.size(); ++k) {
        CHECK(h.agents[k].guided == before[k].guided);
        CHECK(h.agents[k].body == before[k].body);
        CHECK(h.agents[k].position == before[k].position);
        CHECK(h.agents[k].planning.contingency_brake == before[k].planning.contingency_brake);
        if (orders[k].phase == Phase::ReadyToRelease) {
            out.push_back(h.agents[k].in->id);
        }
    }
    return out;
}

}  // namespace

TEST_CASE("approach: who may be let go", "[approach]") {
    using Ids = std::vector<Id>;
    for (const double spin : {0.0, 0.1}) {
        CAPTURE(spin);
        Harbour h = crew(spin);
        CHECK(granted(h) == Ids{1, 2, 3, 4});  // together: 3.4 m between their ways
        CHECK(granted(h) == Ids{1, 2, 3, 4});  // nothing is remembered

        // Their ways out keep 1.5 m and more from each other.
        for (double t = 0; t < 12; t += 0.05) {
            for (std::size_t i = 0; i < 4; ++i) {
                for (std::size_t j = i + 1; j < 4; ++j) {
                    REQUIRE(length(state_at(h.contingency[i], t).position -
                                   state_at(h.contingency[j], t).position) > 6.6 + 1.5);
                }
            }
        }

        h.agent_inputs[1].docking.command = DockingCommand::None;
        CHECK(granted(h) == Ids{1, 3, 4});
    }

    // One corridor: one, the first by priority, then id.
    Harbour h = crew(0.05);
    for (Socket& s : h.socket_inputs) {
        s.corridor = 5;
    }
    CHECK(granted(h) == Ids{1});
    h.agent_inputs[2].priority = 3;
    h.agent_inputs[3].priority = 3;
    CHECK(granted(h) == Ids{3});
    h.agent_inputs[2].priority = -3;
    CHECK(granted(h) == Ids{4});

    // Seats 7 m apart: too close for two at once.
    h = crew(0, 7);
    CHECK(granted(h).size() < 4);
    CHECK(granted(h).front() == 1);

    // Somebody under the first.
    h = crew(0);
    h.add_contact(200, ContactKind::Traffic, {5, 5, -20}, {3, 0, 0}, 1);
    CHECK(granted(h) == Ids{2, 3, 4});

    // The socket is on the wrong side of the hull, or the owner has not been seen for long.
    h = crew(0);
    h.socket_inputs[0].axis = {0, 0, 1};
    CHECK(granted(h) == Ids{2, 3, 4});
    h = crew(0);
    h.owner().age = h.config.routing.max_target_age + 1;
    CHECK(granted(h).empty());
}

TEST_CASE("approach: the first way out of one that was locked", "[approach]") {
    Harbour h = calm(0.15);
    h.put_at_depth(0, 0);
    h.dock_memory[0].stage = DockStage::Leaving;
    h.look();
    const Path way = first_way_out(h.world, h.docks[0]);
    CHECK(way.position == h.agents[0].position);
    const Vec3 ends = state_at(way, way.rest_time).position - h.owner().position -
                      h.owner().velocity * way.rest_time;
    CHECK(length(ends) > h.docks[0].keep_out);
    check_near(state_at(way, way.rest_time).velocity, h.owner().velocity, 1e-9);
}
