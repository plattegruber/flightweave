// The boundary with the library behind it, still without Unreal: bodies kept in Unreal's units
// (cm, FVector, single-precision FQuat as Chaos stores it) are read in bulk into ONE snapshot
// for all groups, flightweave::step runs once per coordination tick, and every body follows
// its order through pilot_order() with a bounded acceleration. This is the loop the subsystem
// sketch runs, minus the engine.
//
// What it proves about rebasing: the same world flown with the reference frame at the world
// origin, and flown with a frame that is far away, moves, and is rebased in mid-flight (frame
// and Memory together), ends up in the same places in the Unreal world.
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "FlightweavePilot.h"
#include "FlightweaveUnits.h"
#include "fake_unreal.h"
#include "flightweave/flightweave.h"

namespace fw = flightweave;
namespace fwu = flightweave_unreal;
using fake::FQuat4f;
using fake::FVector;

namespace {

const double period = 0.05;  // s, coordination
const int substeps = 3;      // physics steps per coordination tick

struct Body {
    fw::Id id = fw::no_id;
    fw::Id group = fw::no_id;
    FVector slot;      // cm, in the group frame's axes
    FVector location;  // cm, world
    FVector velocity;  // cm/s, world
    FQuat4f rotation;  // as Chaos stores it
    FVector spin;      // rad/s, world
    fw::Guidance order{};
    bool has_order = false;
    double seconds = 0;  // since the order arrived
};

struct Target {
    fw::Id group = fw::no_id;
    FVector location;  // cm, world, at rest in the world
};

struct World {
    std::vector<Body> bodies;
    std::vector<Target> targets;
    fwu::WorldFrame frame{};
    fw::Config config{};
    std::vector<fw::Memory> memory = std::vector<fw::Memory>(2);  // off the stack
    std::size_t current = 0;
    std::vector<std::byte> storage;
    fw::Workspace workspace;
    std::vector<fw::Agent> agents;
    std::vector<fw::Group> groups;
    std::vector<fw::Guidance> orders;
    fw::Tick tick = 0;
    fw::Result last{};

    fw::Memory& previous() { return memory[current]; }

    // Two schools of three, 15 m between berths, whose straight lines to them cross.
    static World crossing() {
        World world;
        const double quarter = 0.70710678118654752440;
        for (int k = 0; k < 6; ++k) {
            Body body;
            const bool first = k < 3;
            const int place = k % 3;
            body.id = static_cast<fw::Id>(10 + k);
            body.group = first ? 1 : 2;
            body.slot = first ? FVector(0, 1500.0 * (place - 1), 0) : FVector(1500.0 * (place - 1), 0, 0);
            body.location = first ? FVector(-6000, 1500.0 * (place - 1), 100.0 * place)
                                  : FVector(1500.0 * (place - 1), -6000, -100.0 * place);
            body.velocity = FVector(0, 0, 0);
            // Not the identity, so that an orientation crosses the boundary too.
            body.rotation = first ? FQuat4f(0, 0, 0, 1) : FQuat4f(0, 0, quarter, quarter);
            body.spin = FVector(0, 0, 0);
            world.bodies.push_back(body);
        }
        world.targets = {{1, FVector(6000, 0, 0)}, {2, FVector(0, 6000, 0)}};

        fw::Limits limits;
        limits.agents = 6;
        limits.groups = 2;
        world.storage.assign(fw::workspace_bytes(limits), std::byte{0});
        REQUIRE(world.workspace.bind(world.storage, limits));
        world.orders.assign(6, fw::Guidance{});
        return world;
    }

    // Every body of every group and every group target into one snapshot; one step.
    fw::Result coordinate() {
        ++tick;
        agents.clear();
        for (const Body& body : bodies) {
            fw::Agent agent;
            agent.id = body.id;
            agent.group = body.group;
            fwu::set_pose(agent, frame, body.location, body.velocity, body.rotation, body.spin);
            agent.proxy.radius = fwu::metres(100.0);
            agent.ability.max_speed = fwu::metres(800.0);
            agent.ability.max_acceleration = fwu::metres(200.0);
            agent.ability.max_braking = fwu::metres(200.0);
            agent.ability.response_time = 0.1;
            agent.has_slot = true;
            agent.slot = fwu::metres(body.slot);
            agents.push_back(agent);
        }
        groups.clear();
        for (const Target& target : targets) {
            fw::Group group;
            group.id = target.group;
            group.mode = fw::GroupMode::School;
            group.frame.position = fwu::position(frame, target.location);
            group.frame.velocity = fwu::velocity(frame, FVector(0, 0, 0));
            groups.push_back(group);
        }

        fw::Snapshot snapshot;
        snapshot.clock.tick = tick;
        snapshot.clock.dt = period;
        snapshot.clock.seed = 5;
        snapshot.clock.frame_revision = frame.revision;
        snapshot.agents = agents;
        snapshot.groups = groups;

        const std::size_t next = 1 - current;
        last = fw::step(snapshot, config, memory[current], memory[next], workspace, orders);
        if (last.committed) {
            current = next;
            for (Body& body : bodies) {
                for (std::uint32_t k = 0; k < last.guidance_count; ++k) {
                    if (orders[k].id == body.id) {
                        body.order = orders[k];
                        body.has_order = true;
                        body.seconds = 0;
                    }
                }
            }
        }
        return last;
    }

    // One coordination period of flight. Each body steers to the velocity pilot_order() and
    // tracking_velocity() give it, changing its own velocity by no more than its limit allows.
    void fly() {
        const double h = period / substeps;
        for (int step = 0; step < substeps; ++step) {
            for (Body& body : bodies) {
                if (body.has_order) {
                    const fwu::PilotOrder<FVector> now =
                        fwu::pilot_order<FVector>(frame, body.order, period, body.seconds);
                    if (now.mode == fwu::PilotMode::Velocity ||
                        now.mode == fwu::PilotMode::Station) {
                        const fake::FQuat rotation(body.rotation.X, body.rotation.Y,
                                                   body.rotation.Z, body.rotation.W);
                        const FVector point =
                            body.location + rotation.RotateVector(now.control_point);
                        fw::Vec3 change =
                            fwu::plain(fwu::tracking_velocity(now, point)) - fwu::plain(body.velocity);
                        const double limit = now.max_acceleration * h;
                        const double size = fw::length(change);
                        if (size > limit) change = change * (limit / size);
                        body.velocity = body.velocity + fwu::plain<FVector>(change);
                    }
                }
                body.location = body.location + body.velocity * h;
                body.seconds += h;
            }
            frame = fwu::advance(frame, h);
        }
    }
};

}  // namespace

// The largest distance, cm, between the same body in two worlds.
double apart(const World& a, const World& b) {
    double worst = 0;
    for (std::size_t k = 0; k < a.bodies.size(); ++k) {
        const double d =
            fw::length(fwu::plain(a.bodies[k].location) - fwu::plain(b.bodies[k].location));
        if (d > worst) worst = d;
    }
    return worst;
}

TEST_CASE("All groups go into one snapshot and one step, and every body gets its order") {
    World world = World::crossing();
    const fw::Result result = world.coordinate();
    REQUIRE(result.committed);
    CHECK(result.guidance_count == 6);
    CHECK(result.group_count == 2);
    CHECK(result.guided == 6);
    for (const Body& body : world.bodies) {
        REQUIRE(body.has_order);
        CHECK(body.order.id == body.id);
        CHECK(body.order.group == body.group);
        CHECK(body.order.kind != fw::OrderKind::None);
    }
    // The orientation that went in is the one Unreal holds, reordered: w, x, y, z.
    CHECK(std::abs(world.agents[3].orientation.w - world.agents[3].orientation.z) <= 1e-7);
    CHECK(world.agents[3].orientation.x == 0);
    CHECK(fw::is_unit(world.agents[3].orientation, 1e-12));
}

TEST_CASE("Flown through the boundary, both schools reach their berths and keep apart") {
    World world = World::crossing();
    double closest = fw::infinity;
    for (int tick = 0; tick < 1200; ++tick) {
        REQUIRE(world.coordinate().committed);
        world.fly();
        for (std::size_t a = 0; a < world.bodies.size(); ++a) {
            for (std::size_t b = a + 1; b < world.bodies.size(); ++b) {
                const double d = fw::length(fwu::plain(world.bodies[a].location) -
                                            fwu::plain(world.bodies[b].location));
                if (d < closest) closest = d;
            }
        }
    }
    // Two spheres of 1 m radius never touch. (Sampled at coordination ticks only; the
    // swept, continuous check is the reference host's, not this test's.)
    CHECK(closest > 200.0);
    for (const Body& body : world.bodies) {
        const Target& target = world.targets[body.group == 1 ? 0 : 1];
        const FVector berth = target.location + body.slot;
        INFO("agent " << body.id << " kind " << static_cast<int>(body.order.kind));
        CHECK(fw::length(fwu::plain(body.location) - fwu::plain(berth)) < 60.0);  // cm
        CHECK(fw::length(fwu::plain(body.velocity)) < 15.0);                      // cm/s
        CHECK(body.order.kind == fw::OrderKind::Hold);
    }
}

TEST_CASE("A new frame without rebasing the memory is refused; with it, flight goes on") {
    World world = World::crossing();
    for (int tick = 0; tick < 20; ++tick) {
        REQUIRE(world.coordinate().committed);
        world.fly();
    }
    const fw::FrameShift shift = fwu::rebased(world.frame, {120, -40, 7}, {1.5, 0, -0.5});
    // The frame moved, the memory did not: nothing is mixed silently.
    const fw::Result refused = world.coordinate();
    CHECK(!refused.committed);
    CHECK(refused.problem == fw::Problem::FrameMismatch);
    // Both halves together.
    fw::rebase(world.previous(), shift);
    CHECK(world.coordinate().committed);
}

TEST_CASE("A far, moving and rebased frame flies the same Unreal world") {
    World still = World::crossing();
    World moved = World::crossing();
    // 2 km from the world origin and drifting at 3 m/s from the first tick.
    moved.frame = {{2000, -1500, 300}, {3, -1, 0.5}, 0};

    double worst = 0;
    for (int tick = 0; tick < 400; ++tick) {
        if (tick == 100) {
            // In mid-flight, right before a coordination tick: a new origin near the action
            // and a new frame velocity, the frame and the memory together.
            const fw::FrameShift shift = fwu::rebased(moved.frame, {10, 20, -5}, {-2, 0.5, 0});
            fw::rebase(moved.previous(), shift);
        }
        REQUIRE(still.coordinate().committed);
        REQUIRE(moved.coordinate().committed);
        still.fly();
        moved.fly();
        const double d = apart(still, moved);
        if (d > worst) worst = d;
    }
    INFO("largest difference between the two worlds: " << worst << " cm");
    CHECK(worst < 1.0);  // cm
    CHECK(moved.frame.revision == 1);
}
