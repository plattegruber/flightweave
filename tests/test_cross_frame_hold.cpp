// Two agents that both keep station, in groups whose rest velocities differ.
//
// The defect: a holding agent skipped the intent check (N) against every guided agent,
// whatever that agent's rest velocity. That exemption exists so that late arrivals of the
// SAME frame go round a parked agent; across frames nobody goes round, both are "holding",
// and when the clean-stop check (F) failed the Hold candidate was ranked "no clean stop",
// which is reported Valid. An agent parked on a fixed berth and one on station on a moving
// frame then flew through each other, both Hold / Valid, with Guidance::closest_gap negative.
// The exemption now covers the agents that do go round: those of the holding agent's own
// frame, and any agent that is not on station itself.
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "flightweave/flightweave.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/pilot.h"

using namespace flightweave;

namespace {

struct Seen {
    double min_gap = infinity;          // m, swept on the realised 60 Hz trajectories
    double worst_valid_gap = infinity;  // m, smallest closest_gap on a Status::Valid order
    int conflicts = 0;                  // orders with Status::UnavoidableConflict
};

// Agent 1 is parked on its berth (School 7, fixed frame at the origin). Agent 2 is on station
// in group 9, whose frame moves at `speed` along +X and carries it `miss` metres past the
// berth.
Seen fly(GroupMode mode, double speed, double miss) {
    const double h = 1.0 / 60;
    const double dt = 0.05;
    Limits limits{2, 2, 0, 0};
    std::vector<std::byte> storage(workspace_bytes(limits));
    Workspace ws;
    REQUIRE(ws.bind(storage, limits));
    auto prev = std::make_unique<Memory>();
    auto next = std::make_unique<Memory>();
    Ability ability;
    ability.max_speed = 14;
    ability.max_acceleration = 2;
    ability.max_braking = 2;
    fwhost::BodyState body[2];
    body[1].position = {-90, miss, 0};
    body[1].velocity = {speed, 0, 0};
    fwhost::ReferencePilot pilot[2];
    Guidance order[2];
    std::uint64_t issued = 0;
    Seen seen;
    for (std::uint64_t tick = 0; tick < 60 * 60; ++tick) {
        const double time = static_cast<double>(tick) * h;
        if (tick % 3 == 0) {
            Group groups[2];
            groups[0].id = 7;
            groups[0].mode = GroupMode::School;
            groups[1].id = 9;
            groups[1].mode = mode;
            groups[1].frame.position = {-90 + speed * time, 0, 0};
            groups[1].frame.velocity = {speed, 0, 0};
            Agent agents[2];
            for (int i = 0; i < 2; ++i) {
                agents[i].id = static_cast<Id>(i + 1);
                agents[i].group = i == 0 ? 7 : 9;
                agents[i].position = body[i].position;
                agents[i].velocity = body[i].velocity;
                agents[i].proxy.radius = 1;
                agents[i].ability = ability;
                agents[i].has_slot = true;
                agents[i].slot = i == 0 ? Vec3{0, 0, 0} : Vec3{0, miss, 0};
            }
            Snapshot snap;
            snap.clock.tick = tick / 3;
            snap.clock.dt = dt;
            snap.clock.seed = 1;
            snap.agents = agents;
            snap.groups = groups;
            Guidance out[2];
            REQUIRE(step(snap, Config{}, *prev, *next, ws, out).committed);
            std::swap(prev, next);
            for (int i = 0; i < 2; ++i) {
                order[i] = out[i];
                seen.conflicts += out[i].status == Status::UnavoidableConflict ? 1 : 0;
                if (out[i].status == Status::Valid && out[i].closest_gap < seen.worst_valid_gap) {
                    seen.worst_valid_gap = out[i].closest_gap;
                }
            }
            issued = tick;
        }
        const Vec3 r0 = body[0].position - body[1].position;
        const Vec3 v0 = body[0].velocity - body[1].velocity;
        for (int i = 0; i < 2; ++i) {
            fwhost::PilotInput in;
            in.order = &order[i];
            in.coordination_dt = dt;
            in.seconds = static_cast<double>(tick - issued) * h;
            in.dt = h;
            in.ability = ability;
            pilot[i].advance(in, body[i]);
        }
        const double gap = fwhost::swept_min_distance(r0, v0, body[0].position - body[1].position,
                                                      body[0].velocity - body[1].velocity, h)
                                   .distance -
                           2.0;
        if (gap < seen.min_gap) {
            seen.min_gap = gap;
        }
    }
    return seen;
}

void check(GroupMode mode, double speed, double miss) {
    const Seen seen = fly(mode, speed, miss);
    INFO("frame speed " << speed << " m/s, miss " << miss << " m: smallest swept gap "
                        << seen.min_gap << " m, UnavoidableConflict orders " << seen.conflicts
                        << ", smallest closest_gap on a Valid order " << seen.worst_valid_gap);
    // One of them gives way,
    CHECK(seen.min_gap >= 1.0);
    // early enough that nobody calls it unavoidable (giveway.h), and no order that says
    // Valid predicts a penetration.
    CHECK(seen.conflicts == 0);
    CHECK(seen.worst_valid_gap >= 0.0);
}

}  // namespace

TEST_CASE("cross-frame hold: a parked agent and one on station on a moving frame do not fly "
          "through each other",
          "[select][hold][flight]") {
    SECTION("formation at 3 m/s, passing 0.5 m off the berth") {
        check(GroupMode::Formation, 3.0, 0.5);
    }
    SECTION("formation at 3 m/s, straight through the berth") {
        check(GroupMode::Formation, 3.0, 0.0);
    }
    SECTION("formation at 3 m/s, passing 2 m off the berth") {
        check(GroupMode::Formation, 3.0, 2.0);
    }
    SECTION("formation at 6 m/s") { check(GroupMode::Formation, 6.0, 0.5); }
    SECTION("escort at 3 m/s") { check(GroupMode::Escort, 3.0, 0.5); }
    SECTION("school on a moving frame at 3 m/s") { check(GroupMode::School, 3.0, 0.5); }
}
