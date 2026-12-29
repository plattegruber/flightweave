// A target that is moved in flight without a new Group::revision: a destination or a slot
// given a new value, or a frame put somewhere else. The stall ladder must not hold the agent
// to the record it set against the old one.
#include <catch2/catch_test_macros.hpp>

#include <cstdint>

#include "flight_mini.h"

using namespace flightweave;

namespace {

struct Tally {
    std::uint32_t waiting = 0;
    std::uint32_t blocked = 0;
    std::uint32_t assist = 0;
};

// Flies `w` (already started) from second `from` to second `to`, counting agent 0's orders.
void fly(mini::World& w, double from, double to, Tally& tally) {
    const int first = static_cast<int>(from * mini::World::coordination_hz + 0.5);
    const int last = static_cast<int>(to * mini::World::coordination_hz + 0.5);
    for (int k = first; k < last; ++k) {
        w.run_until(static_cast<double>(k + 1) / mini::World::coordination_hz);
        const Guidance& order = w.orders.back()[0];
        tally.waiting += order.status == Status::Waiting;
        tally.blocked += order.status == Status::Blocked;
        tally.assist += order.host_assist;
    }
}

}  // namespace

TEST_CASE("retarget: a new destination is not a stall", "[progress][retarget]") {
    // An ungrouped agent has no revision to bump. It was 100 m from its destination, had got
    // to within centimetres, and is then sent 400 m away: for the 40 s it takes to get there
    // it had "made no progress" against its record of a few centimetres, and was Waiting
    // after 2 s and Blocked with host_assist after 15 s, in open space, flying at cruise.
    mini::World w;
    Agent a = mini::drone(1, {0, 0, 0}, {}, 1.0);
    a.has_destination = true;
    a.destination = {100, 0, 0};
    w.agents.push_back(a);
    w.start();
    Tally tally;
    fly(w, 0, 12, tally);
    w.agents[0].destination = {100, 400, 0};
    fly(w, 12, 70, tally);
    INFO("Waiting on " << tally.waiting << " ticks, Blocked on " << tally.blocked
                       << ", host_assist on " << tally.assist);
    CHECK(tally.waiting == 0);
    CHECK(tally.blocked == 0);
    CHECK(tally.assist == 0);
    CHECK(w.orders.back()[0].kind == OrderKind::Hold);
    CHECK(length(w.frames.back()[0].position - Vec3{100, 400, 0}) < 0.5);
}

TEST_CASE("retarget: a new destination given in mid flight is not a stall",
          "[progress][retarget]") {
    // At cruise, half way: sent back past where it started.
    mini::World w;
    Agent a = mini::drone(1, {0, 0, 0}, {}, 1.0);
    a.has_destination = true;
    a.destination = {300, 0, 0};
    w.agents.push_back(a);
    w.start();
    Tally tally;
    fly(w, 0, 15, tally);
    w.agents[0].destination = {-200, 0, 0};
    fly(w, 15, 80, tally);
    INFO("Waiting on " << tally.waiting << " ticks, Blocked on " << tally.blocked);
    CHECK(tally.waiting == 0);
    CHECK(tally.blocked == 0);
    CHECK(w.orders.back()[0].kind == OrderKind::Hold);
}

TEST_CASE("retarget: a slot given a new value is not a stall", "[progress][retarget]") {
    // Snapshot.h: "a target that merely moves does not need a bump" of Group::revision. A
    // member on station whose slot is put 300 m away was Blocked for the second half of the
    // flight there.
    mini::World w;
    Group g;
    g.id = 1;
    g.mode = GroupMode::Formation;
    g.frame.position = {150, 0, 0};
    w.groups.push_back(g);
    for (int i = 0; i < 2; ++i) {
        const double y = -10.0 + 20.0 * i;
        Agent a = mini::drone(static_cast<Id>(10 + i), {0, y, 0}, {}, 1.0);
        a.has_destination = false;
        a.group = 1;
        a.has_slot = true;
        a.slot = {0, y, 0};
        w.agents.push_back(a);
    }
    w.start();
    Tally tally;
    fly(w, 0, 20, tally);
    w.agents[0].slot = {0, -10, 300};
    fly(w, 20, 70, tally);
    INFO("Waiting on " << tally.waiting << " ticks, Blocked on " << tally.blocked
                       << ", host_assist on " << tally.assist);
    CHECK(tally.waiting == 0);
    CHECK(tally.blocked == 0);
    CHECK(tally.assist == 0);
    CHECK(w.workspace().group_reports()[0].ready);
}

TEST_CASE("retarget: a frame put somewhere else is not a stall", "[progress][retarget]") {
    // The same through the group: its frame jumps 250 m with the same revision.
    mini::World w;
    Group g;
    g.id = 1;
    g.mode = GroupMode::Formation;
    g.frame.position = {100, 0, 0};
    w.groups.push_back(g);
    for (int i = 0; i < 2; ++i) {
        const double y = -10.0 + 20.0 * i;
        Agent a = mini::drone(static_cast<Id>(10 + i), {0, y, 0}, {}, 1.0);
        a.has_destination = false;
        a.group = 1;
        a.has_slot = true;
        a.slot = {0, y, 0};
        w.agents.push_back(a);
    }
    w.start();
    Tally tally;
    fly(w, 0, 16, tally);
    w.groups[0].frame.position = {100, 250, 0};
    fly(w, 16, 60, tally);
    INFO("Waiting on " << tally.waiting << " ticks, Blocked on " << tally.blocked);
    CHECK(tally.waiting == 0);
    CHECK(tally.blocked == 0);
    CHECK(w.workspace().group_reports()[0].ready);
}

TEST_CASE("retarget: an agent that is really stuck is still called so", "[progress][retarget]") {
    // The record is only forgotten when the target jumps. An agent shut in by a wall of
    // obstacles in front of a destination that does not move goes up the ladder as before.
    mini::World w;
    Id id = 100;
    for (int i = -3; i <= 3; ++i) {
        for (int j = -3; j <= 3; ++j) {
            Contact c;
            c.id = id++;
            c.position = {0, 10.0 * i, 10.0 * j};
            c.proxy.radius = 6;
            w.contacts.push_back(c);
        }
    }
    Agent a = mini::drone(1, {-80, 0, 0}, {}, 1.0);
    a.has_destination = true;
    a.destination = {80, 0, 0};
    w.agents.push_back(a);
    w.start();
    Tally tally;
    fly(w, 0, 60, tally);
    INFO("Waiting on " << tally.waiting << " ticks, Blocked on " << tally.blocked);
    CHECK(tally.waiting > 0);
    CHECK(tally.blocked > 0);
    CHECK(tally.assist > 0);
}
