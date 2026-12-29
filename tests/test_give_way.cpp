// An agent on station in the way of a body that will not go round it.
//
// The defect: selection looks a few seconds ahead for an agent that stands still in its
// frame (the time it takes to stop), and every intent of an agent near its station ends on
// that station. A member on station with an obstacle on its frame's track, or a drone on a
// fixed berth with a vessel coming straight at it, kept its Hold until about 4.4 s before
// contact whatever the size of the body and whatever its own acceleration: it then reported
// as unavoidable a conflict that had been in every snapshot for half a minute, and was hit
// when the body was large (30 m: -4.9 m) or the agent weak. The station is now given up
// early (giveway.h).
#include <catch2/catch_test_macros.hpp>

#include "station_rig.h"

using namespace station_rig;

namespace {

// A member on station (0.3 m off the track line) in a Formation whose frame flies +X at
// `speed`, and an obstacle of `radius` standing 400 m ahead on the line.
Rig member_and_obstacle(double speed, double radius, fw::ContactKind kind) {
    Rig s;
    fw::Group g;
    g.id = 1;
    g.mode = fw::GroupMode::Formation;
    g.frame.velocity = {speed, 0, 0};
    s.groups.push_back(g);
    fw::Agent a = drone(11, {0, 0.3, 0});
    a.velocity = {speed, 0, 0};
    a.group = 1;
    a.has_slot = true;
    a.slot = {0, 0.3, 0};
    s.agents.push_back(a);
    fw::Contact c;
    c.id = 100;
    c.kind = kind;
    c.position = {400, 0, 0};
    c.proxy.radius = radius;
    s.contacts.push_back(c);
    return s;
}

// A drone on a fixed berth at the origin and a body that starts `range` metres away and
// keeps `speed` straight through the berth.
Rig berth_and_mover(double acceleration, double range, double speed, double radius,
                    fw::ContactKind kind) {
    Rig s;
    fw::Agent a = drone(1, {0, 0, 0}, acceleration);
    a.has_destination = true;
    a.destination = {0, 0, 0};
    s.agents.push_back(a);
    fw::Contact c;
    c.id = 9;
    c.kind = kind;
    c.position = {-range, 0, 0};
    c.velocity = {speed, 0, 0};
    c.proxy.radius = radius;
    s.contacts.push_back(c);
    return s;
}

void report(const Rig& s) {
    UNSCOPED_INFO("smallest swept gap to the contact "
                  << s.min_contact_gap << " m at t=" << s.min_contact_gap_time
                  << " s; first order other than Hold at t=" << s.first_moved[0]
                  << " s; UnavoidableConflict on " << s.conflicts[0] << " ticks (first at t="
                  << s.first_conflict[0] << " s), host_assist on " << s.assists[0]
                  << ", Blocked on " << s.blocked[0]
                  << "; smallest closest_gap on a Valid order " << s.worst_valid_gap << " m");
}

// It keeps the gap its plans are made for (1 m and one tracking tolerance from a contact),
// never calls the conflict unavoidable, never asks the host for help, and no order that
// says Valid predicts a penetration.
void check_clean(const Rig& s) {
    report(s);
    CHECK(s.min_contact_gap >= 1.25);
    CHECK(s.conflicts[0] == 0);
    CHECK(s.assists[0] == 0);
    CHECK(s.blocked[0] == 0);
    CHECK(s.worst_valid_gap >= 0.0);
}

}  // namespace

TEST_CASE("give way: a member on station leaves it in time for an obstacle on its frame's "
          "track",
          "[giveway][flight]") {
    struct Row {
        double speed;
        double radius;
    };
    const Row rows[] = {{10, 15}, {10, 20}, {10, 30}, {10, 40}, {13, 30}, {5, 10}};
    // With the host's reference pilot, and with the pilot of examples/01_minimal.cpp (which
    // is the one that flew through the 30 m obstacle: -4.94 m).
    for (const bool minimal : {false, true}) {
        for (const Row& row : rows) {
            for (const fw::ContactKind kind :
                 {fw::ContactKind::Obstacle, fw::ContactKind::Traffic}) {
                Rig s = member_and_obstacle(row.speed, row.radius, kind);
                s.minimal_pilot = minimal;
                s.run(400.0 / row.speed + 40.0);
                INFO("frame speed "
                     << row.speed << " m/s, radius " << row.radius << " m, "
                     << (kind == fw::ContactKind::Obstacle ? "obstacle" : "traffic")
                     << (minimal ? ", minimal pilot" : ", reference pilot"));
                check_clean(s);
                // And it is back on its station, holding.
                CHECK(s.orders[0].kind == fw::OrderKind::Hold);
                CHECK(s.orders[0].status == fw::Status::Valid);
            }
        }
    }
}

TEST_CASE("give way: a drone on a fixed berth gets out of the way of a vessel on a constant "
          "track",
          "[giveway][flight]") {
    SECTION("40 m at 13 m/s") {
        Rig s = berth_and_mover(2.0, 400, 13, 40, fw::ContactKind::Traffic);
        s.run(70);
        check_clean(s);
        CHECK(s.orders[0].kind == fw::OrderKind::Hold);
    }
    SECTION("30 m at 10 m/s") {
        Rig s = berth_and_mover(2.0, 400, 10, 30, fw::ContactKind::Traffic);
        s.run(80);
        check_clean(s);
        CHECK(s.orders[0].kind == fw::OrderKind::Hold);
    }
}

TEST_CASE("give way: a weaker agent starts earlier, and neither calls it unavoidable",
          "[giveway][flight]") {
    // A body of radius 1 m, in every snapshot from t = 0, 90 m away at 3 m/s: 28 s of warning.
    for (const fw::ContactKind kind : {fw::ContactKind::Obstacle, fw::ContactKind::Traffic}) {
        Rig strong = berth_and_mover(2.0, 90, 3, 1, kind);
        strong.run(60);
        Rig weak = berth_and_mover(0.2, 90, 3, 1, kind);
        weak.run(90);
        INFO((kind == fw::ContactKind::Obstacle ? "obstacle" : "traffic"));
        check_clean(strong);
        check_clean(weak);
        CHECK(weak.first_moved[0] > 0);
        CHECK(weak.first_moved[0] < strong.first_moved[0]);
        CHECK(strong.orders[0].kind == fw::OrderKind::Hold);
        CHECK(weak.orders[0].kind == fw::OrderKind::Hold);
    }
}

TEST_CASE("give way: giving way is reported as waiting for the body, and the stand-off is "
          "not a station",
          "[giveway][flight]") {
    Rig s = berth_and_mover(2.0, 90, 3, 1, fw::ContactKind::Traffic);
    int waiting = 0;
    int holds_while_waiting = 0;
    bool named = true;
    for (int k = 0; k < 60 * 20; ++k) {
        s.step();
        const fw::Guidance& o = s.orders[0];
        if (o.status == fw::Status::Waiting) {
            ++waiting;
            holds_while_waiting += o.kind == fw::OrderKind::Hold ? 1 : 0;
            named = named && o.reason == fw::Reason::AvoidTraffic && o.phase == fw::Phase::Yield;
        }
    }
    CHECK(waiting > 0);
    CHECK(holds_while_waiting == 0);
    CHECK(named);
    CHECK(s.orders[0].kind == fw::OrderKind::Hold);
    CHECK(s.orders[0].status == fw::Status::Valid);
}

TEST_CASE("give way: a body that passes clear of the station moves nobody",
          "[giveway][flight]") {
    // 8 m off the berth: more than radius + radius + required gap + comfort.
    Rig s = berth_and_mover(2.0, 90, 3, 1, fw::ContactKind::Traffic);
    s.contacts[0].position.y = 8;
    s.run(60);
    CHECK(s.first_moved[0] < 0);
    CHECK(s.conflicts[0] == 0);
}

TEST_CASE("give way: an uncontrolled agent through a berth, and a parked one on a formation's "
          "track",
          "[giveway][flight]") {
    SECTION("a drone on its berth, an uncontrolled agent coming at 3 m/s") {
        for (const double acceleration : {2.0, 0.2}) {
            Rig s;
            fw::Agent a = drone(1, {0, 0, 0}, acceleration);
            a.has_destination = true;
            a.destination = {0, 0, 0};
            fw::Agent b = drone(2, {-90, 0, 0});
            b.velocity = {3, 0, 0};
            b.state = fw::FlightState::Uncontrolled;
            s.agents = {a, b};
            s.run(90);
            INFO("acceleration " << acceleration << " m/s^2: smallest swept gap "
                                 << s.min_agent_gap << " m, UnavoidableConflict on "
                                 << s.conflicts[0] << " ticks, first order other than Hold at t="
                                 << s.first_moved[0] << " s");
            CHECK(s.min_agent_gap >= 1.25);
            CHECK(s.conflicts[0] == 0);
            CHECK(s.assists[0] == 0);
            CHECK(s.orders[0].kind == fw::OrderKind::Hold);
        }
    }
    SECTION("a member on station at 5 m/s, an uncontrolled agent parked on its track") {
        Rig s;
        fw::Group g;
        g.id = 1;
        g.mode = fw::GroupMode::Formation;
        g.frame.velocity = {5, 0, 0};
        s.groups.push_back(g);
        fw::Agent a = drone(1, {0, 0, 0});
        a.velocity = {5, 0, 0};
        a.group = 1;
        a.has_slot = true;
        fw::Agent b = drone(2, {200, 0.2, 0});
        b.state = fw::FlightState::Uncontrolled;
        s.agents = {a, b};
        s.run(90);
        INFO("smallest swept gap " << s.min_agent_gap << " m, UnavoidableConflict on "
                                   << s.conflicts[0] << " ticks");
        CHECK(s.min_agent_gap >= 1.25);
        CHECK(s.conflicts[0] == 0);
        CHECK(s.assists[0] == 0);
        CHECK(s.orders[0].kind == fw::OrderKind::Hold);
    }
}

TEST_CASE("give way: a neighbour that is pushed about on its berth moves nobody",
          "[giveway][flight]") {
    // Two berths in one frame, 6 m apart. The agent on the second is knocked toward the
    // first at 0.4 m/s, more than static_speed_tolerance, and its Hold brings it back. It
    // keeps station in the SAME frame: it is no body on a track through the first berth, and
    // whatever it does is the business of the invariant and of selection. (The heavy-body
    // diagnostic flight of examples/jetselect showed agents leaving their berths for
    // neighbours that were only settling: 97 agent-ticks of Waiting / AvoidAgent, and the
    // last arrival 3.7 s later.)
    for (const bool moving_frame : {false, true}) {
        for (const double push : {0.1, 0.2, 0.4}) {
            Rig s;
            fw::Agent a = drone(1, {0, 0, 0});
            fw::Agent b = drone(2, {6, 0, 0});
            if (moving_frame) {
                fw::Group g;
                g.id = 1;
                g.mode = fw::GroupMode::Formation;
                g.frame.velocity = {0, 3, 0};
                s.groups.push_back(g);
                for (fw::Agent* agent : {&a, &b}) {
                    agent->velocity = {0, 3, 0};
                    agent->group = 1;
                    agent->has_slot = true;
                    agent->slot = agent->position;
                }
            } else {
                for (fw::Agent* agent : {&a, &b}) {
                    agent->has_destination = true;
                    agent->destination = agent->position;
                }
            }
            s.agents = {a, b};
            s.run(8);
            REQUIRE(s.orders[0].kind == fw::OrderKind::Hold);
            REQUIRE(s.orders[1].kind == fw::OrderKind::Hold);
            REQUIRE(s.first_moved[0] < 0);
            s.push(1, {-push, 0, 0});
            bool gave_way = false;
            for (int k = 0; k < 200; ++k) {
                s.step();
                gave_way = gave_way || s.orders[0].status == fw::Status::Waiting;
            }
            INFO((moving_frame ? "frame at 3 m/s" : "fixed berths")
                 << ", pushed at " << push << " m/s: agent 1 first left its Hold at t="
                 << s.first_moved[0] << " s");
            CHECK_FALSE(gave_way);
            CHECK(s.first_moved[0] < 0);
            CHECK(s.conflicts[0] == 0);
            CHECK(s.min_agent_gap >= 1.25);
        }
    }
}
