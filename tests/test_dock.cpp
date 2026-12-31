// The life of a docking (core/src/dock.h), flown through step(): every row of the state table in
// docs/design-b.md, section 6, has a test here, named after what happens. The pilot is exact: a body
// is where reference() of its order says. What a pilot with limits makes of it is judged by the
// flights of test_docking_flight.cpp.
#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include "checks.h"
#include "flightweave/flightweave.h"

using namespace flightweave;
namespace d = flightweave::detail;

namespace {

constexpr double dt = 0.05;
constexpr Id owner_id = 9;

Vec3 turn(const Quat& q, Vec3 v) {
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = cross(u, v) * 2.0;
    return v + t * q.w + cross(u, t);
}

// A sphere of 10 m at the origin with sockets on it, and agents of 3.3 m whose control point is
// their centre. Docked, one reaches 13.3 m out; S of a lone socket is 14.55 m, its staging point is
// 17.3 m from the centre.
struct Port {
    Config config;
    std::vector<Agent> agents;
    std::vector<Contact> contacts;
    std::vector<Socket> sockets;
    std::vector<Group> groups;
    std::unique_ptr<Memory> previous = std::make_unique<Memory>();
    std::unique_ptr<Memory> next = std::make_unique<Memory>();
    std::vector<std::byte> storage;
    Workspace workspace;
    std::vector<Guidance> orders;
    Result result{};
    Tick now = 0;
    bool frozen = false;  // the bodies stay where they are, relative to the owner

    Port(const Port& o)
        : config(o.config),
          agents(o.agents),
          contacts(o.contacts),
          sockets(o.sockets),
          groups(o.groups),
          previous(std::make_unique<Memory>(*o.previous)),
          orders(o.orders),
          now(o.now),
          frozen(o.frozen) {}
    Port() {
        Contact vessel;
        vessel.id = owner_id;
        vessel.proxy.radius = 10;
        contacts.push_back(vessel);
        add_socket(1, {1, 0, 0});
    }

    Socket& add_socket(Id id, Vec3 axis) {
        Socket s;
        s.id = id;
        s.owner = owner_id;
        s.position = axis * 10.0;
        s.axis = axis;
        sockets.push_back(s);
        return sockets.back();
    }
    Agent& add(Id id, Vec3 position, Id socket = no_id) {
        Agent a;
        a.id = id;
        a.proxy.radius = 3.3;
        a.position = position;
        a.ability.max_speed = 14;
        a.ability.max_acceleration = 2;
        a.ability.max_braking = 2;
        a.ability.turn_rate = 0.3;
        a.ability.turn_acceleration = 0.5;
        if (socket != no_id) a.docking = {.socket = socket, .command = DockingCommand::Approach};
        agents.push_back(a);
        return agents.back();
    }

    Agent& agent(Id id) {
        Agent* found = nullptr;
        for (Agent& a : agents) {
            if (found == nullptr && a.id == id) found = &a;
        }
        INFO("no such agent");
        REQUIRE(found != nullptr);
        return *found;
    }
    Socket& socket(Id id) {
        Socket* found = nullptr;
        for (Socket& s : sockets) {
            if (found == nullptr && s.id == id) found = &s;
        }
        INFO("no such socket");
        REQUIRE(found != nullptr);
        return *found;
    }
    Contact& owner() { return contacts.front(); }
    const Guidance& order(Id id) const {
        const Guidance* found = nullptr;
        for (const Guidance& g : orders) {
            if (found == nullptr && g.id == id) found = &g;
        }
        INFO("no order");
        REQUIRE(found != nullptr);
        return *found;
    }
    const DockMemory* dock(Id id) const {
        for (std::uint32_t i = 0; i < previous->dock_count; ++i) {
            if (previous->docks[i].agent == id) return &previous->docks[i];
        }
        return nullptr;
    }
    bool has(Id id, DockStage stage) const { return dock(id) != nullptr && dock(id)->stage == stage; }
    bool says(Id id, Status status, Reason reason) const {
        return order(id).status == status && order(id).reason == reason;
    }
    double depth(Id id, Id at = 1) {
        const Socket& s = socket(at);
        const Contact& o = owner();
        const Vec3 origin = o.position + turn(o.orientation, s.position);
        return dot(agent(id).position - origin, turn(o.orientation, s.axis));
    }

    // One tick, and then the time to the next one.
    void tick() {
        Snapshot world;
        world.clock.tick = now;
        world.clock.dt = dt;
        world.agents = agents;
        world.contacts = contacts;
        world.sockets = sockets;
        world.groups = groups;
        const Limits limits = d::required_limits(world, *previous);
        storage.assign(workspace_bytes(limits), std::byte{0});
        workspace.bind(storage, limits);
        orders.resize(agents.size());
        result = step(world, config, *previous, *next, workspace, orders);
        INFO(describe(result.problem));
        REQUIRE(result.committed);
        std::swap(previous, next);
        advance(dt);
        ++now;
    }
    void advance(double seconds) {
        for (Contact& c : contacts) {
            c.position = c.position + c.velocity * seconds;
            c.orientation = turned(c.orientation, c.angular_velocity, seconds);
        }
        for (Agent& a : agents) {
            const Vec3 before = a.velocity;
            const Guidance& g = order(a.id);
            if (frozen || a.state == FlightState::Excluded) {
                a.position = a.position + owner().velocity * seconds;
                continue;
            }
            const Reference r = reference(g, dt, seconds);
            if (g.kind != OrderKind::None && (r.thrust || r.has_position)) a.velocity = r.velocity;
            a.position = r.has_position ? r.position
                                        : a.position + (before + a.velocity) * (0.5 * seconds);
            if (g.has_orientation) {
                a.orientation = turned(g.orientation, g.angular_velocity, seconds);
                a.angular_velocity = g.angular_velocity;
            }
        }
    }
    void ticks(int n) {
        for (int i = 0; i < n; ++i) tick();
    }
    void seconds(double s) { ticks(static_cast<int>(s / dt + 0.5)); }
    bool until(const std::function<bool()>& done, double most = 120) {
        for (int i = 0; i < static_cast<int>(most / dt); ++i) {
            tick();
            if (done()) return true;
        }
        return false;
    }
    bool until_inside(Id id, double at_depth, double most = 120) {
        return until([&] { return has(id, DockStage::Inside) && depth(id) <= at_depth; }, most);
    }
    void lock(Id id, Id at) {
        Agent& a = agent(id);
        a.state = FlightState::Excluded;
        a.docking = {.socket = at, .command = DockingCommand::None};
        a.position = owner().position + turn(owner().orientation, socket(at).position);
        a.orientation = owner().orientation;
        a.velocity = owner().velocity;
    }
};

// One agent, on its axis 3 m outside its staging point.
Port alone() {
    Port port;
    port.add(1, {21, 0, 0}, 1);
    return port;
}
// A funnel and an owner that leave no certified way out at any speed.
void shut_the_gate(Port& port) {
    port.socket(1).funnel_slope = 0;
    port.socket(1).motion_uncertainty = 0.5;
}
// The same, let in and `depth` before the socket.
Port inside(double depth) {
    Port port = alone();
    REQUIRE(port.until_inside(1, depth));
    return port;
}

constexpr auto Transit = DockStage::Transit;
constexpr auto Staged = DockStage::Staged;
constexpr auto Inside = DockStage::Inside;
constexpr auto Leaving = DockStage::Leaving;

}  // namespace

// --- Outside --------------------------------------------------------------------------------

TEST_CASE("dock: committed, it is on its way to the staging point", "[docking][dock]") {
    Port port = alone();
    port.tick();
    REQUIRE(port.has(1, Transit));
    CHECK(port.dock(1)->front);
    CHECK(port.order(1).phase == Phase::Staging);
    CHECK(port.order(1).socket == 1);
    CHECK(length(port.order(1).target_position - Vec3{17.3, 0, 0}) < 1e-9);
    CHECK(port.says(1, Status::Valid, port.order(1).reason));
}

TEST_CASE("dock: on station but turned away it is staged and aligns", "[docking][dock]") {
    Port port = alone();
    port.tick();
    port.agent(1).position = {17.3, 0, 0};
    port.agent(1).velocity = {};
    const Quat off = turned({}, {0, 0, 1}, 0.5);
    port.frozen = true;
    port.agent(1).orientation = off;
    port.ticks(3);
    CHECK(port.has(1, Staged));
    CHECK(port.order(1).phase == Phase::Align);
    CHECK(port.order(1).kind == OrderKind::Hold);
    CHECK(port.says(1, Status::Valid, Reason::Aligning));
    CHECK(port.order(1).has_orientation);

    SECTION("pushed off its station it is under way again, with its turn and its clock") {
        const Tick clock = port.dock(1)->turn_tick;
        port.agent(1).position = {19.5, 0, 0};
        port.tick();
        CHECK(port.has(1, Transit));
        CHECK(port.dock(1)->front);
        CHECK(port.dock(1)->turn_tick == clock);
        CHECK(port.dock(1)->turn_best == 0);
    }
    SECTION("aligned, it is let in") {
        port.agent(1).orientation = {};
        port.tick();
        CHECK(port.has(1, Inside));
        CHECK(port.order(1).kind == OrderKind::Approach);
        CHECK(port.order(1).phase == Phase::FinalApproach);
        CHECK_FALSE(port.dock(1)->front);
    }
    SECTION("called back, or sent elsewhere, it is an ordinary agent on that tick") {
        port.agent(1).docking.command = DockingCommand::Withdraw;
        SECTION("Withdraw") {}
        SECTION("None") { port.agent(1).docking.command = DockingCommand::None; }
        port.tick();
        CHECK(port.dock(1) == nullptr);
        CHECK(port.order(1).kind != OrderKind::Approach);
        CHECK(port.order(1).socket == no_id);
        CHECK(port.order(1).status == Status::Valid);
    }
    SECTION("another socket is a new docking") {
        port.add_socket(2, {0, 0, 1});
        port.agent(1).docking.socket = 2;
        port.tick();
        REQUIRE(port.has(1, Transit));
        CHECK(port.dock(1)->socket == 2);
        CHECK(port.dock(1)->waiting_since == port.now - 1);
        CHECK(port.order(1).socket == 2);
    }
    SECTION("locked by the host, although it was never let in") {
        port.lock(1, 1);
        port.tick();
        CHECK(port.dock(1) == nullptr);
        CHECK(port.order(1).kind == OrderKind::None);
    }
}

TEST_CASE("dock: who is not next waits, and names who is before it", "[docking][dock]") {
    Port port = alone();
    port.add_socket(2, {0, 1, 0}).corridor = 7;
    port.socket(1).corridor = 7;
    port.add(2, {0, 60, 0}, 2);
    port.tick();
    CHECK(port.dock(1)->front);
    CHECK_FALSE(port.dock(2)->front);
    CHECK(port.has(2, Transit));
    CHECK(port.says(2, Status::Waiting, Reason::CorridorTaken));
    CHECK(port.order(2).limiting_kind == Entity::Agent);
    CHECK(port.order(2).limiting_id == 1);
    // On its sphere of waiting, well outside the end of any retreat.
    CHECK(length(port.order(2).target_position) > 25);
    // It still waits, for the same reason, when the first one is in.
    REQUIRE(port.until_inside(1, 5));
    CHECK(port.says(2, Status::Waiting, Reason::CorridorTaken));
    // And is next as soon as that one is latched.
    port.lock(1, 1);
    port.tick();
    CHECK(port.dock(2)->front);
}

TEST_CASE("dock: higher priority, longer waiting, lower id go first", "[docking][dock]") {
    Port port;
    port.add(1, {0, 60, 0}, 1);
    port.add(2, {0, -60, 0}, 1);
    SECTION("id") {
        port.tick();
        CHECK(port.dock(1)->front);
    }
    SECTION("priority") {
        port.agent(2).priority = 1;
        port.tick();
        CHECK(port.dock(2)->front);
    }
    SECTION("waiting") {
        port.agent(1).docking = {};
        port.tick();
        port.agent(1).docking = {.socket = 1, .command = DockingCommand::Approach};
        port.tick();
        CHECK(port.dock(2)->front);
        CHECK_FALSE(port.dock(1)->front);
    }
}

TEST_CASE("dock: each test at the gate has its reason", "[docking][dock]") {
    Port port = alone();
    SECTION("somebody is so near that the owner cannot grow") {
        port.add(2, {0, 15.4, 0});  // no goal, and stays
        port.seconds(15);
        CHECK(port.has(1, Staged));
        CHECK(port.says(1, Status::Waiting, Reason::OwnerCrowded));
        CHECK(port.order(1).limiting_id == 2);
        CHECK_FALSE(port.dock(1)->cleared);
        port.agent(2).position = {0, 60, 0};
        CHECK(port.until([&] { return port.has(1, Inside); }, 5));
    }
    SECTION("no way out at any speed") {
        shut_the_gate(port);
        port.tick();  // seen before it asks the owner to grow, and others may try at once
        CHECK(port.has(1, Transit));
        CHECK_FALSE(port.dock(1)->front);
        CHECK(port.dock(1)->stepped_back == Reason::NoWayOut);
        CHECK(port.says(1, Status::Waiting, Reason::NoWayOut));
    }
    SECTION("a body will come through the corridor") {
        Contact c;
        c.id = 50;
        c.proxy.radius = 2;
        c.position = {10.6, 5.9, 70};
        c.kind = ContactKind::Traffic;
        c.velocity = {0, 0, -4};
        port.contacts.push_back(c);
        bool told = false;
        CHECK_FALSE(port.until(
                [&] {
                    told = told || port.says(1, Status::Waiting, Reason::CorridorSwept);
                    return port.has(1, Inside);
                },
                17));
        CHECK(told);
        CHECK(port.until([&] { return port.has(1, Inside); }, 60));
    }
}

TEST_CASE("dock: it steps back when it cannot enter for turn_time", "[docking][dock]") {
    Port port = alone();
    port.add(3, {0, 0, 15.2});  // no goal, and stays: the owner cannot grow
    SECTION("another one gets the turn, and it rests") {
        port.add(2, {0, 60, 0}, 1);
        REQUIRE(port.until([&] { return port.dock(1)->stepped_back != Reason::None; }, 40));
        CHECK(static_cast<double>(port.now) * dt > port.config.docking.turn_time);
        CHECK(port.has(1, Transit));
        CHECK(port.dock(1)->stepped_back == Reason::OwnerCrowded);
        CHECK_FALSE(port.dock(1)->front);
        CHECK(port.dock(1)->waiting_since + 2 >= port.now);
        CHECK(port.says(1, Status::Waiting, Reason::OwnerCrowded));
        CHECK(port.until([&] { return port.dock(2)->front; }, 1));
        // And it goes on naming the one it stepped back for, all the way to its waiting place.
        int unnamed = 0;
        double farthest = 0;
        for (int i = 0; i < 200; ++i) {
            port.tick();
            unnamed += port.says(1, Status::Waiting, Reason::OwnerCrowded) &&
                       port.order(1).limiting_id == 3
                               ? 0
                               : 1;
            farthest = std::max(farthest, length(port.agent(1).position));
        }
        CHECK(unnamed == 0);
        CHECK(farthest > 25);
    }
    SECTION("on station and alone it keeps the turn") {
        port.seconds(4 * port.config.docking.turn_time);
        CHECK(port.dock(1)->front);
        CHECK(port.dock(1)->stepped_back == Reason::None);
    }
    SECTION("alone, and it never gets there: after three times as long") {
        port.agent(1).position = {40, 0, 0};
        port.frozen = true;
        port.seconds(2.5 * port.config.docking.turn_time);
        CHECK(port.dock(1)->front);
        CHECK(port.until([&] { return port.dock(1)->stepped_back == Reason::Stalled; },
                         port.config.docking.turn_time));
        CHECK(port.says(1, Status::Waiting, Reason::Stalled));
    }
}

TEST_CASE("dock: outside, the socket or its owner goes away", "[docking][dock]") {
    Port port = alone();
    port.tick();
    SECTION("the socket") { port.sockets.clear(); }
    SECTION("the owner") { port.contacts.clear(); port.add_socket(3, {0, 1, 0}); }
    SECTION("the track of the owner is too old") {
        port.owner().age = port.config.routing.max_target_age + 1;
    }
    port.frozen = port.contacts.empty();
    if (port.contacts.empty()) {
        Contact far;
        far.id = 8;
        far.position = {500, 0, 0};
        far.proxy.radius = 1;
        port.contacts.push_back(far);
    }
    port.tick();
    CHECK(port.has(1, Transit));
    CHECK(port.says(1, Status::MissingTarget, Reason::SocketMissing));
    CHECK_FALSE(port.dock(1)->front);
}

TEST_CASE("dock: outside, a socket that is shut or taken keeps the match", "[docking][dock]") {
    Port port = alone();
    SECTION("occupied") { port.socket(1).state = SocketState::Occupied; }
    SECTION("closed") { port.socket(1).state = SocketState::Closed; }
    SECTION("locked") {
        port.add(2, {});
        port.lock(2, 1);
    }
    port.seconds(10);
    CHECK(port.has(1, Transit));
    CHECK(port.says(1, Status::Waiting, Reason::SocketTaken));
    CHECK(length(port.agent(1).position) > 20);
    if (port.agents.size() > 1) {
        CHECK(port.order(1).limiting_id == 2);
        port.agents.pop_back();
    }
    port.socket(1).state = SocketState::Open;
    CHECK(port.until([&] { return port.has(1, Inside); }));
}

TEST_CASE("dock: outside, it may not dock here, or not now", "[docking][dock]") {
    Port port = alone();
    Reason why = Reason::None;
    SECTION("it cannot turn") {
        port.agent(1).ability.turn_rate = 0;
        why = Reason::CannotDock;
    }
    SECTION("the axis leads into the owner") {
        port.socket(1).axis = {-1, 0, 0};
        why = Reason::AxisInward;
    }
    SECTION("the owner turns too fast") {
        port.owner().angular_velocity = {0, 0, 0.3};
        why = Reason::SpinTooFast;
    }
    SECTION("the staging point is too close") {
        port.socket(1).staging = 5.2;
        why = Reason::StagingTooClose;
    }
    SECTION("the owner manoeuvres") {
        port.owner().acceleration = {0.2, 0, 0};
        why = Reason::OwnerManoeuvring;
    }
    port.seconds(3);
    CHECK(port.has(1, Transit));
    CHECK(port.says(1, Status::Waiting, why));
    CHECK(port.dock(1)->front == (why == Reason::OwnerManoeuvring));
    port.seconds(20);
    CHECK(length(port.agent(1).position) > 14.55);
}

// --- Inside ---------------------------------------------------------------------------------

TEST_CASE("dock: ready when all tolerances have held for the hold time", "[docking][dock]") {
    Port port = inside(1);
    REQUIRE(port.until([&] { return port.dock(1)->capturing; }));
    const Tick first = port.now - 1;
    CHECK(port.order(1).phase == Phase::FinalApproach);
    REQUIRE(port.until([&] { return port.dock(1)->ready; }));
    // 0.5 s, counted from the second tick in the tolerances.
    CHECK(port.now - 1 - first == 11);
    CHECK(port.order(1).phase == Phase::ReadyToLatch);
    CHECK(port.says(1, Status::Valid, Reason::None));
    port.seconds(30);  // for as long as it stays true: it is not stalled
    CHECK(port.order(1).phase == Phase::ReadyToLatch);
    CHECK(port.has(1, Inside));

    SECTION("a tolerance lost starts the time again") {
        port.agent(1).velocity.y += 0.2;
        port.tick();
        CHECK(port.order(1).phase == Phase::FinalApproach);
        CHECK_FALSE(port.dock(1)->ready);
        const Tick lost = port.now;
        REQUIRE(port.until([&] { return port.dock(1)->ready; }));
        CHECK(port.now - lost >= 10);
    }
    SECTION("locked, the docking is over") {
        port.lock(1, 1);
        port.tick();
        CHECK(port.dock(1) == nullptr);
        CHECK(port.order(1).kind == OrderKind::None);
        CHECK(port.order(1).phase == Phase::Inactive);
    }
}

TEST_CASE("dock: locked before it is ready", "[docking][dock]") {
    Port port = inside(0.3);
    SECTION("on the way in") {}
    SECTION("on the way out") {
        port.agent(1).docking.command = DockingCommand::Withdraw;
        port.tick();
        REQUIRE(port.has(1, Leaving));
    }
    port.lock(1, 1);
    port.tick();
    CHECK(port.dock(1) == nullptr);
    CHECK(port.order(1).kind == OrderKind::None);
}

TEST_CASE("dock: called back at any depth it leaves, and is an ordinary agent outside",
          "[docking][dock]") {
    const int way = GENERATE(0, 1, 2);  // Withdraw, None, another socket
    for (const double depth : {4.0, 1.0, 0.1, 0.02}) {
        CAPTURE(way, depth);
        Port port = inside(depth);
        if (way == 0) port.agent(1).docking.command = DockingCommand::Withdraw;
        if (way == 1) port.agent(1).docking.command = DockingCommand::None;
        if (way == 2) {
            port.add_socket(2, {0, 0, 1});
            port.agent(1).docking.socket = 2;
        }
        port.tick();
        CHECK(port.has(1, Leaving));
        CHECK(port.order(1).kind == OrderKind::Approach);
        CHECK(port.order(1).phase == Phase::Withdraw);
        CHECK(port.says(1, Status::Valid, Reason::Withdrawing));
        CHECK(port.order(1).socket == 1);
        REQUIRE(port.until([&] { return port.order(1).kind != OrderKind::Approach; }, 30));
        CHECK(length(port.agent(1).position) >= 14.55);
        if (port.agent(1).docking.command == DockingCommand::Approach) {
            CHECK(port.dock(1)->socket == 2);
        } else {
            CHECK(port.dock(1) == nullptr);
        }
    }
}

TEST_CASE("dock: inside and no nearer for turn_time it backs out, stalled", "[docking][dock]") {
    Port port = inside(4);
    port.add(2, {0, 60, 0}, 1);
    port.frozen = true;
    REQUIRE(port.until([&] { return port.has(1, Leaving); }, 60));
    CHECK(port.says(1, Status::Waiting, Reason::Stalled));
    CHECK(port.dock(1)->stepped_back == Reason::Stalled);
    port.frozen = false;
    // It does not turn round on the way out, and the other one gets the turn.
    CHECK(port.until(
            [&] {
                CHECK_FALSE(port.has(1, Inside));
                return port.has(1, Transit);
            },
            30));
    CHECK(port.dock(1)->stepped_back == Reason::Stalled);
    CHECK(port.until([&] { return port.dock(2)->front; }, 1));
    CHECK_FALSE(port.dock(1)->front);
}

TEST_CASE("dock: inside, a reason against it sends it out", "[docking][dock]") {
    Port port = inside(2);
    Reason why = Reason::SocketTaken;
    SECTION("occupied") { port.socket(1).state = SocketState::Occupied; }
    SECTION("closed") { port.socket(1).state = SocketState::Closed; }
    SECTION("somebody else is locked in it") {
        port.add(2, {});
        port.lock(2, 1);
        port.agents.back().position = {10, 0, 0};
    }
    SECTION("the owner accelerates") {
        port.owner().acceleration = {0, 0.2, 0};
        why = Reason::OwnerManoeuvring;
    }
    SECTION("the owner spins up") {
        port.owner().angular_velocity = {0.28, 0, 0};
        why = Reason::SpinTooFast;
    }
    SECTION("it cannot turn any more") {
        port.agent(1).ability.turn_rate = 0;
        why = Reason::CannotDock;
    }
    port.tick();
    CHECK(port.has(1, Leaving));
    CHECK(port.order(1).phase == Phase::Withdraw);
    CHECK(port.order(1).reason == why);
    CHECK(port.order(1).status == Status::Waiting);
}

TEST_CASE("dock: inside, the socket or its owner is gone or has moved", "[docking][dock]") {
    Port port = inside(1);
    const Vec3 pose = port.dock(1)->position;
    SECTION("the socket is gone") { port.sockets.clear(); }
    SECTION("the socket has moved") { port.socket(1).position.y += 0.01; }
    SECTION("another owner") {
        Contact c = port.owner();
        c.id = 8;
        c.position = {300, 0, 0};
        port.contacts.push_back(c);
        port.socket(1).owner = 8;
    }
    SECTION("the owner is gone") {
        port.contacts.front().id = 8;
        port.contacts.front().position = {300, 0, 0};
    }
    SECTION("the owner's track is too old") {
        port.owner().age = port.config.routing.max_target_age + 1;
    }
    port.tick();
    REQUIRE(port.has(1, Leaving));
    CHECK(port.order(1).phase == Phase::Withdraw);
    CHECK(port.order(1).reason == Reason::SocketMissing);
    CHECK(port.dock(1)->position == pose);
    double out = 0;
    port.until(
            [&] {
                out = length(port.agent(1).position);
                return port.order(1).kind != OrderKind::Approach;
            },
            30);
    CHECK(out >= 14.55);
    CHECK(std::abs(port.agent(1).position.y) < 0.01);  // straight out by the old axis
}

TEST_CASE("dock: rounding in the pose of the socket is no movement", "[docking][dock]") {
    Port port = inside(1);
    port.socket(1).position.y += 1e-15;
    port.socket(1).orientation = {.w = -1.0, .x = -0.0, .y = -0.0, .z = -0.0};
    port.tick();
    CHECK(port.has(1, Inside));
    port.socket(1).position.y = 0.0004;
    port.tick();
    CHECK(port.has(1, Inside));
}

TEST_CASE("dock: inside, a body is forecast through the corridor", "[docking][dock]") {
    const auto cross_at = [](Port& port, double x) {
        Contact c;
        c.id = 50;
        c.proxy.radius = 2;
        c.position = {x, 0, 40};
        c.velocity = {0, 0, -4};
        port.contacts.push_back(c);
    };
    SECTION("nearer than S it leaves if that can be certified") {
        Port port = inside(4);
        cross_at(port, 14);
        const double before = port.depth(1);
        port.tick();
        CHECK(port.order(1).reason == Reason::CorridorSwept);
        CHECK(port.order(1).status == Status::Waiting);
        CHECK(port.order(1).kind == OrderKind::Approach);
        port.seconds(1);
        CHECK(port.depth(1) > before);
    }
    SECTION("outside S it gives the corridor up at once") {
        Port port = inside(7);
        REQUIRE(length(port.agent(1).position) > 14.55);
        cross_at(port, 14);
        port.tick();
        CHECK(port.order(1).reason == Reason::CorridorSwept);
        CHECK(port.has(1, Transit));
        port.tick();
        CHECK(port.order(1).kind != OrderKind::Approach);
    }
}

TEST_CASE("dock: a blocked way out is named, and it does not go there", "[docking][dock]") {
    Port port = inside(1);
    Contact c;
    c.id = 50;
    c.proxy.radius = 1;
    c.position = {21, 0, 0};
    port.contacts.push_back(c);
    SECTION("going in it goes on, and gets there") {
        port.tick();
        CHECK(port.has(1, Inside));
        CHECK(port.order(1).status == Status::UnavoidableConflict);
        CHECK(port.order(1).limiting_kind == Entity::Contact);
        CHECK(port.order(1).limiting_id == 50);
        CHECK(port.until([&] { return port.dock(1)->ready; }));
    }
    SECTION("called back it leaves as far as there is room, and goes round") {
        port.agent(1).docking.command = DockingCommand::Withdraw;
        double least = 1e9;
        CHECK(port.until(
                [&] {
                    least = std::min(least, length(port.agent(1).position - c.position));
                    return port.dock(1) == nullptr;
                },
                30));
        CHECK(least > 1 + 3.3 + 1);
    }
    SECTION("called back it stays until the way is free") {
        c.position = {18.5, 0, 0};
        port.contacts.back() = c;
        port.agent(1).docking.command = DockingCommand::Withdraw;
        port.seconds(20);
        CHECK(port.has(1, Leaving));
        CHECK(port.order(1).status == Status::UnavoidableConflict);
        CHECK(port.order(1).limiting_id == 50);
        CHECK(length(port.agent(1).position - c.position) > 1 + 3.3 + 1);
        port.contacts.back().position = {21, 200, 0};
        CHECK(port.until([&] { return port.dock(1) == nullptr; }, 30));
    }
}

TEST_CASE("dock: out of the funnel or turned away it backs out, and comes back", "[docking][dock]") {
    Port port = inside(3);
    SECTION("beside the funnel") { port.agent(1).position.y += 1.5; }
    SECTION("turned away") { port.agent(1).orientation = turned({}, {0, 0, 1}, 0.2); }
    port.tick();
    CHECK(port.has(1, Leaving));
    CHECK(port.order(1).phase == Phase::Withdraw);
    // Beside the funnel nothing is certified, and it says that instead.
    CHECK((port.order(1).reason == Reason::OffApproach ||
           (port.agent(1).position.y > 0.5 &&
            port.says(1, Status::UnavoidableConflict, Reason::ConflictImminent))));
    // Wanted, 1 m out, well inside the funnel and aligned: in again. Or by way of the staging point.
    CHECK(port.until([&] { return port.has(1, Inside) && port.order(1).phase == Phase::FinalApproach; },
                     60));
    CHECK(port.until([&] { return port.dock(1)->ready; }));
}

TEST_CASE("dock: out of the funnel outside S it is an ordinary agent at once", "[docking][dock]") {
    Port port = inside(7);
    port.agent(1).position = {17, 9, 0};
    port.tick();
    CHECK(port.has(1, Transit));
    port.tick();
    CHECK(port.order(1).kind != OrderKind::Approach);
    CHECK(port.order(1).phase == Phase::Staging);
}

TEST_CASE("dock: on the way out and wanted again it turns round", "[docking][dock]") {
    Port port = inside(2);
    port.agent(1).docking.command = DockingCommand::Withdraw;
    port.ticks(4);
    REQUIRE(port.has(1, Leaving));
    port.agent(1).docking.command = DockingCommand::Approach;
    port.tick();
    CHECK(port.has(1, Inside));
    CHECK(port.order(1).phase == Phase::FinalApproach);

    SECTION("not nearer than 1 m to the socket: it goes out that far first") {
        Port near = inside(0.2);
        near.agent(1).docking.command = DockingCommand::Withdraw;
        near.tick();
        near.agent(1).docking.command = DockingCommand::Approach;
        near.tick();
        CHECK(near.has(1, Leaving));
        CHECK(near.order(1).reason == Reason::OffApproach);
        REQUIRE(near.until([&] { return near.has(1, Inside); }, 20));
        CHECK(near.depth(1) >= 0.99);
        CHECK(near.depth(1) < 2.0);
    }
}

TEST_CASE("dock: gone from the snapshot, the corridor is free", "[docking][dock]") {
    Port port = inside(2);
    port.add(2, {0, 60, 0}, 1);
    port.tick();
    CHECK(port.says(2, Status::Waiting, Reason::SocketTaken));
    CHECK(port.order(2).limiting_id == 1);
    port.agents.erase(port.agents.begin());
    port.tick();
    CHECK(port.dock(1) == nullptr);
    CHECK(port.dock(2)->front);
}

TEST_CASE("dock: without control it keeps the corridor until it is outside", "[docking][dock]") {
    Port port = inside(2);
    port.add(2, {0, 60, 0}, 1);
    Reason why = Reason::NotGuided;
    SECTION("steered by hand") { port.agent(1).state = FlightState::Uncontrolled; }
    SECTION("no authority") {
        port.agent(1).ability.authority = 0;
        why = Reason::ControlLost;
    }
    port.agent(1).velocity = {};
    port.ticks(3);
    CHECK(port.has(1, Leaving));
    CHECK(port.order(1).kind == OrderKind::None);
    CHECK(port.says(1, Status::NoControl, why));
    CHECK(port.says(2, Status::Waiting, Reason::SocketTaken));
    CHECK(port.order(2).limiting_id == 1);
    Port back = port;
    back.agent(1).state = FlightState::Active;  // taken up where it is
    back.agent(1).ability.authority = 1;
    back.tick();
    CHECK(back.has(1, Inside));
    CHECK(back.order(1).kind == OrderKind::Approach);

    Port stays = port;  // inside S, and keeps it
    stays.seconds(60);
    CHECK(stays.has(1, Leaving));
    CHECK_FALSE(stays.dock(2)->front);

    port.agent(1).velocity = {1, 0, 0};  // drifts out
    REQUIRE(port.until([&] { return port.has(1, Transit); }, 20));
    CHECK(length(port.agent(1).position) >= 14.55);
    CHECK(port.until([&] { return port.dock(2)->front; }, 1));
}

TEST_CASE("dock: a new group or slot does not disturb it", "[docking][dock]") {
    Port port = inside(2);
    Group g;
    g.id = 4;
    g.mode = GroupMode::Formation;
    g.frame.position = {0, 100, 0};
    port.groups.push_back(g);
    port.agent(1).group = 4;
    port.agent(1).has_slot = true;
    port.agent(1).slot = {0, 5, 0};
    port.tick();
    CHECK(port.has(1, Inside));
    CHECK(port.says(1, Status::Valid, Reason::None));
    port.agent(1).slot = {0, 9, 0};
    CHECK(port.until([&] { return port.dock(1)->ready; }));
    // When the docking is over it flies to the slot it has now.
    port.agent(1).docking.command = DockingCommand::Withdraw;
    REQUIRE(port.until([&] { return port.dock(1) == nullptr; }, 30));
    port.tick();
    CHECK(length(port.order(1).target_position - Vec3{0, 109, 0}) < 1e-9);
}

TEST_CASE("dock: a rejected tick and late orders leave everything as it is", "[docking][dock]") {
    Port port = inside(2);
    const Memory before = *port.previous;
    Snapshot world;
    world.clock.tick = port.now;
    world.clock.dt = dt;
    world.agents = port.agents;
    world.contacts = port.contacts;
    world.sockets = port.sockets;
    port.agent(1).position.x = std::nan("");
    const Result bad = step(world, port.config, *port.previous, *port.next, port.workspace,
                            port.orders);
    CHECK_FALSE(bad.committed);
    CHECK(*port.next == before);
    // Two ticks without an order: the pilot flies the last one on. The next order takes it up.
    Port late = inside(2);
    late.advance(dt);
    late.now += 1;
    late.tick();
    CHECK(late.has(1, Inside));
    CHECK(late.order(1).status == Status::Valid);
}

// --- Let go ---------------------------------------------------------------------------------

TEST_CASE("dock: locked with command Withdraw it is told when the way out is clear",
          "[docking][dock]") {
    Port port;
    port.add(1, {});
    port.lock(1, 1);
    port.tick();
    CHECK(port.order(1).phase == Phase::Inactive);
    port.agent(1).docking.command = DockingCommand::Withdraw;
    port.tick();
    CHECK(port.dock(1) == nullptr);
    CHECK(port.order(1).kind == OrderKind::None);
    CHECK(port.order(1).phase == Phase::ReadyToRelease);

    SECTION("somebody is in the way") {
        port.add(2, {18, 0, 0});
        port.tick();
        CHECK(port.order(1).phase == Phase::Inactive);
        CHECK(port.says(1, Status::NoControl, Reason::CorridorSwept));
        CHECK(port.order(1).limiting_kind == Entity::Agent);
        CHECK(port.order(1).limiting_id == 2);
        port.agent(2).position = {60, 60, 0};
        port.tick();
        CHECK(port.order(1).phase == Phase::ReadyToRelease);
    }
    SECTION("let go, it is in the corridor in the same tick and leaves") {
        port.agent(1).state = FlightState::Active;
        port.tick();
        CHECK(port.has(1, Leaving));
        CHECK(port.order(1).kind == OrderKind::Approach);
        CHECK(port.order(1).status == Status::Valid);
        CHECK(port.until([&] { return port.dock(1) == nullptr; }, 30));
    }
    SECTION("two that share a corridor are not let go on one tick") {
        port.add_socket(2, {0, 1, 0}).corridor = 7;
        port.socket(1).corridor = 7;
        port.add(2, {});
        port.lock(2, 2);
        port.agent(2).docking.command = DockingCommand::Withdraw;
        port.tick();
        CHECK(port.order(1).phase == Phase::ReadyToRelease);
        CHECK(port.order(2).phase == Phase::Inactive);
        CHECK(port.says(2, Status::NoControl, Reason::CorridorTaken));
        CHECK(port.order(2).limiting_kind == Entity::Agent);
        CHECK(port.order(2).limiting_id == 1);
        // And the one that has the grant says nothing of the kind.
        CHECK(port.says(1, Status::NoControl, Reason::NotGuided));
        CHECK(port.order(1).limiting_kind == Entity::None);
    }
    SECTION("the socket is not in the snapshot") {
        port.sockets.clear();
        port.tick();
        CHECK(port.order(1).phase == Phase::Inactive);
        CHECK(port.says(1, Status::NoControl, Reason::SocketMissing));
    }
    SECTION("the way out leads through the owner") {
        port.socket(1).axis = {-1, 0, 0};
        port.tick();
        CHECK(port.order(1).phase == Phase::Inactive);
        CHECK(port.says(1, Status::NoControl, Reason::AxisInward));
        CHECK(port.order(1).limiting_id == owner_id);
    }
    SECTION("another socket that is empty does not make its way out longer") {
        // With the size the owner would have with it in there the way out ended 26 m out and not
        // 19 m, and one that stands 31 m out with no order to go anywhere held it for ever.
        port.add_socket(2, {0, 1, 0});
        port.add(2, {31, 0, 0});
        port.tick();
        INFO(describe(port.order(1).reason) << " " << port.order(1).limiting_id);
        CHECK(port.order(1).phase == Phase::ReadyToRelease);
    }
}

TEST_CASE("dock: found in the funnel nearer than an ordinary agent may be", "[docking][dock]") {
    Port port = inside(2);
    *port.previous = Memory{};  // nobody remembers how it came there
    SECTION("wanted: it goes on in") {
        port.tick();
        CHECK(port.has(1, Inside));
        CHECK(port.order(1).kind == OrderKind::Approach);
        CHECK(port.until([&] { return port.dock(1)->ready; }));
    }
    SECTION("any other command: it leaves") {
        port.agent(1).docking.command = DockingCommand::None;
        port.tick();
        CHECK(port.has(1, Leaving));
        CHECK(port.order(1).phase == Phase::Withdraw);
    }
    SECTION("further out it is an ordinary agent") {
        port.agent(1).position = {15.2, 0, 0};
        port.agent(1).velocity = {};
        port.tick();
        CHECK(port.has(1, Transit));
        CHECK(port.order(1).kind != OrderKind::Approach);
        CHECK(port.order(1).status != Status::UnavoidableConflict);
    }
}

// --- Beside a docking -----------------------------------------------------------------------

TEST_CASE("dock: an escort too near is led out before anybody docks", "[docking][dock]") {
    Port port = alone();
    Group g;
    g.id = 4;
    g.mode = GroupMode::Formation;
    g.frame.anchor_kind = Entity::Contact;
    g.frame.anchor = owner_id;
    port.groups.push_back(g);
    Agent& escort = port.add(2, {0, 15.5, 0});
    escort.group = 4;
    escort.has_slot = true;
    escort.slot = {0, 15.5, 0};
    bool told = false;
    CHECK(port.until(
            [&] {
                told = told || port.says(2, Status::Waiting, Reason::MakingRoom);
                CHECK(port.order(2).status != Status::UnavoidableConflict);
                return port.dock(1)->ready;
            },
            90));
    CHECK(told);
    CHECK(length(port.agent(2).position) > 13.3 + 3.3 + 1.5);
}

// --- The group report -------------------------------------------------------------------------

TEST_CASE("dock: a crew is ready when every required socket is filled", "[docking][dock]") {
    Port port;
    port.add_socket(2, {0, 0, 1});
    for (Socket& s : port.sockets) s.required = true;
    Group g;
    g.id = 4;
    g.mode = GroupMode::Formation;
    g.frame.anchor_kind = Entity::Contact;
    g.frame.anchor = owner_id;
    port.groups.push_back(g);
    port.add(1, {21, 0, 0}, 1).group = 4;
    port.add(2, {0, 40, 0}).group = 4;
    port.agent(2).has_slot = true;
    port.agent(2).slot = {0, 40, 0};
    port.agent(2).docking.seeking = true;
    const auto report = [&]() -> const GroupReport& { return port.workspace.group_reports()[0]; };

    REQUIRE(port.until([&] { return port.dock(1)->ready; }));
    CHECK(report().members == 2);
    CHECK(report().unmatched == 1);
    CHECK(report().required_missing == 1);  // socket 2; the first has somebody ready
    CHECK_FALSE(report().ready);
    port.lock(1, 1);
    port.tick();
    CHECK(report().required_missing == 1);
    port.lock(2, 2);
    port.tick();
    CHECK(report().unmatched == 0);
    CHECK(report().required_missing == 0);
    CHECK(report().arrived == 2);
    CHECK(report().ready);
    port.agent(1).docking.command = DockingCommand::Withdraw;
    port.tick();
    CHECK(report().arrived == 1);
    CHECK_FALSE(report().ready);
}
