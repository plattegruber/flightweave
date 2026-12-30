// The interface of release B: what of it is real already (the order's timeline, validation, sizes)
// and that the rest says it is not there. The cases tagged [stub] go with FLIGHTWEAVE_STUB.
#include <array>
#include <cmath>
#include <cstddef>
#include <memory>
#include <span>
#include <string>
#include <vector>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include "flightweave/flightweave.h"

#include "checks.h"
#include "path.h"

using namespace flightweave;
using Catch::Approx;
namespace d = flightweave::detail;

namespace {

constexpr double dt = 0.05;

struct Scene {
    std::vector<Agent> agents;
    std::vector<Contact> contacts;
    std::vector<Socket> sockets;
    Config config;
    std::unique_ptr<Memory> previous = std::make_unique<Memory>();
    std::unique_ptr<Memory> next = std::make_unique<Memory>();
    std::vector<std::byte> storage;
    Workspace workspace;
    std::vector<Guidance> orders;

    Scene() {
        Agent agent;
        agent.id = 3;
        agent.proxy.radius = 3.3;
        agent.position = {60, 0, 0};
        agent.ability.max_speed = 14;
        agent.ability.max_acceleration = 2;
        agent.ability.max_braking = 2;
        agent.ability.turn_rate = 0.3;
        agent.ability.turn_acceleration = 0.5;
        agents.push_back(agent);
        agent.id = 2;
        agent.position = {60, 40, 0};
        agents.push_back(agent);
        Contact vessel;
        vessel.id = 9;
        vessel.proxy.radius = 10;
        contacts.push_back(vessel);
        orders.resize(agents.size());
    }

    Snapshot snapshot() const {
        Snapshot world;
        world.clock.dt = dt;
        world.agents = agents;
        world.contacts = contacts;
        world.sockets = sockets;
        return world;
    }

    Result run() {
        const Snapshot world = snapshot();
        const Limits limits = d::required_limits(world, *previous);
        storage.assign(workspace_bytes(limits), std::byte{0});
        workspace.bind(storage, limits);
        return step(world, config, *previous, *next, workspace, orders);
    }
};

Socket seat(Id id) {
    Socket socket;
    socket.id = id;
    socket.owner = 9;
    socket.position = {10, 0, 0};
    return socket;
}

Guidance approach_order() {
    Guidance order;
    order.id = 1;
    order.kind = OrderKind::Approach;
    order.issued_tick = 10;
    order.valid_until_tick = 12;
    order.commit_time = dt;
    order.position = {15, 1, -2};
    order.velocity = {3, 1, 0};
    order.acceleration = {-0.5, 0.25, 0.1};
    order.coast_acceleration = {-0.1, 0.02, 0};
    order.retreat_acceleration = {1.6, 0.2, 0};
    order.retreat_time = 1.5;
    order.rest_velocity = {3, 0, 0};
    order.fallback_brake = 1.7;
    order.has_orientation = true;
    order.angular_velocity = {0, 0, 0.1};
    order.position_tolerance = 0.05;
    order.velocity_tolerance = 0.05;
    order.target_position = {13, 1, -2};
    order.target_velocity = {3, 1, 0};
    return order;
}

std::vector<ProblemReport> problems(const Validation& v) {
    std::vector<ProblemReport> out;
    for (std::uint32_t i = 0; i < v.count && i < max_problems; ++i) out.push_back(v.problems[i]);
    return out;
}

}  // namespace

TEST_CASE("docking: step refuses a snapshot with sockets and names the lowest", "[docking][stub]") {
    Scene scene;
    REQUIRE(scene.run().committed);
    scene.sockets = {seat(8), seat(5)};
    const Result result = scene.run();
    CHECK_FALSE(result.committed);
    CHECK(result.status == TickStatus::InvalidInput);
    CHECK(result.problem == Problem::NotImplemented);
    CHECK(result.offending_kind == Entity::Socket);
    CHECK(result.offending_id == 5);
}

TEST_CASE("docking: step refuses an agent that has a command or a socket", "[docking][stub]") {
    const auto refused = [](auto&& change) {
        Scene scene;
        change(scene);
        const Result result = scene.run();
        return !result.committed && result.problem == Problem::NotImplemented &&
               result.offending_kind == Entity::Agent && result.offending_id == 2;
    };
    CHECK(refused([](Scene& s) { s.agents[1].docking.command = DockingCommand::Approach; }));
    CHECK(refused([](Scene& s) { s.agents[1].docking.socket = 4; }));
    CHECK(refused([](Scene& s) {
        for (Agent& agent : s.agents) agent.docking.command = DockingCommand::Withdraw;
    }));
    // What is for assign() alone does not concern step().
    Scene scene;
    REQUIRE(scene.run().committed);
    const std::vector<Guidance> before = scene.orders;
    for (Agent& agent : scene.agents) {
        agent.docking.seeking = true;
        agent.docking.pinned = true;
        agent.docking.traits = 5;
    }
    REQUIRE(scene.run().committed);
    CHECK(hash(std::span<const Guidance>(before)) ==
          hash(std::span<const Guidance>(scene.orders)));
}

TEST_CASE("docking: assign says that it is not implemented and is never feasible",
          "[docking][stub]") {
    Scene scene;
    scene.sockets = {seat(5)};
    std::vector<std::byte> scratch(assign_bytes(2, 1));
    std::array<Match, 2> matches{};
    std::array<Seat, 1> seats{};
    const AssignResult result = assign(scene.snapshot(), scene.config, *scene.previous,
                                       MatchPolicy{}, scratch, matches, seats);
    CHECK(result.status == AssignStatus::NotImplemented);
    CHECK_FALSE(result.feasible);
    CHECK(result.match_count == 0);
    CHECK(result.seat_count == 0);
    CHECK(matches[0] == Match{});
    CHECK(seats[0] == Seat{});
    CHECK(result.required_matches == 2);
    CHECK(result.required_seats == 1);
    CHECK(result.required_scratch_bytes == assign_bytes(2, 1));
    CHECK(assign_bytes(256, 256) == 315392);
}

TEST_CASE("docking: a host without sockets needs the workspace it always needed", "[docking]") {
    Limits limits;
    limits.agents = 40;
    limits.groups = 3;
    limits.contacts = 5;
    const std::size_t before = workspace_bytes(limits);
    limits.sockets = 2;
    limits.docking = 3;
    CHECK(workspace_bytes(limits) ==
          before + 2 * workspace_bytes_per_socket + 3 * workspace_bytes_per_docking);
    Scene scene;
    const Limits plain = d::required_limits(scene.snapshot(), *scene.previous);
    CHECK(plain.sockets == 0);
    CHECK(plain.docking == 0);
}

TEST_CASE("docking: required limits count commands and remembered dockings", "[docking]") {
    Scene scene;
    scene.sockets = {seat(1), seat(2), seat(3)};
    scene.agents[0].docking.command = DockingCommand::Approach;
    Limits limits = d::required_limits(scene.snapshot(), *scene.previous);
    CHECK(limits.sockets == 3);
    CHECK(limits.docking == 1);
    // Just unlocked: it names a socket without a command. Locked: it needs nothing.
    scene.agents[1].docking.socket = 2;
    CHECK(d::required_limits(scene.snapshot(), *scene.previous).docking == 2);
    scene.agents[1].state = FlightState::Excluded;
    CHECK(d::required_limits(scene.snapshot(), *scene.previous).docking == 1);
    scene.previous->dock_count = 1;
    limits = d::required_limits(scene.snapshot(), *scene.previous);
    CHECK(limits.docking == 2);
    scene.previous->dock_count = 7;  // never more than there are agents
    CHECK(d::required_limits(scene.snapshot(), *scene.previous).docking == 2);
}

TEST_CASE("docking: a socket is validated field by field", "[docking][validate]") {
    const auto found = [](auto&& change) {
        Socket socket = seat(5);
        change(socket);
        Validation v;
        d::check_socket(socket, v);
        return problems(v);
    };
    const std::vector<ProblemReport> none;
    const std::vector<ProblemReport> range{{Problem::SocketOutOfRange, Entity::Socket, 5}};
    CHECK(found([](Socket&) {}) == none);
    CHECK(found([](Socket& s) { s.owner = 77; }) == none);
    CHECK(found([](Socket& s) { s.owner_kind = Entity::Agent; }) == range);
    CHECK(found([](Socket& s) { s.axis = {1, 1, 0}; }) == range);
    CHECK(found([](Socket& s) { s.axis = {}; }) == range);
    CHECK(found([](Socket& s) { s.state = static_cast<SocketState>(3); }) == range);
    CHECK(found([](Socket& s) { s.staging = -1; }) == range);
    CHECK(found([](Socket& s) { s.approach_speed = 0; }) == range);
    CHECK(found([](Socket& s) { s.funnel_radius = 0; }) == range);
    CHECK(found([](Socket& s) { s.funnel_slope = 1.5; }) == range);
    CHECK(found([](Socket& s) { s.motion_uncertainty = -0.1; }) == range);
    CHECK(found([](Socket& s) { s.capture.position = 0; }) == range);
    CHECK(found([](Socket& s) { s.capture.speed = 0; }) == range);
    CHECK(found([](Socket& s) { s.capture.angle = 0; }) == range);
    CHECK(found([](Socket& s) { s.capture.rate = 0; }) == range);
    CHECK(found([](Socket& s) { s.capture.hold_time = -1; }) == range);
    // Not metres for centimetres, nor degrees for radians: the largest that are taken, and the
    // next number after each.
    const auto above = [](double x) { return std::nextafter(x, 2 * x); };
    CHECK(found([](Socket& s) { s.funnel_radius = 1.0; }) == none);
    CHECK(found([&](Socket& s) { s.funnel_radius = above(1.0); }) == range);
    CHECK(found([](Socket& s) { s.capture.angle = 0.1; }) == none);
    CHECK(found([&](Socket& s) { s.capture.angle = above(0.1); }) == range);
    CHECK(found([](Socket& s) { s.capture.angle = 1.05; }) == range);
    CHECK(found([](Socket& s) { s.capture.position = s.funnel_radius; }) == none);
    CHECK(found([&](Socket& s) { s.capture.position = above(s.funnel_radius); }) == range);
    CHECK(found([](Socket& s) { s.funnel_radius = 0.02; }) == range);  // position is 0.05
    // The bound follows the radius only when that is a number.
    CHECK(found([](Socket& s) { s.funnel_radius = std::nan(""); }) ==
          std::vector<ProblemReport>{{Problem::NotFinite, Entity::Socket, 5}});
    CHECK(found([](Socket& s) { s.position.x = std::nan(""); }) ==
          std::vector<ProblemReport>{{Problem::NotFinite, Entity::Socket, 5}});
    CHECK(found([](Socket& s) { s.orientation = {2, 0, 0, 0}; }) ==
          std::vector<ProblemReport>{{Problem::OrientationNotUnit, Entity::Socket, 5}});
}

TEST_CASE("docking: the policy is validated", "[docking][validate]") {
    const auto found = [](auto&& change) {
        Config config;
        change(config.docking);
        Validation v;
        d::check_config(config, 0.05, v);
        return problems(v);
    };
    const std::vector<ProblemReport> none;
    const std::vector<ProblemReport> range{{Problem::ConfigOutOfRange, Entity::Config, no_id}};
    CHECK(found([](DockingPolicy&) {}) == none);
    CHECK(found([](DockingPolicy& p) { p.station_share = 1.0; }) == none);
    CHECK(found([](DockingPolicy& p) { p.station_share = 0.0; }) == range);
    CHECK(found([](DockingPolicy& p) { p.station_share = 1.01; }) == range);
    CHECK(found([](DockingPolicy& p) { p.turn_share = 0.0; }) == range);
    CHECK(found([](DockingPolicy& p) { p.turn_time = -1.0; }) == range);
}

TEST_CASE("docking: ids of sockets and double locks are reported in order", "[docking][validate]") {
    Scene scene;
    scene.sockets = {seat(8), seat(5), seat(8)};
    for (Agent& agent : scene.agents) {
        agent.state = FlightState::Excluded;
        agent.docking.socket = 5;
    }
    std::vector<std::uint32_t> a(2), g(0), c(1), s(3);
    Validation v;
    d::check_ids(scene.snapshot(), a, g, c, v, d::Thoroughness::Exact, s);
    CHECK(s == std::vector<std::uint32_t>{1, 0, 2});
    CHECK(problems(v) == std::vector<ProblemReport>{{Problem::DuplicateId, Entity::Socket, 8}});
    const Limits limits = d::required_limits(scene.snapshot(), *scene.previous);
    scene.storage.assign(workspace_bytes(limits), std::byte{0});
    scene.workspace.bind(scene.storage, limits);
    Validation all;
    d::check_snapshot(scene.snapshot(), scene.config, *scene.previous, &scene.workspace, 2, a, g, c,
                      all, d::Thoroughness::Exact, s);
    CHECK(problems(all) ==
          std::vector<ProblemReport>{{Problem::NotImplemented, Entity::Socket, 5},
                                     {Problem::DuplicateId, Entity::Socket, 8},
                                     {Problem::SocketLockedTwice, Entity::Socket, 5}});
}

TEST_CASE("docking: an approach order is five pieces of motion of the body origin", "[docking]") {
    const Guidance order = approach_order();
    // The same motion as a path of the library, which knows nothing of orders.
    d::Path path;
    path.position = order.position;
    path.velocity = order.velocity;
    REQUIRE(d::append(path, dt, order.acceleration));
    REQUIRE(d::append(path, dt, order.coast_acceleration));
    REQUIRE(d::append(path, order.retreat_time, order.retreat_acceleration));
    const Vec3 left = d::state_at(path, path.rest_time).velocity - order.rest_velocity;
    REQUIRE(d::append(path, length(left) / order.fallback_brake,
                      left * (-order.fallback_brake / length(left))));
    for (int i = 0; i <= 500; ++i) {
        const double t = 0.013 * i;
        const Reference r = reference(order, dt, t);
        const d::PathState want = d::state_at(path, t);
        INFO("t = " << t);
        CHECK(r.has_position);
        CHECK(length(r.position - want.position) < 1e-9);
        CHECK(length(r.velocity - want.velocity) < 1e-9);
        CHECK(r.expired == (t >= 2 * dt));
        CHECK(r.at_rest == (t >= path.rest_time));
        CHECK(r.has_orientation);
        CHECK(r.orientation == turned(order.orientation, order.angular_velocity, t));
        CHECK(r.angular_velocity == order.angular_velocity);
    }
}

TEST_CASE("docking: a fresher socket moves the reference by at most the tolerance", "[docking]") {
    const Guidance order = approach_order();
    const double t = 0.03;
    const Reference plain = reference(order, dt, t);
    SocketTrack track{order.target_position + order.target_velocity * t, order.target_velocity};
    CHECK(length(reference_tracking(order, dt, t, track).position - plain.position) < 1e-12);
    track.position = track.position + Vec3{0, 0.02, 0};
    track.velocity = track.velocity + Vec3{5, 0, 0};
    const Reference moved = reference_tracking(order, dt, t, track);
    CHECK(length(moved.position - plain.position - Vec3{0, 0.02, 0}) < 1e-12);
    CHECK(length(moved.velocity - plain.velocity - Vec3{0.05, 0, 0}) < 1e-12);
    // The way out is flown as it was certified.
    const Reference out = reference(order, dt, 0.4);
    CHECK(reference_tracking(order, dt, 0.4, track).position == out.position);
}

TEST_CASE("docking: turned is a rotation", "[docking]") {
    const Vec3 w{0.02, -0.07, 0.1};
    const double rate = length(w);
    for (const double t : {0.0, 0.05, 1.0, 7.0, 60.0, 300.0}) {
        const Quat q = turned(Quat{}, w, t);
        const double half = 0.5 * rate * t;
        const Vec3 axis = w * (std::sin(half) / rate);
        const Quat want{std::cos(half), axis.x, axis.y, axis.z};
        const double same = q.w * want.w + q.x * want.x + q.y * want.y + q.z * want.z;
        INFO("t = " << t);
        CHECK(std::abs(std::abs(same) - 1.0) < 1e-12);
        CHECK(std::abs(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z - 1.0) < 1e-12);
    }
}

TEST_CASE("docking: every new enumerator has a name of its own", "[docking]") {
    CHECK(std::string(describe(AssignStatus::NotImplemented)) != "unknown");
    for (int i = 0; i <= static_cast<int>(MatchReason::SeatLost); ++i) {
        CHECK(std::string(describe(static_cast<MatchReason>(i))) != "unknown");
    }
    for (int i = 0; i <= static_cast<int>(SeatReason::LeftEmpty); ++i) {
        CHECK(std::string(describe(static_cast<SeatReason>(i))) != "unknown");
    }
    for (int i = 0; i <= static_cast<int>(Reason::MakingRoom); ++i) {
        CHECK(std::string(describe(static_cast<Reason>(i))) != "unknown");
    }
    CHECK(std::string(describe(Phase::Withdraw)) == "withdraw");
    CHECK(std::string(describe(Phase::ReadyToRelease)) == "ready to release");
}
