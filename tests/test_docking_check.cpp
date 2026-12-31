// The independent checker of docking flights (host/docking_check.h) must be able to fail. Here a
// legal way in is accepted, and one fault after the other is planted into it: every rule catches
// its own.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <functional>
#include <limits>
#include <vector>

#include "flightweave_host/docking.h"
#include "flightweave_host/docking_scenes.h"

using namespace fwhost;
using Catch::Approx;
using flightweave::Quat;
using flightweave::Socket;
using flightweave::Vec3;
using flightweave::cross;
using flightweave::length;
using flightweave::rotate;

namespace {

constexpr double h = 1.0 / 60.0;
constexpr double degree = 0.017453292519943295;

// Bodies drawn on rails: an owner that moves and turns evenly, and drones that are where they are
// put in the owner's axes. No pilot, no orders: exactly the motion a case wants judged.
struct Rails {
    DockingScene scene;
    // Depth of the shoe of a drone at a time, m; how far it is off to the side (owner axes), m;
    // and by how much it is turned away from the docked attitude (owner axes), rad.
    struct Way {
        std::function<double(double)> depth = [](double) { return 0.0; };
        std::function<Vec3(double)> side = [](double) { return Vec3{}; };
        std::function<Vec3(double)> tilt = [](double) { return Vec3{}; };
        std::size_t socket = 0;  // index, the axis it moves along
        bool committed = true;
        std::function<bool(double)> claims = [](double) { return false; };
    };
    std::vector<Way> ways;
    // The last word on every frame before the checker sees it.
    std::function<void(DockingFrame&)> spoil;

    explicit Rails(Vec3 spin = {0, 0, 0.1}) {
        scene.vessels.push_back(docking_ball(10, spin));
        scene.sockets.push_back(socket_on_ball(1, {1, 0, 0}, 10));
        add({});
    }
    void add(const Way& way) {
        scene.drones.push_back(docking_drone(scene.drones.size() + 1, {}));
        ways.push_back(way);
    }

    Vec3 body_place(const Way& w, double t, Quat& attitude) const {  // owner axes
        const Socket& s = scene.sockets[w.socket];
        attitude = rotation(w.tilt(t)) * s.orientation;
        return s.position + s.axis * w.depth(t) + w.side(t) -
               rotate(attitude, Vec3{0, 0, 1.67});
    }
    BodyState owner(double t) const {
        BodyState o = scene.vessels[0].start;
        o.position = o.velocity * t;
        o.orientation = turned_by({}, o.angular_velocity * t);
        return o;
    }
    BodyState drone(std::size_t i, double t) const {
        const auto at = [&](double when) {
            BodyState b;
            const BodyState o = owner(when);
            Quat q;
            const Vec3 r = body_place(ways[i], when, q);
            b.position = o.position + rotate(o.orientation, r);
            b.orientation = o.orientation * q;
            return b;
        };
        // Its velocities are what its places say.
        constexpr double e = 1e-4;
        BodyState b = at(t);
        const BodyState before = at(t - e);
        const BodyState after = at(t + e);
        b.velocity = (after.position - before.position) * (0.5 / e);
        b.angular_velocity = rotation_between(before.orientation, after.orientation) * (0.5 / e);
        return b;
    }
    DockingReport judge(double seconds) const {
        DockingChecker checker = docking_checker(scene);
        const auto ticks = static_cast<std::uint64_t>(seconds / h + 0.5);
        for (std::uint64_t k = 0; k <= ticks; ++k) {
            DockingFrame f;
            f.tick = k;
            f.time = static_cast<double>(k) * h;
            f.sockets = scene.sockets;
            for (const VesselSpec& v : scene.vessels) f.vessels.push_back({v.start, true});
            f.vessels[0].body = owner(f.time);
            for (std::size_t i = 0; i < ways.size(); ++i) {
                AgentTruth a;
                a.body = drone(i, f.time);
                if (ways[i].committed) a.committed = scene.sockets[ways[i].socket].id;
                a.ready_claimed = k % 3 == 0 && ways[i].claims(f.time);
                f.agents.push_back(a);
            }
            if (spoil) spoil(f);
            checker.add(f);
        }
        return checker.report();
    }
};

// From `from` m out, outside the full gap at 6 m, to the seat: at `speed`, and gently at the end.
std::function<double(double)> go_in(double speed, double from = 6.0) {
    return [speed, from](double t) {
        const double along = from - speed * t;
        const double turn = speed;  // where the exponential takes over: x' = -x from x = speed on
        return along > turn ? along : turn * std::exp(-(t - (from - turn) / speed));
    };
}

// In at 0.5 m/s until 8 s, 2 m off; then outward at 0.5 m/s^2 until it moves at 1.5 m/s. From 12 s
// on it goes on like that, or comes back.
std::function<double(double)> in_and_out(bool back = false) {
    return [back](double t) {
        if (t < 8) return 6.0 - 0.5 * t;
        if (t < 12) return 2.0 - 0.5 * (t - 8) + 0.25 * (t - 8) * (t - 8);
        return 4.0 + 1.5 * (t - 12) - (back ? 0.25 * (t - 12) * (t - 12) : 0.0);
    };
}

// Only this rule, and this rule.
void only(const DockingReport& r, DockingRule rule) {
    INFO(format_docking_report(r));
    CHECK(r.broken(rule) > 0);
    CHECK(r.violations() == r.broken(rule));
}

void clean(const DockingReport& r) {
    INFO(format_docking_report(r));
    CHECK(r.clean());
}

// The whole of B01 as the stand-in flies it, frame by frame.
struct Tape {
    DockingScene scene = scene_b01();
    std::vector<DockingFrame> frames;
    std::size_t latched = 0;   // first frame
    std::size_t released = 0;  // likewise
    Tape() {
        scene.expect = {};
        scene.record = [this](const DockingFrame& f) { frames.push_back(f); };
        StandinDocking standin;
        const DockingResult r = fly_docking(scene, standin);
        INFO(format_docking(r, true));
        REQUIRE(r.passed());
        for (std::size_t k = 1; k < frames.size(); ++k) {
            const bool now = frames[k].agents[0].latched_in != no_id;
            const bool was = frames[k - 1].agents[0].latched_in != no_id;
            if (now && !was) latched = k;
            if (was && !now) released = k;
        }
        REQUIRE(latched > 0);
        REQUIRE(released > latched);
    }
    DockingReport judge(const std::function<void(DockingFrame&, std::size_t)>& spoil = {},
                        std::size_t end = ~std::size_t{0}) const {
        DockingChecker checker = docking_checker(scene);
        for (std::size_t k = 0; k < std::min(end, frames.size()); ++k) {
            DockingFrame f = frames[k];
            if (spoil) spoil(f, k);
            checker.add(f);
        }
        return checker.report();
    }
};

}  // namespace

// --- What it measures with ---------------------------------------------------------------------

TEST_CASE("docking check: the shoe is measured in the owner's turning axes", "[docking][check]") {
    BodyState owner;
    owner.position = {5, -3, 2};
    owner.velocity = {3, 0, 0};
    owner.orientation = rotation({0.3, -0.8, 1.1});
    owner.angular_velocity = {0.05, 0.02, 0.1};
    const Socket s = socket_on_ball(1, {1, 2, -1}, 10);
    const Vec3 shoe{0, 0, 1.67};
    const Vec3 side = cross(s.axis, Vec3{0, 0, 1}) * (0.07 / length(cross(s.axis, Vec3{0, 0, 1})));

    BodyState b;
    const Vec3 twist{0.01, 0.02, -0.02};
    b.orientation = owner.orientation * (rotation(twist) * s.orientation);
    b.position = owner.position + rotate(owner.orientation, s.position + s.axis * 0.4 + side) -
                 rotate(b.orientation, shoe);
    b.angular_velocity = owner.angular_velocity + Vec3{0, 0.003, 0.004};
    // Comes in at 0.3 m/s, as seen from the owner.
    const Vec3 point = b.position + rotate(b.orientation, shoe) - owner.position;
    b.velocity = owner.velocity + cross(owner.angular_velocity, point) -
                 rotate(owner.orientation, s.axis) * 0.3 -
                 cross(b.angular_velocity, rotate(b.orientation, shoe));

    const ShoeError e = shoe_error(b, shoe, owner, s);
    CHECK(e.depth == Approx(0.4).margin(1e-12));
    CHECK(e.side == Approx(0.07).margin(1e-12));
    CHECK(e.position == Approx(std::hypot(0.4, 0.07)).margin(1e-12));
    CHECK(e.closing == Approx(0.3).margin(1e-12));
    CHECK(e.angle == Approx(0.03).margin(1e-9));
    CHECK(e.rate == Approx(0.005).margin(1e-12));
    // The speed is that of the shoe against the socket, not against the place it is at.
    const Vec3 off = rotate(owner.orientation, s.axis * 0.4 + side);
    const Vec3 expected = cross(owner.angular_velocity, off) - rotate(owner.orientation, s.axis) * 0.3;
    CHECK(e.speed == Approx(length(expected)).margin(1e-12));

    // An attitude turned right round is measured as that.
    b.orientation = b.orientation * Quat{0, 1, 0, 0};
    CHECK(shoe_error(b, shoe, owner, s).angle > 3.1);
}

TEST_CASE("docking check: distances of boxes", "[docking][check]") {
    const HullBox unit_box{{1, 2, 3}, {}};
    BodyState a;
    BodyState b;
    b.position = {5, 0, 0};
    CHECK(box_separation(a, unit_box, b, unit_box) == Approx(3.0));
    b.position = {1.5, 0, 0};
    CHECK(box_separation(a, unit_box, b, unit_box) < 0);
    // Turned by 45 degrees about z an edge points at the other one.
    b.orientation = rotation({0, 0, 45 * degree});
    b.position = {1 + 3 / std::sqrt(2.0) + 0.25, 0, 0};
    CHECK(box_separation(a, unit_box, b, unit_box) == Approx(0.25).margin(1e-12));
    // Edge against edge: only a cross product separates these two.
    const HullBox stick{{5, 0.1, 0.1}, {}};
    BodyState c;
    BodyState d;
    c.orientation = rotation({45 * degree, 0, 0});
    d.orientation = rotation({0, 0, 90 * degree}) * rotation({45 * degree, 0, 0});
    d.position = {0, 0, 0.3};
    CHECK(box_separation(c, stick, d, stick) == Approx(0.3 - 0.2 * std::sqrt(2.0)).margin(1e-12));
    // A box off its body's origin, and a sphere.
    const HullBox off{{1, 1, 1}, {0, 0, 2}};
    CHECK(box_sphere_gap(a, off, {0, 0, 5}, 1.5) == Approx(0.5));
    CHECK(box_sphere_gap(a, off, {0, 0, 2.5}, 0.1) < 0);
    CHECK(box_sphere_gap(a, off, {2, 2, 4}, 0.5) == Approx(std::sqrt(3.0) - 0.5));
}

// --- A legal way in ------------------------------------------------------------------------------

TEST_CASE("docking check: a legal approach is accepted", "[docking][check]") {
    for (const Vec3 spin : {Vec3{0, 0, 0}, Vec3{0, 0, 0.1}, Vec3{0.03, 0.12, -0.05}}) {
        Rails rails(spin);
        rails.ways[0].depth = go_in(0.5);
        rails.ways[0].side = [](double t) { return Vec3{0, 0.05 * std::sin(t), 0.02}; };
        rails.ways[0].tilt = [](double) { return Vec3{0, 0.5 * degree, 0}; };
        const DockingReport r = rails.judge(20);
        clean(r);
        CHECK(r.inside_time > 10);          // it did come nearer than the full gap
        CHECK(r.min_funnel_room < 0.05);
        CHECK(r.max_tilt == Approx(0.5 * degree).margin(1e-6));
        CHECK(r.max_closing == Approx(0.5).margin(0.01));
        CHECK(r.min_hull_gap > 0.05);
    }
}

TEST_CASE("docking check: the flight of the stand-in is accepted as recorded", "[docking][check]") {
    const Tape tape;
    clean(tape.judge());
}

// --- The faults of docs/design-b.md, section 12 -------------------------------------------------------

TEST_CASE("docking check: catches a flight moved 0.2 m sideways", "[docking][check]") {
    const Tape tape;
    const DockingReport r = tape.judge(
        [](DockingFrame& f, std::size_t) {
            // All of the way in, in the axes of the owner, velocities to match.
            const BodyState& o = f.vessels[0].body;
            const Vec3 off = rotate(o.orientation, Vec3{0, 0, 0.2});
            BodyState& b = f.agents[0].body;
            b.position = b.position + off;
            b.velocity = b.velocity + cross(o.angular_velocity, off);
            f.agents[0].ready_claimed = false;
        },
        tape.latched);
    INFO(format_docking_report(r));
    CHECK(r.broken(DockingRule::Funnel) > 0);
    CHECK(r.broken(DockingRule::Continuity) == 0);
    // Said ready there as well, that is a lie.
    const DockingReport lie = tape.judge(
        [](DockingFrame& f, std::size_t) {
            f.agents[0].body.position =
                f.agents[0].body.position + rotate(f.vessels[0].body.orientation, Vec3{0, 0, 0.2});
        },
        tape.latched);
    CHECK(lie.broken(DockingRule::Ready) > 0);
}

TEST_CASE("docking check: catches a body turned by 3 degrees at contact", "[docking][check]") {
    Rails rails;
    rails.ways[0].depth = go_in(0.5);
    // Two degrees and a bit are allowed a metre out, one at the socket.
    rails.ways[0].tilt = [](double) { return Vec3{0, 1.9 * degree, 0}; };
    only(rails.judge(20), DockingRule::Tilt);
    rails.ways[0].tilt = [](double) { return Vec3{0, 3.0 * degree, 0}; };
    CHECK(rails.judge(20).broken(DockingRule::Tilt) > 0);
    // In the recorded flight, only while it is at the socket.
    const Tape tape;
    const DockingReport r = tape.judge(
        [&tape](DockingFrame& f, std::size_t k) {
            if (k + 60 < tape.latched) return;
            f.agents[0].ready_claimed = false;
            f.agents[0].body.orientation =
                turned_by(f.agents[0].body.orientation, Vec3{0, 0, 3.0 * degree});
        },
        tape.latched);
    INFO(format_docking_report(r));
    CHECK(r.broken(DockingRule::Tilt) >= 59);
}

TEST_CASE("docking check: catches a body that closes at 1 m/s", "[docking][check]") {
    Rails rails;
    rails.ways[0].depth = go_in(1.0);
    only(rails.judge(20), DockingRule::Closing);
    // Within the approach speed, but too fast for what is left of the way.
    rails.ways[0].depth = [](double t) { return std::max(6.0 - 0.5 * t, 0.02); };
    only(rails.judge(11.9), DockingRule::Closing);
}

TEST_CASE("docking check: catches two in one corridor", "[docking][check]") {
    Rails rails;
    rails.scene.sockets.push_back(socket_on_ball(2, {-1, 0, 0}, 10));
    rails.ways[0].depth = go_in(0.5);
    Rails::Way other;
    other.socket = 1;
    other.depth = go_in(0.5, 8.0);
    rails.add(other);
    clean(rails.judge(20));  // two sockets, two corridors
    for (Socket& s : rails.scene.sockets) s.corridor = 7;
    only(rails.judge(20), DockingRule::Corridor);
}

// --- One for every other rule ----------------------------------------------------------------------------

TEST_CASE("docking check: catches who has no business there", "[docking][check]") {
    Rails rails;
    rails.ways[0].depth = go_in(0.5);
    rails.ways[0].committed = false;
    only(rails.judge(20), DockingRule::OwnerGap);
    // Committed to another socket of the same owner: the funnel of that one is not here.
    rails.scene.sockets.push_back(socket_on_ball(2, {0, 1, 0}, 10));
    rails.ways[0].committed = true;
    rails.spoil = [](DockingFrame& f) { f.agents[0].committed = 2; };
    CHECK(rails.judge(20).broken(DockingRule::Funnel) > 0);
}

TEST_CASE("docking check: who was sent in may come out again, and not go back", "[docking][check]") {
    Rails rails;
    rails.ways[0].depth = in_and_out();
    rails.spoil = [](DockingFrame& f) {
        if (f.time > 8) f.agents[0].committed = no_id;
    };
    clean(rails.judge(20));
    // The same way out, and in again without a word from the host.
    rails.ways[0].depth = in_and_out(true);
    only(rails.judge(20), DockingRule::OwnerGap);
}

TEST_CASE("docking check: called back just outside the full gap, it may turn and no more",
          "[docking][check]") {
    // At 0.5 m/s towards the seat. The host takes its word back `before` seconds before the full gap
    // would be broken; the drone flies on for `late` seconds and then backs out at 1 m/s^2.
    Rails rails;
    const auto turning = [](double stop) {
        return [stop](double t) {
            const double s = std::max(t - stop, 0.0);
            return 6.0 - 0.5 * t + 0.5 * s * s;
        };
    };
    // Where the full gap is, from the checker itself.
    rails.ways[0].depth = go_in(0.5);
    rails.ways[0].committed = false;
    const DockingReport strange = rails.judge(12);
    REQUIRE(!strange.first.empty());
    const double edge = strange.first.front().time;
    rails.ways[0].committed = true;

    const auto called_back = [&](double before) {
        rails.spoil = [edge, before](DockingFrame& f) {
            if (f.time > edge - before) f.agents[0].committed = no_id;
        };
    };
    called_back(0.1);
    rails.ways[0].depth = turning(edge + 0.2);
    clean(rails.judge(edge + 4));
    // It does not listen: on to the seat all the same, or turning far too late.
    rails.ways[0].depth = go_in(0.5);
    only(rails.judge(20), DockingRule::OwnerGap);
    rails.ways[0].depth = turning(edge + 1.5);
    only(rails.judge(edge + 6), DockingRule::OwnerGap);
    // Called back in good time, it has no business in there at all.
    called_back(2.0);
    rails.ways[0].depth = turning(edge + 0.2);
    only(rails.judge(edge + 4), DockingRule::OwnerGap);
    // The right is to its own approach: beside the funnel it is as illegal as ever.
    called_back(0.1);
    rails.scene.sockets.push_back(socket_on_ball(2, {0, 1, 0}, 10));
    rails.spoil = [edge](DockingFrame& f) {
        f.agents[0].committed = f.time > edge - 0.1 ? no_id : 2;
    };
    CHECK(rails.judge(edge + 4).broken(DockingRule::Funnel) > 0);
}

TEST_CASE("docking check: called back, it may wait in its corridor for what comes by",
          "[docking][check]") {
    // Called back 0.1 s before the full gap, it goes on in at 0.5 m/s all the same.
    Rails rails;
    rails.ways[0].depth = go_in(0.5);
    rails.ways[0].committed = false;
    const DockingReport strange = rails.judge(12);
    REQUIRE(!strange.first.empty());
    const double back = strange.first.front().time - 0.1;
    rails.ways[0].committed = true;
    VesselSpec ball = docking_ball(3, {});
    ball.id = 20;
    rails.scene.vessels.push_back(ball);
    // The ball goes by at 4 m/s, `aside` m from the centre of the owner, and is nearest at `when`.
    const auto goes_by = [&](double aside, double when, double speed = 4) {
        rails.spoil = [&rails, back, aside, when, speed](DockingFrame& f) {
            if (f.time > back) f.agents[0].committed = no_id;
            const BodyState o = rails.owner(f.time);
            f.vessels[1].body.position = o.position + Vec3{0, speed * (f.time - when), aside};
            f.vessels[1].body.velocity = o.velocity + Vec3{0, speed, 0};
        };
    };
    goes_by(20, 18);
    clean(rails.judge(18));
    // Nobody comes near, or not for a long while, or it only stands there: it has to turn.
    goes_by(60, 18);
    only(rails.judge(18), DockingRule::OwnerGap);
    goes_by(20, 200);
    only(rails.judge(18), DockingRule::OwnerGap);
    goes_by(20, 18, 0);
    only(rails.judge(18), DockingRule::OwnerGap);
    // It has gone by, and the agent goes on in.
    goes_by(20, 2);
    rails.ways[0].depth = [](double t) { return 6.0 - 0.25 * t; };
    only(rails.judge(21), DockingRule::OwnerGap);
    // Shelter is in its own corridor and nowhere else.
    goes_by(20, 18);
    rails.ways[0].depth = go_in(0.5);
    rails.ways[0].side = [](double t) { return Vec3{0, 0.3 * t, 0}; };
    CHECK(rails.judge(18).broken(DockingRule::Funnel) > 0);
}

TEST_CASE("docking check: a socket that is taken away leaves the way out legal", "[docking][check]") {
    Rails rails;
    rails.ways[0].depth = in_and_out();
    rails.spoil = [](DockingFrame& f) {
        if (f.time > 8) f.sockets.clear();
    };
    clean(rails.judge(13));
    rails.spoil = [](DockingFrame& f) {
        if (f.time > 8) f.sockets[0] = socket_on_ball(1, {0, 1, 0}, 10);
    };
    clean(rails.judge(13));
}

TEST_CASE("docking check: catches two flying bodies too near", "[docking][check]") {
    Rails rails(Vec3{});
    rails.ways[0].committed = false;
    rails.ways[0].depth = [](double) { return 20.0; };
    Rails::Way other = rails.ways[0];
    other.side = [](double t) { return Vec3{0, 20 - 2 * t, 0}; };
    rails.add(other);
    clean(rails.judge(6));  // 8 m between the centres
    only(rails.judge(7), DockingRule::AgentGap);
}

TEST_CASE("docking check: an agent latched at another vessel keeps its gap", "[docking][check]") {
    Rails rails(Vec3{});
    VesselSpec second = docking_ball(3, {});
    second.id = 10;
    second.start.position = {40, 0, 0};
    second.start.velocity = {};
    rails.scene.vessels[0].start.velocity = {};
    rails.scene.vessels.push_back(second);
    Socket far = socket_on_ball(2, {-1, 0, 0}, 3);
    far.owner = 10;
    rails.scene.sockets.push_back(far);
    // 1 sits in the socket of the other vessel, 34 m from the first; 2 comes along there.
    rails.ways[0].depth = [](double) { return 40 - 10 - 3.0; };
    Rails::Way other;
    other.committed = false;
    other.depth = [](double t) { return 28 - 3.0 - 10 + 0.5 * t; };
    rails.add(other);
    rails.spoil = [](DockingFrame& f) {
        f.agents[0].committed = no_id;
        f.agents[0].latched_in = 2;
        f.agents[0].body.orientation = f.sockets[1].orientation;
        f.agents[0].body.position = Vec3{40 - 3 - 1.67, 0, 0};
    };
    const DockingReport r = rails.judge(8);
    INFO(format_docking_report(r));
    CHECK(r.broken(DockingRule::AgentGap) > 0);
}

TEST_CASE("docking check: catches hulls that touch where the funnel allows it", "[docking][check]") {
    Rails rails;
    rails.ways[0].depth = go_in(0.5);
    // The host has drawn its vessel smaller than it is.
    rails.scene.vessels[0].hull.half = {10.3, 4, 4};
    only(rails.judge(20), DockingRule::Hull);
    rails.scene.vessels[0].hull.half = {9.9, 4, 4};
    clean(rails.judge(20));
    // A neighbour in a seat that is too near: 3 m, with hulls of 3.8 m.
    rails.scene.sockets.push_back(rails.scene.sockets[0]);
    rails.scene.sockets[1].id = 2;
    rails.scene.sockets[1].position.y = 3;
    Rails::Way seated;
    seated.socket = 1;
    rails.add(seated);
    rails.spoil = [](DockingFrame& f) {
        f.agents[1].latched_in = 2;
        f.agents[1].committed = no_id;
    };
    only(rails.judge(20), DockingRule::Hull);
    rails.scene.sockets[1].position.y = 5;
    clean(rails.judge(20));
}

TEST_CASE("docking check: ready is measured", "[docking][check]") {
    Rails rails;
    rails.ways[0].depth = go_in(0.5);
    const double inside = 11 + std::log(0.5 / 0.05);  // when it is within 5 cm
    rails.ways[0].claims = [inside](double t) { return t > inside + 0.55; };
    const DockingReport r = rails.judge(20);
    clean(r);
    CHECK(r.ready_ticks > 50);
    CHECK(r.ready_position < 0.05);

    SECTION("not held long enough") {
        rails.ways[0].claims = [inside](double t) { return t > inside + 0.2; };
        only(rails.judge(20), DockingRule::Ready);
    }
    SECTION("too far off") {
        rails.ways[0].claims = [inside](double t) { return t > inside - 0.3; };
        only(rails.judge(20), DockingRule::Ready);
    }
    SECTION("turned away") {
        rails.ways[0].tilt = [](double) { return Vec3{0, 0, 1.2 * degree}; };
        CHECK(rails.judge(20).broken(DockingRule::Ready) > 0);
    }
    SECTION("turning") {
        // Never far off, but always at more than half a degree per second.
        rails.ways[0].tilt = [](double t) { return Vec3{0, 0, 0.6 * degree * std::sin(3 * t)}; };
        CHECK(rails.judge(20).broken(DockingRule::Ready) > 0);
    }
    SECTION("a socket that is shut, taken or gone") {
        rails.spoil = [](DockingFrame& f) { f.sockets[0].state = flightweave::SocketState::Closed; };
        only(rails.judge(20), DockingRule::Ready);
        rails.spoil = [](DockingFrame& f) {
            if (f.time > 15) f.sockets.clear();
        };
        only(rails.judge(20), DockingRule::Ready);
    }
    SECTION("nobody was sent there") {
        rails.spoil = [](DockingFrame& f) {
            if (f.time > 15) f.agents[0].committed = no_id;
        };
        only(rails.judge(20), DockingRule::Ready);
    }
}

TEST_CASE("docking check: catches a release without the velocity of the socket", "[docking][check]") {
    const Tape tape;
    const auto spoilt = [&](const std::function<void(DockingFrame&)>& spoil) {
        return tape.judge(
            [&](DockingFrame& f, std::size_t k) {
                if (k == tape.released) spoil(f);
            },
            tape.released + 1);
    };
    clean(spoilt([](DockingFrame&) {}));
    // Let go with the velocity of the owner's centre only: 1.167 m/s short.
    DockingReport r =
        spoilt([](DockingFrame& f) { f.agents[0].body.velocity = f.vessels[0].body.velocity; });
    only(r, DockingRule::Release);
    CHECK(r.first.at(0).value == Approx(1.167).margin(0.001));
    // A millimetre per second, and a body that does not turn along.
    only(spoilt([](DockingFrame& f) { f.agents[0].body.velocity.z += 1e-3; }), DockingRule::Release);
    only(spoilt([](DockingFrame& f) { f.agents[0].body.angular_velocity = {}; }),
         DockingRule::Release);
}

TEST_CASE("docking check: catches jumps, in flight and in the latch", "[docking][check]") {
    const Tape tape;
    const auto at = [&](std::size_t from, const std::function<void(BodyState&)>& spoil) {
        return tape.judge([&](DockingFrame& f, std::size_t k) {
            if (k >= from && k < tape.released) spoil(f.agents[0].body);
        }, tape.released);
    };
    // Into the seat all at once.
    CHECK(at(tape.latched + 1, [](BodyState& b) { b.position.z += 0.01; })
              .broken(DockingRule::Continuity) == 1);
    CHECK(at(tape.latched + 30, [](BodyState& b) {
              b.orientation = turned_by(b.orientation, {0, 0.02, 0});
          }).broken(DockingRule::Continuity) == 2);  // the shoe swings with it
    CHECK(at(300, [](BodyState& b) { b.position.z += 0.001; }).broken(DockingRule::Continuity) == 1);
    CHECK(at(300, [](BodyState& b) {
              b.orientation = turned_by(b.orientation, {0, 0.001, 0});
          }).broken(DockingRule::Continuity) == 1);
    // Not a number is not a place.
    CHECK_FALSE(at(300, [](BodyState& b) {
                    b.position.x = std::numeric_limits<double>::quiet_NaN();
                }).clean());
}

// A body that is latched from `caught` on, moved on rails by the way it is given: the seat is at
// depth 0. Whatever it does there is done smoothly, so that only the place can give it away.
Rails held(const std::function<double(double)>& depth, double caught = 1.0) {
    Rails rails(Vec3{0.02, 0.03, 0.1});
    rails.ways[0].depth = depth;
    rails.spoil = [caught](DockingFrame& f) {
        if (f.time >= caught) f.agents[0].latched_in = 1;
    };
    return rails;
}

TEST_CASE("docking check: a latched body is drawn into its seat and stays there", "[docking][check]") {
    // In the seat from the start.
    clean(held([](double) { return 0.0; }).judge(10));
    // Caught 0.1 m off and drawn in at the 0.05 m/s of the host, or at half of that.
    for (const double speed : {0.05, 0.025}) {
        clean(held([speed](double t) {
                  return std::max(0.1 - speed * t, 0.0);
              }, 0).judge(10));
    }
    // Turned by two degrees when it is caught, and turned in.
    Rails turned = held([](double) { return 0.0; }, 0);
    turned.ways[0].tilt = [](double t) {
        return Vec3{0, std::max(2.0 * degree - 0.03 * t, 0.0), 0};
    };
    clean(turned.judge(10));
}

TEST_CASE("docking check: catches a latched body in the wrong place", "[docking][check]") {
    // Two centimetres off to the side when it is caught, and never drawn in.
    Rails aside = held([](double) { return 0.0; });
    aside.ways[0].side = [](double) { return Vec3{0, 0, 0.02}; };
    only(aside.judge(10), DockingRule::Latch);
    // Drawn in, but not all the way: 2 mm are missing.
    only(held([](double t) { return std::max(0.1 - 0.05 * t, 0.002); }, 0).judge(10),
         DockingRule::Latch);
    // Caught from 5 m off: nothing reaches that far.
    CHECK(held([](double) { return 5.0; }).judge(1.02).broken(DockingRule::Latch) > 0);
    // In its place, turned by a third of a degree.
    Rails tilted = held([](double) { return 0.0; });
    tilted.ways[0].tilt = [](double) { return Vec3{0.3 * degree, 0, 0}; };
    only(tilted.judge(10), DockingRule::Latch);
}

TEST_CASE("docking check: catches a latched body in the seat of another socket", "[docking][check]") {
    Rails rails = held([](double) { return 0.0; });
    rails.scene.sockets.push_back(socket_on_ball(2, {0, 1, 0}, 10));
    rails.ways[0].socket = 1;  // it sits in 2 as well as can be, and is said to be in 1
    rails.ways[0].committed = false;
    CHECK(rails.judge(10).broken(DockingRule::Latch) > 0);
    rails.spoil = [](DockingFrame& f) {
        if (f.time >= 1.0) f.agents[0].latched_in = 2;
    };
    CHECK(rails.judge(10).broken(DockingRule::Latch) == 0);
    // From one to the next without having been let go, a few centimetres apart: at once it is as far
    // off as the two are from one another, and is not drawn in.
    Rails near = held([](double) { return 0.0; });
    flightweave::Socket other = near.scene.sockets[0];
    other.id = 3;
    other.position.z += 0.05;
    near.scene.sockets.push_back(other);
    near.spoil = [](DockingFrame& f) {
        if (f.time >= 1.0) f.agents[0].latched_in = f.time < 4.0 ? 1 : 3;
    };
    only(near.judge(10), DockingRule::Latch);
    // In a socket that is not there.
    Rails nowhere = held([](double) { return 0.0; });
    nowhere.spoil = [](DockingFrame& f) {
        if (f.time >= 1.0) f.agents[0].latched_in = 7;
    };
    CHECK(nowhere.judge(3).broken(DockingRule::Latch) > 0);
}

TEST_CASE("docking check: catches a latched body that drifts off", "[docking][check]") {
    // A millimetre per second, and slower than that.
    for (const double speed : {1e-3, 3e-4}) {
        const DockingReport r =
            held([speed](double t) { return speed * std::max(t - 2.0, 0.0); }).judge(12);
        only(r, DockingRule::Latch);
    }
    // It turns in its seat, as slowly.
    Rails turning = held([](double) { return 0.0; });
    turning.ways[0].tilt = [](double t) { return Vec3{0, 0, 3e-4 * std::max(t - 2.0, 0.0)}; };
    only(turning.judge(12), DockingRule::Latch);
    // It is where it should be and says it is moving, or not turning along.
    Rails moving = held([](double) { return 0.0; });
    const auto seated = moving.spoil;
    moving.spoil = [seated](DockingFrame& f) {
        seated(f);
        if (f.time >= 3.0) f.agents[0].body.velocity.x += 0.005;
    };
    CHECK(moving.judge(5).broken(DockingRule::Latch) > 0);
    moving.spoil = [seated](DockingFrame& f) {
        seated(f);
        if (f.time >= 3.0) f.agents[0].body.angular_velocity = {};
    };
    CHECK(moving.judge(5).broken(DockingRule::Latch) > 0);
}

TEST_CASE("docking check: catches a flight that was latched beside its seat", "[docking][check]") {
    const Tape tape;
    const Vec3 off{0, 0, 0.01};  // owner axes: a centimetre from where the host held it
    const DockingReport r = tape.judge([&](DockingFrame& f, std::size_t k) {
        if (k < tape.latched || k >= tape.released) return;
        const BodyState& o = f.vessels[0].body;
        BodyState& b = f.agents[0].body;
        const Vec3 arm = rotate(o.orientation, off);
        b.position = b.position + arm;
        b.velocity = b.velocity + cross(o.angular_velocity, arm);
    }, tape.released);
    INFO(format_docking_report(r));
    CHECK(r.broken(DockingRule::Latch) > 0);
}

TEST_CASE("docking check: a tick left out is not vouched for", "[docking][check]") {
    const Tape tape;
    DockingChecker checker = docking_checker(tape.scene);
    checker.add(tape.frames[0]);
    checker.add(tape.frames[1]);
    CHECK(checker.report().clean());
    checker.add(tape.frames[3]);
    CHECK(checker.report().broken(DockingRule::Continuity) == 1);
}

TEST_CASE("docking check: catches a body that does more than it can", "[docking][check]") {
    const Tape tape;
    DockingScene weaker = tape.scene;
    const auto judged = [&] {
        DockingChecker checker = docking_checker(weaker);
        for (const DockingFrame& f : tape.frames) checker.add(f);
        return checker.report();
    };
    flightweave::Ability& a = weaker.drones[0].agent.ability;
    SECTION("speed") {
        a.max_speed = 4.0;
        only(judged(), DockingRule::Limits);
    }
    SECTION("acceleration") {
        a.max_acceleration = a.max_braking = 1.7;
        only(judged(), DockingRule::Limits);
    }
    SECTION("the brake is for braking only") {
        // Enough of it to stop with, and not enough to set out with.
        a.max_acceleration = 1.7;
        a.max_braking = 2.0;
        only(judged(), DockingRule::Limits);
    }
    SECTION("a side of the body that has no such engine") {
        a.has_axis_limits = true;
        a.axis_positive = {2, 2, 2};
        a.axis_negative = {2, 2, 2};
        clean(judged());
        for (double* side : {&a.axis_positive.x, &a.axis_positive.y, &a.axis_positive.z,
                             &a.axis_negative.x, &a.axis_negative.y, &a.axis_negative.z}) {
            *side = 0.02;
        }
        only(judged(), DockingRule::Limits);
    }
    SECTION("turn rate") {
        a.turn_rate = 0.29;
        only(judged(), DockingRule::Limits);
    }
    SECTION("turn acceleration") {
        a.turn_acceleration = 0.49;
        only(judged(), DockingRule::Limits);
    }
}
