// Module "socket": where a socket, a seat and a shoe are. The expected values are worked out here
// from the definitions in socket.h, with sines and cosines, not with the module's own helpers.
#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>

#include "retreat_truth.h"
#include "socket.h"

namespace {

using namespace flightweave;
using namespace flightweave::detail;
using Catch::Approx;
using retreat_truth::Random;
using retreat_truth::rotation;

void check_vec(Vec3 a, Vec3 b, double tolerance = 1e-12) {
    CHECK(a.x == Approx(b.x).margin(tolerance));
    CHECK(a.y == Approx(b.y).margin(tolerance));
    CHECK(a.z == Approx(b.z).margin(tolerance));
}

Quat negated(Quat q) {
    return {-q.w, -q.x, -q.y, -q.z};
}

Socket some_socket() {
    Socket s;
    s.id = 4;
    s.owner = 9;
    s.position = {10, 1, -2};
    s.axis = {0.6, 0.8, 0};
    s.orientation = rotation({0.3, -0.4, 1.1});
    s.funnel_radius = 0.3;
    s.funnel_slope = 0.2;
    s.capture.position = 0.1;
    s.capture.angle = 0.05;
    return s;
}

DockMemory entered(const Socket& s) {
    DockMemory m;
    m.socket = s.id;
    m.owner = s.owner;
    m.position = s.position;
    m.axis = s.axis;
    m.orientation = s.orientation;
    m.funnel_radius = s.funnel_radius;
    m.funnel_slope = s.funnel_slope;
    m.funnel_depth = s.capture.position;
    return m;
}

}  // namespace

TEST_CASE("socket: an owner is carried on at constant velocity and spin", "[socket]") {
    RigidState owner;
    owner.position = {1, 2, 3};
    owner.velocity = {4, -5, 6};
    owner.orientation = rotation({0.2, 0.1, -0.7});
    owner.angular_velocity = {0.05, -0.2, 0.15};
    const RigidState later = advance_rigid(owner, 3.0);
    check_vec(later.position, {13, -13, 21});
    CHECK(later.velocity == owner.velocity);
    CHECK(later.angular_velocity == owner.angular_velocity);
    const Vec3 mark{1, 2, 3};
    const Quat truth = rotation(owner.angular_velocity * 3.0) * owner.orientation;
    check_vec(rotate(later.orientation, mark), rotate(truth, mark), 1e-3);
}

TEST_CASE("socket: a contact's attitude is as old as its position was", "[socket]") {
    Contact c;
    c.orientation = rotation({0, 0, 0.4});
    c.angular_velocity = {0, 0, 0.5};
    c.age = 0.2;
    ContactView view;
    view.in = &c;
    view.position = {7, 8, 9};  // advanced by the caller
    view.velocity = {1, 0, 0};
    const RigidState owner = owner_state(view);
    CHECK(owner.position == view.position);
    CHECK(owner.velocity == view.velocity);
    check_vec(rotate(owner.orientation, {1, 0, 0}), {std::cos(0.5), std::sin(0.5), 0}, 1e-4);
}

TEST_CASE("socket: the shape of a socket and of the one remembered are the same", "[socket]") {
    const Socket s = some_socket();
    const SocketShape a = shape_of_socket(s);
    const SocketShape b = shape_of_memory(entered(s));
    for (const SocketShape& shape : {a, b}) {
        CHECK(shape.position == s.position);
        CHECK(shape.axis == s.axis);
        CHECK(shape.orientation == s.orientation);
        CHECK(shape.funnel_radius == s.funnel_radius);
        CHECK(shape.funnel_slope == s.funnel_slope);
        CHECK(shape.funnel_depth == s.capture.position);
    }
}

TEST_CASE("socket: has it moved since the entry", "[socket]") {
    const Socket s = some_socket();
    const DockMemory m = entered(s);
    CHECK_FALSE(has_moved(m, s));

    Socket t = s;
    t.orientation = negated(s.orientation);  // the same attitude
    CHECK_FALSE(has_moved(m, t));

    t = s;
    t.owner = 10;
    CHECK(has_moved(m, t));

    t = s;
    t.position.y += 0.0009;  // a hundredth of the tolerance is 0.001
    CHECK_FALSE(has_moved(m, t));
    t.position.y += 0.0002;
    CHECK(has_moved(m, t));

    t = s;
    const Vec3 across{-0.8, 0.6, 0};
    t.axis = s.axis + across * 0.0004;  // rad; the limit is 0.0005
    CHECK_FALSE(has_moved(m, t));
    t.axis = s.axis + across * 0.0006;
    CHECK(has_moved(m, t));

    t = s;
    t.orientation = rotation({0, 0.0004, 0}) * s.orientation;
    CHECK_FALSE(has_moved(m, t));
    t.orientation = rotation({0, 0.0006, 0}) * s.orientation;
    CHECK(has_moved(m, t));
    t.orientation = negated(t.orientation);
    CHECK(has_moved(m, t));
}

TEST_CASE("socket: the depth at a distance from the centre", "[socket]") {
    Random random(5);
    for (int k = 0; k < 200; ++k) {
        SocketShape shape;
        shape.axis = random.direction();
        const Vec3 seat = shape.axis * random.in(1, 10) + random.direction();
        const double distance = length(seat) + random.in(0, 20);
        const double depth = depth_at_distance(shape, seat, distance);
        CHECK(depth >= 0);
        CHECK(length(seat + shape.axis * depth) == Approx(distance));
    }
    SocketShape shape;
    shape.axis = {1, 0, 0};
    CHECK(depth_at_distance(shape, {5, 0, 0}, 4) == 0);   // it is farther out than that already
    CHECK(depth_at_distance(shape, {-3, 5, 0}, 4) == 0);  // the axis never comes that close
}

TEST_CASE("socket: a docked agent has its shoe in the socket", "[socket]") {
    Random random(11);
    for (int k = 0; k < 100; ++k) {
        const Socket s = some_socket();
        const SocketShape shape = shape_of_socket(s);
        RigidState owner;
        owner.position = random.direction() * 500.0;
        owner.velocity = random.direction() * 10.0;
        owner.orientation = rotation(random.direction() * 2.0);
        owner.angular_velocity = random.direction() * 0.2;
        const Vec3 point = random.direction() * 2.0;
        const double depth = random.in(-0.05, 5);
        const Vec3 aside = cross(shape.axis, random.direction()) * 0.3;

        Agent a;
        a.control_point = point;
        a.orientation = owner.orientation * shape.orientation;
        a.angular_velocity = owner.angular_velocity;
        AgentView view;
        view.in = &a;
        const Vec3 r = rotate(owner.orientation,
                              seat_origin(shape, point) + shape.axis * depth + aside);
        view.position = owner.position + r;
        view.velocity = owner.velocity + cross(owner.angular_velocity, r);
        ShoeState shoe = shoe_state(view, owner, shape);
        CHECK(shoe.depth == Approx(depth).margin(1e-9));
        CHECK(shoe.side == Approx(length(aside)).margin(1e-9));
        CHECK(shoe.distance == Approx(std::hypot(depth, length(aside))).margin(1e-9));
        CHECK(shoe.closing == Approx(0).margin(1e-9));
        CHECK(shoe.angle_error == Approx(0).margin(1e-7));
        CHECK(shoe.rate_error == Approx(0).margin(1e-12));
        // It turns with the owner, the socket itself is elsewhere: |w x e|.
        const Vec3 error = rotate(owner.orientation, shape.axis * depth + aside);
        CHECK(shoe.speed_error ==
              Approx(length(cross(owner.angular_velocity, error))).margin(1e-9));

        // Closing, turned by a known angle, turning by itself.
        const Vec3 out = rotate(owner.orientation, shape.axis);
        view.velocity = view.velocity - out * 0.4;
        const double angle = random.in(0, 0.2);
        const Vec3 about = random.direction();
        a.orientation = rotation(about * angle) * a.orientation;
        if (k % 2 == 0) {
            a.orientation = negated(a.orientation);
        }
        shoe = shoe_state(view, owner, shape);
        CHECK(shoe.angle_error == Approx(angle).margin(1e-8));
        a.orientation = owner.orientation * shape.orientation;
        shoe = shoe_state(view, owner, shape);
        CHECK(shoe.closing == Approx(0.4).margin(1e-9));
        const Vec3 extra = random.direction() * 0.1;
        a.angular_velocity = owner.angular_velocity + extra;
        shoe = shoe_state(view, owner, shape);
        CHECK(shoe.rate_error == Approx(0.1));
        CHECK(shoe.closing ==
              Approx(0.4 - dot(cross(extra, rotate(a.orientation, point)), out)).margin(1e-9));
    }
}

TEST_CASE("socket: a large attitude error is never reported as a small one", "[socket]") {
    const SocketShape shape;
    const RigidState owner;
    Agent a;
    AgentView view;
    view.in = &a;
    double last = 0;
    for (double angle = 0; angle < 3.14; angle += 0.01) {
        a.orientation = rotation({0, angle, 0});
        const double error = shoe_state(view, owner, shape).angle_error;
        CHECK(error >= (angle < 1.05 ? angle - 2e-3 : 1.05));
        CHECK(error >= last - 1e-2);
        last = error;
    }
    a.orientation = rotation({0, 0, 3.14159265358979});
    CHECK(shoe_state(view, owner, shape).angle_error >= 1.05);
    a.orientation.x = std::numeric_limits<double>::quiet_NaN();
    CHECK(shoe_state(view, owner, shape).angle_error >= 1.05);
}

TEST_CASE("socket: tolerances, funnel and envelope", "[socket]") {
    CaptureTolerance capture;
    ShoeState shoe;
    shoe.distance = capture.position;
    shoe.speed_error = capture.speed;
    shoe.angle_error = capture.angle;
    shoe.rate_error = capture.rate;
    CHECK(in_tolerance(shoe, capture));
    for (double ShoeState::* part : {&ShoeState::distance, &ShoeState::speed_error,
                                     &ShoeState::angle_error, &ShoeState::rate_error}) {
        ShoeState worse = shoe;
        worse.*part *= 1.001;
        CHECK_FALSE(in_tolerance(worse, capture));
    }

    SocketShape shape;
    shape.funnel_radius = 0.3;
    shape.funnel_slope = 0.2;
    shape.funnel_depth = 0.1;
    CHECK(funnel_room(shape, 2.0, 0.1) == Approx(0.6));
    CHECK(funnel_room(shape, 0.0, 0.25) == Approx(0.05));
    CHECK(funnel_room(shape, -0.05, 0.0) == Approx(0.05));
    CHECK(funnel_room(shape, -0.05, 0.28) == Approx(0.02));  // no narrower behind the socket
    CHECK(funnel_room(shape, -0.2, 0.0) == Approx(-0.1));

    CHECK(attitude_envelope(0.05, -1) == Approx(0.05));
    CHECK(attitude_envelope(0.05, 0.5) == Approx(0.075));
    CHECK(attitude_envelope(0.05, 7) == Approx(0.1));
}
