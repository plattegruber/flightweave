// The boundary between Unreal's numbers and flightweave's: scale, quaternion order, the frame,
// and the claim FlightweaveUnits.h rests on, that copying components commutes with every
// operation either side performs.
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>

#include "FlightweaveUnits.h"
#include "flightweave/snapshot.h"
#include "fake_unreal.h"

using namespace flightweave;
using namespace flightweave_unreal;
using fake::FQuat;
using fake::FQuat4f;
using fake::FVector;
using fake::FVector3f;

namespace {

bool close(Vec3 a, Vec3 b, double tolerance = 1e-12) { return length(a - b) <= tolerance; }
bool close(const Quat& a, const Quat& b, double tolerance = 1e-12) {
    return std::sqrt(norm_squared(Quat{a.w - b.w, a.x - b.x, a.y - b.y, a.z - b.z})) <= tolerance;
}

// A small deterministic stream of awkward numbers; no library generator, so every platform
// tests the same values.
struct Numbers {
    std::uint64_t state = 0x9E3779B97F4A7C15ULL;
    double next() {  // in (-1, 1)
        state = state * 6364136223846793005ULL + 1442695040888963407ULL;
        return static_cast<double>(static_cast<std::int64_t>(state >> 11) - (1LL << 52)) /
               static_cast<double>(1LL << 52);
    }
    FVector vector(double scale) { return FVector(next() * scale, next() * scale, next() * scale); }
    FQuat rotation() {
        const double x = next(), y = next(), z = next(), w = next();
        const double n = std::sqrt(x * x + y * y + z * z + w * w);
        return FQuat(x / n, y / n, z / n, w / n);
    }
};

const double quarter = 0.70710678118654752440;  // sin and cos of 45 degrees

}  // namespace

TEST_CASE("Centimetres become metres and come back") {
    CHECK(close(metres(FVector(100, 250, -1)), {1, 2.5, -0.01}));
    const FVector back = centimetres<FVector>({1, 2.5, -0.01});
    CHECK(close(plain(back), {100, 250, -1}));
    CHECK(metres(250.0) == 2.5);
    CHECK(centimetres(2.5) == 250.0);
    CHECK(close(plain(FVector(1, 2, 3)), {1, 2, 3}));
    CHECK(close(plain(plain<FVector>({1, 2, 3})), {1, 2, 3}));
}

TEST_CASE("A vector survives the round trip, in double and in single precision") {
    Numbers numbers;
    for (int i = 0; i < 200; ++i) {
        const FVector v = numbers.vector(1e7);  // up to 100 km from the origin, in cm
        const FVector back = centimetres<FVector>(metres(v));
        // Dividing and multiplying by 100 may cost one rounding each: a relative 2^-52 or so.
        CHECK(close(plain(back), plain(v), 1e-8));  // cm, at 1e7 cm

        const FVector3f f(v.X, v.Y, v.Z);
        const FVector3f f_back = centimetres<FVector3f>(metres(f));
        // The detour through double is far finer than a float: the same float comes back.
        CHECK(f_back.X == f.X);
        CHECK(f_back.Y == f.Y);
        CHECK(f_back.Z == f.Z);
    }
}

TEST_CASE("Quaternions change the order of their numbers and nothing else") {
    const double n = std::sqrt(30.0);
    const Quat q = rotation(FQuat(1 / n, 2 / n, 3 / n, 4 / n));  // X, Y, Z, W
    CHECK(close(q, {4 / n, 1 / n, 2 / n, 3 / n}));               // w, x, y, z
    const FQuat back = unreal_rotation<FQuat>(q);
    CHECK(back.X == q.x);
    CHECK(back.Y == q.y);
    CHECK(back.Z == q.z);
    CHECK(back.W == q.w);

    Numbers numbers;
    for (int i = 0; i < 200; ++i) {
        const FQuat r = numbers.rotation();
        const FQuat again = unreal_rotation<FQuat>(rotation(r));
        CHECK(close(rotation(again), rotation(r)));
        CHECK(close(Quat{again.W, again.X, again.Y, again.Z}, Quat{r.W, r.X, r.Y, r.Z}));
    }
}

TEST_CASE("A single-precision rotation arrives at unit length") {
    Numbers numbers;
    for (int i = 0; i < 200; ++i) {
        const FQuat r = numbers.rotation();
        // As Chaos stores it, and then a little worse.
        const FQuat4f stored(r.X * 1.0001, r.Y * 1.0001, r.Z * 1.0001, r.W * 1.0001);
        const Quat q = rotation(stored);
        CHECK(is_unit(q, 1e-12));
        CHECK(close(q, rotation(r), 1e-6));
    }
    // Nothing is invented for a rotation that is not one: validation must see it.
    CHECK(!is_unit(rotation(FQuat(0, 0, 0, 0))));
}

TEST_CASE("The identity rotation is the identity rotation") {
    CHECK(rotation(FQuat()) == Quat{});
    const FQuat identity = unreal_rotation<FQuat>(Quat{});
    CHECK(identity.W == 1);
    CHECK(identity.X == 0);
    CHECK(identity.Y == 0);
    CHECK(identity.Z == 0);
}

// --- Handedness -------------------------------------------------------------------------

TEST_CASE("Cross products commute with the conversion") {
    Numbers numbers;
    for (int i = 0; i < 200; ++i) {
        const FVector a = numbers.vector(10), b = numbers.vector(10);
        CHECK(close(plain(a ^ b), cross(plain(a), plain(b))));
        // With lengths: cm x cm is cm^2, so the scale applies twice.
        CHECK(close(plain(a ^ b) * (1.0 / (cm_per_m * cm_per_m)), cross(metres(a), metres(b))));
    }
    // The axes themselves: X x Y = Z on both sides.
    CHECK(close(plain(FVector(1, 0, 0) ^ FVector(0, 1, 0)), {0, 0, 1}));
    CHECK(cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}) == Vec3{0, 0, 1});
}

TEST_CASE("Composing rotations commutes with the conversion, in the same order") {
    Numbers numbers;
    for (int i = 0; i < 200; ++i) {
        const FQuat a = numbers.rotation(), b = numbers.rotation();
        CHECK(close(rotation(a * b), rotation(a) * rotation(b)));
        // And "a * b applies b first" means the same thing on both sides.
        const FVector v = numbers.vector(10);
        const FVector unreal_way = a.RotateVector(b.RotateVector(v));
        CHECK(close(plain((a * b).RotateVector(v)), plain(unreal_way), 1e-11));
        CHECK(close(rotate(rotation(a) * rotation(b), plain(v)), plain(unreal_way), 1e-11));
    }
}

TEST_CASE("A rotated vector converts to the rotation of the converted vector") {
    Numbers numbers;
    for (int i = 0; i < 200; ++i) {
        const FQuat q = numbers.rotation();
        const FVector v = numbers.vector(1000);  // cm
        CHECK(close(metres(q.RotateVector(v)), rotate(rotation(q), metres(v)), 1e-11));
        // And back: rotating in flightweave, then converting, is rotating in Unreal.
        const Vec3 m = metres(v);
        CHECK(close(plain(centimetres<FVector>(rotate(rotation(q), m))),
                    plain(q.RotateVector(v)), 1e-9));
    }
}

TEST_CASE("A quarter turn about Z takes X to Y on both sides") {
    // In Unreal this is a yaw of +90 degrees: forward (X) swings to the right (Y). Drawn with
    // right-handed axes the same numbers swing X to Y counter-clockwise seen from +Z. The
    // picture differs, the numbers do not, and only the numbers cross the boundary.
    const FQuat turn(0, 0, quarter, quarter);
    CHECK(close(plain(turn.RotateVector(FVector(1, 0, 0))), {0, 1, 0}));
    CHECK(close(rotate(rotation(turn), Vec3{1, 0, 0}), {0, 1, 0}));
    CHECK(close(rotation(turn), {quarter, 0, 0, quarter}));
}

TEST_CASE("Angular velocity carries over: the velocity of a point is the same point's velocity") {
    Numbers numbers;
    for (int i = 0; i < 200; ++i) {
        const FVector location = numbers.vector(1e5), linear = numbers.vector(3000);
        const FVector spin = numbers.vector(4);      // rad/s, world axes
        const FVector offset = numbers.vector(500);  // cm, body axes
        const FQuat q = numbers.rotation();

        // Chaos: position and velocity of a point fixed to the body.
        const FVector arm = q.RotateVector(offset);
        const FVector point = location + arm;
        const FVector point_speed = linear + (spin ^ arm);

        const Quat r = rotation(q);
        CHECK(close(point_position(metres(location), r, metres(offset)), metres(point), 1e-9));
        CHECK(close(point_velocity(metres(linear), r, plain(spin), metres(offset)),
                    metres(point_speed), 1e-10));

        const FVector spin_back = plain<FVector>(plain(spin));
        CHECK(spin_back.X == spin.X);
        CHECK(spin_back.Y == spin.Y);
        CHECK(spin_back.Z == spin.Z);
    }
    // Spinning about +Z, a point on +X moves along +Y, on both sides.
    CHECK(close(plain(FVector(0, 0, 1) ^ FVector(1, 0, 0)), {0, 1, 0}));
    CHECK(close(point_velocity({}, Quat{}, {0, 0, 1}, {1, 0, 0}), {0, 1, 0}));
}

TEST_CASE("Flipping an axis at the boundary would not commute, so none is flipped") {
    // The tempting "left-handed to right-handed" conversion negates Y. It turns a cross
    // product into its opposite: the tests above would fail for it. This is that failure,
    // kept as a test so that nobody adds the flip later without seeing what it breaks.
    const auto flipped = [](const FVector& v) { return Vec3{v.X, -v.Y, v.Z}; };
    Numbers numbers;
    for (int i = 0; i < 20; ++i) {
        const FVector a = numbers.vector(10), b = numbers.vector(10);
        const Vec3 converted_product = flipped(a ^ b);
        const Vec3 product_of_converted = cross(flipped(a), flipped(b));
        CHECK(close(converted_product, -product_of_converted, 1e-11));
        CHECK(!close(converted_product, product_of_converted, 1e-3));
    }
}

// --- The reference frame and rebasing ----------------------------------------------------

TEST_CASE("Positions and velocities are relative to the frame, and come back") {
    const WorldFrame frame{{1000, -2000, 50}, {30, 0, -4}, 7};
    const FVector location(100000 + 150, -200000 + 250, 5000 - 100);  // cm
    const FVector speed(3000 + 500, 0, -400 + 20);                    // cm/s
    CHECK(close(position(frame, location), {1.5, 2.5, -1}, 1e-9));
    CHECK(close(velocity(frame, speed), {5, 0, 0.2}, 1e-12));
    CHECK(close(plain(unreal_position<FVector>(frame, position(frame, location))),
                plain(location), 1e-8));
    CHECK(close(plain(unreal_velocity<FVector>(frame, velocity(frame, speed))), plain(speed),
                1e-10));
}

TEST_CASE("set_pose fills an agent, a contact and a group frame alike") {
    const WorldFrame frame{{10, 0, 0}, {1, 0, 0}, 0};
    const FVector location(1500, 200, -300), speed(250, 0, 0), spin(0, 0, 0.5);
    const FQuat4f turn(0, 0, quarter, quarter);

    Agent agent;
    set_pose(agent, frame, location, speed, turn, spin);
    CHECK(close(agent.position, {5, 2, -3}));
    CHECK(close(agent.velocity, {1.5, 0, 0}));
    CHECK(is_unit(agent.orientation, 1e-12));
    CHECK(close(agent.orientation, {quarter, 0, 0, quarter}, 1e-7));
    CHECK(close(agent.angular_velocity, {0, 0, 0.5}));

    Contact contact;
    set_pose(contact, frame, location, speed, turn, spin);
    CHECK(contact.position == agent.position);
    CHECK(contact.velocity == agent.velocity);
    CHECK(contact.orientation == agent.orientation);
    CHECK(contact.angular_velocity == agent.angular_velocity);

    flightweave::Frame track;
    set_pose(track, frame, location, speed, turn, spin);
    CHECK(track.position == agent.position);
    CHECK(track.velocity == agent.velocity);
}

TEST_CASE("A moving frame is advanced, not rebased") {
    WorldFrame frame{{0, 0, 0}, {2, 0, 0}, 3};
    const FVector location(1000, 0, 0);  // cm; a body at rest in the world
    CHECK(close(position(frame, location), {10, 0, 0}));
    frame = advance(frame, 1.5);
    CHECK(frame.revision == 3);
    CHECK(close(frame.origin, {3, 0, 0}));
    // The frame moved 3 m towards the body, which is at -2 m/s in it.
    CHECK(close(position(frame, location), {7, 0, 0}));
    CHECK(close(velocity(frame, FVector(0, 0, 0)), {-2, 0, 0}));
}

TEST_CASE("Rebasing gives the shift that flightweave's rebase() expects") {
    WorldFrame frame{{100, 200, 300}, {1, 2, 3}, 4};
    Numbers numbers;
    const FVector location = numbers.vector(1e6), speed = numbers.vector(1e4);
    const Vec3 old_position = position(frame, location);
    const Vec3 old_velocity = velocity(frame, speed);

    const FrameShift shift = rebased(frame, {5100, 200, -700}, {0, 2, 13});
    CHECK(shift.new_revision == 5);
    CHECK(frame.revision == 5);
    CHECK(frame.origin == Vec3{5100, 200, -700});
    CHECK(frame.velocity == Vec3{0, 2, 13});
    CHECK(shift.translation == Vec3{5000, 0, -1000});
    CHECK(shift.velocity == Vec3{-1, 0, 10});

    // memory.h: new_position = old_position - translation, new_velocity = old_velocity -
    // velocity. What the boundary now produces for the same body must be exactly that.
    CHECK(close(position(frame, location), old_position - shift.translation, 1e-9));
    CHECK(close(velocity(frame, speed), old_velocity - shift.velocity, 1e-10));

    // And a position flightweave held before the rebase, moved by the shift, still converts
    // to the same place in the Unreal world.
    CHECK(close(plain(unreal_position<FVector>(frame, old_position - shift.translation)),
                plain(location), 1e-6));
    CHECK(close(plain(unreal_velocity<FVector>(frame, old_velocity - shift.velocity)),
                plain(speed), 1e-8));
}

TEST_CASE("Unreal moving its world origin changes nothing inside flightweave") {
    WorldFrame frame{{100, 200, 300}, {1, 0, 0}, 9};
    const FVector location(123456, -7890, 4242);
    const Vec3 before = position(frame, location);

    // UWorld::SetNewWorldOrigin: every world position changes by the same offset.
    const FVector offset(-2000000, 500000, 0);
    world_origin_shifted(frame, offset);
    CHECK(frame.revision == 9);
    CHECK(close(position(frame, location + offset), before, 1e-9));
    CHECK(close(velocity(frame, FVector(100, 0, 0)), {0, 0, 0}));
}
