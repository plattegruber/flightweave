// The one place where Unreal units and flightweave units meet. Engine-free, so it is compiled
// and tested without Unreal (see unreal/tests). Works with any vector type that has X, Y, Z
// and any quaternion type that has X, Y, Z, W and a constructor taking them in that order,
// which is what FVector, FVector3f, FQuat and FQuat4f offer.
//
// SCALE. Unreal measures in cm and s; flightweave in m and s. Positions, velocities,
// accelerations and radii divide by 100 on the way in. Angular velocities are rad/s on both
// sides when read with the *InRadians accessors; never pass degrees.
//
// QUATERNION ORDER. FQuat stores and constructs X, Y, Z, W; flightweave::Quat is w, x, y, z.
// The four numbers are the same, only their order differs.
//
// HANDEDNESS. No axis is flipped, on purpose. Unreal draws its axes left-handed (X forward,
// Y right, Z up) and flightweave's documents say "right-handed", but handedness only says how
// three axes are drawn on screen. What both sides compute with is the same algebra:
//
//   cross product        (ay bz - az by, az bx - ax bz, ax by - ay bx)      FVector::operator^
//   rotating a vector    v + 2 w (q x v) + 2 q x (q x v)                    FQuat::RotateVector
//   composing rotations  the Hamilton product; a * b applies b first       FQuat::operator*
//   velocity at a point  v + w x r                                          Chaos
//
// so a component-for-component copy commutes with every one of them: converting a cross
// product gives the cross product of the converted vectors, converting a composed rotation
// gives the composition of the converted rotations, and converting a rotated vector gives the
// rotation of the converted vector. unreal/tests checks exactly that against stand-ins that
// spell out Unreal's formulas. A mirrored axis would break all three, and it would disagree
// with jetselect's Unreal plugin, which copies components the same way.
//
// What does NOT carry over is anything that names a turning sense in words or goes through
// Euler angles: FRotator, "clockwise", yaw signs. Stay with FVector and FQuat at this
// boundary.
//
// REFERENCE FRAME. flightweave wants one non-rotating frame per interaction region, which may
// translate with the fleet. WorldFrame below says where that frame's origin is in Unreal world
// space and how fast it moves; positions and velocities are taken relative to it. Changing
// the origin or the velocity is a rebase: rebased() returns the flightweave::FrameShift to
// hand to flightweave::rebase() together with the new frame, so cached positions move with
// the inputs. Unreal's own world-origin shift (UWorld::SetNewWorldOrigin) moves the world
// coordinates and the frame origin by the same amount; world_origin_shifted() follows it and
// nothing changes on the flightweave side.
#pragma once

#include <cmath>
#include <cstdint>

#include "flightweave/math.h"
#include "flightweave/memory.h"

namespace flightweave_unreal {

inline constexpr double cm_per_m = 100.0;

// cm to m. Also cm/s to m/s and cm/s^2 to m/s^2.
constexpr double metres(double cm) { return cm / cm_per_m; }
constexpr double centimetres(double m) { return m * cm_per_m; }

template <class Vector>
flightweave::Vec3 metres(const Vector& cm) {
    return {metres(static_cast<double>(cm.X)), metres(static_cast<double>(cm.Y)),
            metres(static_cast<double>(cm.Z))};
}
template <class Vector>
Vector centimetres(flightweave::Vec3 m) {
    return Vector(centimetres(m.x), centimetres(m.y), centimetres(m.z));
}

// For directions, angular velocities (rad/s) and anything else without a length in it.
template <class Vector>
flightweave::Vec3 plain(const Vector& v) {
    return {static_cast<double>(v.X), static_cast<double>(v.Y), static_cast<double>(v.Z)};
}
template <class Vector>
Vector plain(flightweave::Vec3 v) {
    return Vector(v.x, v.y, v.z);
}

// Chaos keeps rotations in single precision and a little off unit length; flightweave's
// validate() wants unit length to 1e-6. Restores it in double. A zero or non-finite
// quaternion is returned as it is, so that validation reports it instead of this boundary
// inventing an attitude.
inline flightweave::Quat unit(const flightweave::Quat& q) {
    const double n = std::sqrt(flightweave::norm_squared(q));
    return n > 0 && flightweave::is_finite(n)
               ? flightweave::Quat{q.w / n, q.x / n, q.y / n, q.z / n}
               : q;
}
// Body axes to world axes, as FQuat means it and as flightweave means it.
template <class Quaternion>
flightweave::Quat rotation(const Quaternion& q) {
    return unit({static_cast<double>(q.W), static_cast<double>(q.X), static_cast<double>(q.Y),
                 static_cast<double>(q.Z)});
}
template <class Quaternion>
Quaternion unreal_rotation(const flightweave::Quat& q) {
    return Quaternion(q.x, q.y, q.z, q.w);
}

// Where flightweave's reference frame is in Unreal world space, in metres along Unreal's
// world axes. The frame never rotates. If `velocity` is not zero the origin moves: keep
// `origin` current with advance() every time the clock moves, so that it is the origin at the
// instant of whatever is being converted.
struct WorldFrame {
    flightweave::Vec3 origin{};    // m, Unreal world position of the frame origin, now
    flightweave::Vec3 velocity{};  // m/s, Unreal world velocity of the frame
    std::uint32_t revision = 0;    // Clock::frame_revision
};

// The same frame `seconds` later. Not a rebase: positions in the frame are unaffected.
constexpr WorldFrame advance(const WorldFrame& frame, double seconds) {
    return {frame.origin + frame.velocity * seconds, frame.velocity, frame.revision};
}

// A new origin (m, Unreal world) and frame velocity (m/s). Replaces `frame`, with the next
// revision, and returns the shift for flightweave::rebase(). Do both between two steps.
inline flightweave::FrameShift rebased(WorldFrame& frame, flightweave::Vec3 new_origin,
                                       flightweave::Vec3 new_velocity) {
    const flightweave::FrameShift shift{new_origin - frame.origin, new_velocity - frame.velocity,
                                        frame.revision + 1};
    frame = {new_origin, new_velocity, shift.new_revision};
    return shift;
}

// Unreal moved its world origin: every world position, the frame origin included, changed by
// `offset` (cm, the amount ADDED to world positions; FCoreDelegates::PostWorldOriginOffset
// reports the old and new origin, and positions change by old - new). Positions in the frame
// stay what they were, so the revision is kept and flightweave is not told.
template <class Vector>
void world_origin_shifted(WorldFrame& frame, const Vector& offset) {
    frame.origin = frame.origin + metres(offset);
}

// Unreal world position (cm) to position in the frame (m), and back.
template <class Vector>
flightweave::Vec3 position(const WorldFrame& frame, const Vector& world) {
    return metres(world) - frame.origin;
}
template <class Vector>
Vector unreal_position(const WorldFrame& frame, flightweave::Vec3 p) {
    return centimetres<Vector>(p + frame.origin);
}
// Unreal world velocity (cm/s) to velocity in the frame (m/s), and back.
template <class Vector>
flightweave::Vec3 velocity(const WorldFrame& frame, const Vector& world) {
    return metres(world) - frame.velocity;
}
template <class Vector>
Vector unreal_velocity(const WorldFrame& frame, flightweave::Vec3 v) {
    return centimetres<Vector>(v + frame.velocity);
}
// Accelerations and offsets are differences: scale only (cm/s^2 to m/s^2 is metres()).

// Fills the four pose fields of anything that has them under flightweave's names: an Agent,
// a Contact, or a group's Frame track. `spin` is the world angular velocity in rad/s
// (GetPhysicsAngularVelocityInRadians), which is in reference axes already.
template <class Body, class Vector, class Quaternion, class Spin>
void set_pose(Body& body, const WorldFrame& frame, const Vector& world_location,
              const Vector& world_velocity, const Quaternion& world_rotation,
              const Spin& spin) {
    body.position = position(frame, world_location);
    body.velocity = velocity(frame, world_velocity);
    body.orientation = rotation(world_rotation);
    body.angular_velocity = plain(spin);
}

}  // namespace flightweave_unreal
