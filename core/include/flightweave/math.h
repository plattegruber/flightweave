// The small amount of maths that appears in the public API.
//
// Units are SI and angles are radians. Rotations follow the usual algebra: v = w x r for
// velocity at a point, Hamilton quaternions in the order w, x, y, z, active and right-handed.
// This is the convention of the fixtures and of jetselect.
//
// The library decides with + - * / and sqrt only, which IEEE 754 rounds exactly. There are no
// trigonometric functions anywhere in the decision path.
#pragma once

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

namespace flightweave {

// "No limit" for speeds and caps; never valid for a position, velocity or time step.
inline constexpr double infinity = std::numeric_limits<double>::infinity();

// True for anything but NaN and infinity. Reads the bits, so it still works in hosts that
// compile with fast-math.
constexpr bool is_finite(double value) {
    constexpr std::uint64_t exponent = 0x7FF0'0000'0000'0000ULL;
    return (std::bit_cast<std::uint64_t>(value) & exponent) != exponent;
}

struct Vec3 {
    double x = 0, y = 0, z = 0;

    constexpr bool operator==(const Vec3&) const = default;
};

constexpr Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
constexpr Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
constexpr Vec3 operator-(Vec3 a) { return {-a.x, -a.y, -a.z}; }
constexpr Vec3 operator*(Vec3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
constexpr Vec3 operator*(double s, Vec3 a) { return a * s; }
constexpr double dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
constexpr Vec3 cross(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
constexpr double length_squared(Vec3 a) { return dot(a, a); }
// sqrt of the sum of squares, not hypot: every platform rounds sqrt the same way.
inline double length(Vec3 a) { return std::sqrt(length_squared(a)); }
constexpr bool is_finite(Vec3 a) { return is_finite(a.x) && is_finite(a.y) && is_finite(a.z); }

// Unit vector along `a`, or zero if `a` has no direction.
inline Vec3 normalized(Vec3 a) {
    const double n = length(a);
    return n > 0 && is_finite(n) ? Vec3{a.x / n, a.y / n, a.z / n} : Vec3{};
}

// Rotation of a body: rotate(q, v) takes a vector from body axes to reference axes.
// Unit length is the caller's responsibility; validate() checks it to 1e-6.
struct Quat {
    double w = 1, x = 0, y = 0, z = 0;

    constexpr bool operator==(const Quat&) const = default;
};

// a * b applies b first, then a.
constexpr Quat operator*(const Quat& a, const Quat& b) {
    return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
// The opposite rotation, for a unit quaternion.
constexpr Quat conjugate(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }
// Body axes to reference axes when q is an orientation.
constexpr Vec3 rotate(const Quat& q, Vec3 v) {
    const Vec3 r{q.x, q.y, q.z};
    return v + 2.0 * cross(r, cross(r, v) + q.w * v);
}
constexpr bool is_finite(const Quat& q) {
    return is_finite(q.w) && is_finite(q.x) && is_finite(q.y) && is_finite(q.z);
}
constexpr double norm_squared(const Quat& q) {
    return q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
}
// Unit to within `tolerance` of length.
constexpr bool is_unit(const Quat& q, double tolerance = 1e-6) {
    const double excess = norm_squared(q) - 1.0;
    return is_finite(q) && excess <= 2.0 * tolerance && excess >= -2.0 * tolerance;
}

// Position and velocity of a point fixed to a body, the rule used for control points, slots
// and (in release B) sockets: p + R r and v + w x R r, with w in reference axes.
constexpr Vec3 point_position(Vec3 origin, const Quat& orientation, Vec3 local) {
    return origin + rotate(orientation, local);
}
constexpr Vec3 point_velocity(Vec3 velocity, const Quat& orientation, Vec3 angular_velocity,
                              Vec3 local) {
    return velocity + cross(angular_velocity, rotate(orientation, local));
}

}  // namespace flightweave
