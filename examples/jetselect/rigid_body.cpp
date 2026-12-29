#include "flightweave_jetselect/rigid_body.h"

#include <algorithm>
#include <cmath>

namespace fwjet {

namespace js = jetselect;

namespace {

js::Mat3 rotation_matrix(const js::Quat& q) {
    const double s = 2.0 / (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {{1 - s * (q.y * q.y + q.z * q.z), s * (q.x * q.y - q.w * q.z),
             s * (q.x * q.z + q.w * q.y), s * (q.x * q.y + q.w * q.z),
             1 - s * (q.x * q.x + q.z * q.z), s * (q.y * q.z - q.w * q.x),
             s * (q.x * q.z - q.w * q.y), s * (q.y * q.z + q.w * q.x),
             1 - s * (q.x * q.x + q.y * q.y)}};
}

js::Mat3 transposed(const js::Mat3& a) {
    return {{a.m[0], a.m[3], a.m[6], a.m[1], a.m[4], a.m[7], a.m[2], a.m[5], a.m[8]}};
}

js::Mat3 inverse(const js::Mat3& a) {
    const js::Vec3 r0{a.m[0], a.m[1], a.m[2]}, r1{a.m[3], a.m[4], a.m[5]}, r2{a.m[6], a.m[7], a.m[8]};
    const js::Vec3 c0 = js::cross(r1, r2), c1 = js::cross(r2, r0), c2 = js::cross(r0, r1);
    const double k = 1.0 / js::dot(r0, c0);
    return {{c0.x * k, c1.x * k, c2.x * k, c0.y * k, c1.y * k, c2.y * k, c0.z * k, c1.z * k,
             c2.z * k}};
}

js::Quat unit(const js::Quat& q) {
    const double n = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    return {q.w / n, q.x / n, q.y / n, q.z / n};
}

// Centre-of-mass position and velocity in the reference frame, angular velocity in BODY
// axes, orientation.
struct Motion {
    js::Vec3 x, v, w;
    js::Quat q;
};

Motion plus(const Motion& a, const Motion& rate, double h) {
    return {a.x + h * rate.x, a.v + h * rate.v, a.w + h * rate.w,
            {a.q.w + h * rate.q.w, a.q.x + h * rate.q.x, a.q.y + h * rate.q.y,
             a.q.z + h * rate.q.z}};
}

Motion rate_of(const Motion& s, const js::MassProperties& mass, const js::Mat3& inverse_inertia,
               const js::Wrench& wrench) {
    Motion d;
    d.x = s.v;
    d.v = rotation_matrix(s.q) * wrench.force * (1.0 / mass.mass);
    d.w = inverse_inertia * (wrench.torque - js::cross(s.w, mass.inertia * s.w));
    const js::Vec3 u{s.q.x, s.q.y, s.q.z};
    const js::Vec3 du = 0.5 * (s.q.w * s.w + js::cross(u, s.w));
    d.q = {-0.5 * js::dot(u, s.w), du.x, du.y, du.z};
    return d;
}

}  // namespace

js::Wrench sum_of_nozzle_forces(const js::Ship& ship, const js::StepResult& result,
                                js::Vec3 center_of_mass) {
    js::Wrench total;
    const std::size_t count = std::min(result.thrusters.size(), ship.thrusters.size());
    for (std::size_t i = 0; i < count; ++i) {
        const js::Vec3 force = result.thrusters[i].force;
        total.force = total.force + force;
        total.torque = total.torque +
                       js::cross(ship.thrusters[i].position - center_of_mass, force);
    }
    return total;
}

void integrate(fwhost::BodyState& body, const js::MassProperties& mass, const js::Wrench& wrench,
               double dt) {
    if (!(dt > 0.0) || !(mass.mass > 0.0)) return;
    const js::Quat q0 = unit(to_js(body.orientation));
    const js::Mat3 r0 = rotation_matrix(q0);
    const js::Vec3 w_ref = to_js(body.angular_velocity);
    const js::Vec3 arm0 = r0 * mass.center_of_mass;
    Motion s{to_js(body.position) + arm0, to_js(body.velocity) + js::cross(w_ref, arm0),
             transposed(r0) * w_ref, q0};

    const js::Mat3 inverse_inertia = inverse(mass.inertia);
    // Enough substeps to turn at most 0.02 rad in each (one, for a body that holds its
    // attitude). The wrench is the same in all of them: it is still applied once per tick.
    const double turn = (js::length(s.w) + js::length(inverse_inertia * wrench.torque) * dt) * dt;
    const int substeps = static_cast<int>(std::clamp(std::ceil(turn / 0.02), 1.0, 1e4));
    const double h = dt / substeps;
    for (int i = 0; i < substeps; ++i) {
        const Motion k1 = rate_of(s, mass, inverse_inertia, wrench);
        const Motion k2 = rate_of(plus(s, k1, h / 2), mass, inverse_inertia, wrench);
        const Motion k3 = rate_of(plus(s, k2, h / 2), mass, inverse_inertia, wrench);
        const Motion k4 = rate_of(plus(s, k3, h), mass, inverse_inertia, wrench);
        s = plus(plus(plus(plus(s, k1, h / 6), k2, h / 3), k3, h / 3), k4, h / 6);
        s.q = unit(s.q);
    }

    const js::Mat3 r1 = rotation_matrix(s.q);
    const js::Vec3 w1 = r1 * s.w;
    const js::Vec3 arm1 = r1 * mass.center_of_mass;
    body.position = from_js(s.x - arm1);
    body.velocity = from_js(s.v - js::cross(w1, arm1));
    body.orientation = from_js(s.q);
    body.angular_velocity = from_js(w1);
}

double angle_between(const flightweave::Quat& a, const flightweave::Quat& b) {
    const flightweave::Quat d = flightweave::conjugate(a) * b;
    const double vector = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    return 2.0 * std::atan2(vector, std::abs(d.w));
}

}  // namespace fwjet
