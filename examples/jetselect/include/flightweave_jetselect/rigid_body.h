// Rigid-body physics of the JetSelect example host: the only place a drone's position,
// velocity, orientation or angular velocity changes.
//
// integrate() advances one body by one physics tick under the nozzle forces jetselect
// returned for that tick. The forces are summed into one force and one torque about the
// centre of mass, both in body axes, and are held constant in body axes over the tick
// (the nozzles are fixed to the hull). They are applied exactly once.
//
// METHOD. The state (centre-of-mass position and velocity, orientation quaternion, angular
// velocity in body axes) is integrated with classical fourth-order Runge-Kutta steps over
// the tick, Euler's equations I w' = torque - w x I w included, and the quaternion is
// renormalised after each. One step per tick unless the body turns by more than 0.02 rad in
// it; then the tick is cut into equal substeps under the same wrench. This is the scheme of
// jetselect's own test simulator. With the attitude held, the force is constant in the
// reference frame as well, and the tick reduces to exact constant acceleration:
// x1 = x0 + v0 h + a h^2 / 2, v1 = v0 + a h. That is also the motion the swept clearance
// checker reconstructs between two recorded ticks (a cubic through both ends).
//
// fwhost::BodyState describes the BODY ORIGIN (flightweave positions are body origins);
// the centre of mass is `mass.center_of_mass` from it in body axes. The conversion both ways
// is p_com = p + R c and v_com = v + w x R c.
#pragma once

#include "flightweave_host/pilot.h"
#include "jetselect/jetselect.h"

namespace fwjet {

// Conversions between the two libraries' identical value types.
constexpr jetselect::Vec3 to_js(flightweave::Vec3 v) { return {v.x, v.y, v.z}; }
constexpr flightweave::Vec3 from_js(jetselect::Vec3 v) { return {v.x, v.y, v.z}; }
constexpr jetselect::Quat to_js(const flightweave::Quat& q) { return {q.w, q.x, q.y, q.z}; }
constexpr flightweave::Quat from_js(const jetselect::Quat& q) { return {q.w, q.x, q.y, q.z}; }

// The same instant as jetselect sees it (body origin, reference frame).
constexpr jetselect::BodyState to_js(const fwhost::BodyState& body) {
    return {to_js(body.position), to_js(body.orientation), to_js(body.velocity),
            to_js(body.angular_velocity)};
}

// Sum of the nozzle forces of one step: force, and torque about `center_of_mass`, in body
// axes. Each force acts at its thruster's position.
jetselect::Wrench sum_of_nozzle_forces(const jetselect::Ship& ship,
                                       const jetselect::StepResult& result,
                                       jetselect::Vec3 center_of_mass);

// Advances `body` by `dt` seconds under `wrench` (body axes, torque about the centre of
// mass). See METHOD above.
void integrate(fwhost::BodyState& body, const jetselect::MassProperties& mass,
               const jetselect::Wrench& wrench, double dt);

// rad. Angle of the rotation that takes orientation `a` to orientation `b`.
double angle_between(const flightweave::Quat& a, const flightweave::Quat& b);

}  // namespace fwjet
