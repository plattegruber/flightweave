// The provided drone as a jetselect::Ship, read from fixtures/hardware.json.
//
// Body axes are those of the file: SI, right-handed, +Y forward, +Z toward the load. The
// body origin is the file's origin; the centre of mass is `com_m` from it and the inertia
// is about the centre of mass. (That reading reproduces the file's own expected cassette
// totals: 4 x 4500 kg at root z -7.32 + 0.12 m against 75 000 kg at the origin puts the
// combined centre at z = -1.39355 m, and the combined Ixx comes out at 5 743 206 kg m^2.)
//
// Every outlet becomes one jetselect thruster, in file order: continuous, fixed, zero
// minimum thrust (Acceptance C01). Outlets of role "main" are kept in the layout, so that
// thruster indices stay those of the file, but are Availability::Disabled: in independent
// flight the big engine is inhibited and jetselect is guaranteed to output zero for it.
#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "flightweave_host/json.h"
#include "jetselect/jetselect.h"

namespace fwjet {

struct Drone {
    // What jetselect is told.
    jetselect::Ship ship{};
    // What the physics integrates. The same as ship.body, unless a diagnostic run makes the
    // model wrong on purpose (with_true_mass_scaled).
    jetselect::MassProperties true_body{};
    std::vector<std::string> outlet_ids;  // parallel to ship.thrusters
    std::vector<char> is_main;            // parallel to ship.thrusters
    std::size_t trim_count = 0;
    std::size_t main_count = 0;
};

struct DroneLoad {
    bool ok = false;
    Drone drone;
    std::string error;
};

// Reads the "drone" object of the hardware.json layout. The result has passed
// jetselect::validate.
DroneLoad parse_drone(const fwhost::json::Value& root);
DroneLoad load_drone(const std::string& path);

// --- Variants for diagnostic runs and tests. None is the provided drone any more.
// Every outlet's thrust cap multiplied by `factor`. jetselect knows; whoever states the
// body's Ability to the library may not.
Drone with_thrust_scaled(Drone drone, double factor);
// The outlets that push the body along `side` (a body axis, unit) multiplied by `factor`: a body that
// brakes harder one way than another. Here too the Ability has to be stated to match.
Drone with_side_scaled(Drone drone, const jetselect::Vec3& side, double factor);
// The real mass and inertia multiplied by `factor`, while jetselect is still told the
// nominal ones: every force it computes moves the body 1 / factor as much as it expects.
Drone with_true_mass_scaled(Drone drone, double factor);

}  // namespace fwjet
