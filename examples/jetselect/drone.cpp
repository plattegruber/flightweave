#include "flightweave_jetselect/drone.h"

#include <cmath>

namespace fwjet {

namespace js = jetselect;
using fwhost::json::Value;

namespace {

bool read_vec3(const Value& value, js::Vec3& out) {
    if (!value.is_array() || value.size() != 3) return false;
    for (std::size_t i = 0; i < 3; ++i) {
        if (!value.at(i).is_number()) return false;
    }
    out = {value.at(0).as_number(), value.at(1).as_number(), value.at(2).as_number()};
    return js::is_finite(out);
}

}  // namespace

DroneLoad parse_drone(const Value& root) {
    DroneLoad result;
    const Value& drone = root["drone"];
    if (!drone.is_object()) {
        result.error = "no \"drone\" object";
        return result;
    }
    js::Ship& ship = result.drone.ship;
    ship.body.mass = drone["mass_kg"].as_number(0.0);
    js::Vec3 inertia;
    if (!read_vec3(drone["com_m"], ship.body.center_of_mass) ||
        !read_vec3(drone["inertia_diagonal_kg_m2"], inertia)) {
        result.error = "drone: com_m and inertia_diagonal_kg_m2 must be three numbers each";
        return result;
    }
    ship.body.inertia = js::Mat3::diagonal(inertia.x, inertia.y, inertia.z);

    const Value& outlets = drone["outlets"];
    if (!outlets.is_array() || outlets.size() == 0) {
        result.error = "drone: no outlets";
        return result;
    }
    for (std::size_t i = 0; i < outlets.size(); ++i) {
        const Value& outlet = outlets.at(i);
        const std::string id = outlet["id"].as_string();
        const std::string where = "outlet " + (id.empty() ? std::to_string(i) : id);
        js::Thruster thruster;
        js::Vec3 axis;
        if (!read_vec3(outlet["position_m"], thruster.position) ||
            !read_vec3(outlet["force_axis"], axis)) {
            result.error = where + ": position_m and force_axis must be three numbers each";
            return result;
        }
        thruster.direction = js::normalized(axis);
        if (std::abs(js::length(axis) - 1.0) > 1e-6) {
            result.error = where + ": force_axis is not a unit vector";
            return result;
        }
        if (!outlet["max_N"].is_number()) {
            result.error = where + ": max_N is missing";
            return result;
        }
        thruster.max_thrust = outlet["max_N"].as_number();
        thruster.min_thrust = 0.0;
        thruster.throttling = js::Throttling::Continuous;
        thruster.gimbal = js::Gimbal::fixed();
        thruster.exhaust_velocity = outlet["exhaust_velocity_mps"].as_number(0.0);
        const std::string role = outlet["role"].as_string();
        const bool main = role == "main";
        if (!main && role != "trim") {
            result.error = where + ": unknown role \"" + role + "\"";
            return result;
        }
        // The big engine is inhibited in independent flight.
        thruster.availability = main ? js::Availability::Disabled : js::Availability::Nominal;
        if (!ship.thrusters.push_back(thruster)) {
            result.error = "more outlets than JETSELECT_MAX_THRUSTERS";
            return result;
        }
        result.drone.outlet_ids.push_back(id);
        result.drone.is_main.push_back(main ? 1 : 0);
        ++(main ? result.drone.main_count : result.drone.trim_count);
    }

    const js::Validation validation = js::validate(ship);
    if (!validation.ok()) {
        const js::ProblemReport& first = validation.problems[0];
        result.error = std::string("jetselect rejects the drone: ") + js::describe(first.problem);
        if (first.thruster != js::not_a_thruster && first.thruster < result.drone.outlet_ids.size()) {
            result.error += " (" + result.drone.outlet_ids[first.thruster] + ")";
        }
        return result;
    }
    result.drone.true_body = ship.body;
    result.ok = true;
    return result;
}

DroneLoad load_drone(const std::string& path) {
    const fwhost::json::ParseResult parsed = fwhost::json::parse_file(path);
    if (!parsed.ok) {
        DroneLoad result;
        result.error = parsed.error;
        if (parsed.line > 0) {
            result.error += " at line " + std::to_string(parsed.line) + ", column " +
                            std::to_string(parsed.column);
        }
        return result;
    }
    return parse_drone(parsed.value);
}

Drone with_thrust_scaled(Drone drone, double factor) {
    for (js::Thruster& thruster : drone.ship.thrusters) thruster.max_thrust *= factor;
    return drone;
}

Drone with_side_scaled(Drone drone, const js::Vec3& side, double factor) {
    for (js::Thruster& thruster : drone.ship.thrusters) {
        if (js::dot(thruster.direction, side) > 0.9) thruster.max_thrust *= factor;
    }
    return drone;
}

Drone with_true_mass_scaled(Drone drone, double factor) {
    drone.true_body.mass *= factor;
    for (double& entry : drone.true_body.inertia.m) entry *= factor;
    return drone;
}

}  // namespace fwjet
