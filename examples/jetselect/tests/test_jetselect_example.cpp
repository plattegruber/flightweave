// The JetSelect example: the drone of fixtures/hardware.json as a jetselect::Ship, the
// rigid-body integration of nozzle forces, and the pilot that flies a flightweave order
// with them. Built only with FLIGHTWEAVE_BUILD_JETSELECT_EXAMPLE.

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include "flightweave_host/acceptance.h"
#include "flightweave_host/clearance.h"
#include "flightweave_host/coordinator.h"
#include "flightweave_host/json.h"
#include "flightweave_host/scenario.h"
#include "flightweave_host/simulator.h"
#include "flightweave_jetselect/drone.h"
#include "flightweave_jetselect/pilot.h"
#include "flightweave_jetselect/rigid_body.h"

using namespace fwhost;
using namespace fwjet;
namespace js = jetselect;
using Catch::Approx;
using flightweave::Guidance;
using flightweave::OrderKind;
using flightweave::length;

namespace {

constexpr double cdt = 0.05;      // coordination period
constexpr double h = 1.0 / 60.0;  // physics step

std::shared_ptr<const Drone> provided_drone() {
    DroneLoad loaded = load_drone(FLIGHTWEAVE_FIXTURE_DIR "/hardware.json");
    REQUIRE(loaded.ok);
    return std::make_shared<const Drone>(std::move(loaded.drone));
}

flightweave::Ability school_ability() {
    flightweave::Ability a;
    a.max_speed = 14.0;
    a.max_acceleration = 2.0;
    a.max_braking = 2.0;
    return a;
}

Guidance velocity_order(Vec3 velocity, Vec3 acceleration) {
    Guidance g;
    g.id = 1;
    g.kind = OrderKind::Velocity;
    g.velocity = velocity;
    g.acceleration = acceleration;
    g.commit_time = cdt;
    g.issued_tick = 10;
    g.valid_until_tick = 12;  // one period of commit, one of grace
    g.fallback_brake = 1.7;
    g.acceleration_cap = 1.8;
    g.speed_cap = 13.3;
    return g;
}

struct Flight {
    double peak_acceleration = 0;
    double peak_speed = 0;
    double peak_tracking_error = 0;
    int saturated_ticks = 0;
};

Flight fly(Pilot& pilot, const Guidance* order, BodyState& body, int steps, int first_step = 0) {
    Flight flight;
    for (int k = 0; k < steps; ++k) {
        PilotInput input;
        input.order = order;
        input.coordination_dt = cdt;
        input.seconds = (first_step + k) * h;
        input.dt = h;
        input.ability = school_ability();
        const Vec3 before = body.velocity;
        const PilotOutput out = pilot.advance(input, body);
        // The report is the realised change of velocity, nothing else.
        REQUIRE(length(out.acceleration - (body.velocity - before) * (1.0 / h)) < 1e-9);
        flight.peak_acceleration = std::max(flight.peak_acceleration, length(out.acceleration));
        flight.peak_speed = std::max(flight.peak_speed, length(body.velocity));
        flight.peak_tracking_error = std::max(flight.peak_tracking_error, out.tracking_error);
        if (out.saturated) ++flight.saturated_ticks;
    }
    return flight;
}

json::Value parsed(const char* text) {
    const json::ParseResult result = json::parse(text);
    REQUIRE(result.ok);
    return result.value;
}

}  // namespace

// --- The drone ---------------------------------------------------------------------------

TEST_CASE("jetselect example: hardware.json loads as the drone the brief describes",
          "[jetselect][drone]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const js::Ship& ship = drone->ship;
    CHECK(ship.body.mass == 4500.0);
    CHECK(ship.body.center_of_mass == js::Vec3{0, 0, 0.12});
    CHECK(ship.body.inertia == js::Mat3::diagonal(9545.6895, 8923.9995, 11474.502));
    CHECK(drone->true_body == ship.body);
    REQUIRE(ship.thrusters.size() == 17);
    CHECK(drone->trim_count == 16);
    CHECK(drone->main_count == 1);
    REQUIRE(drone->outlet_ids.size() == 17);
    REQUIRE(drone->is_main.size() == 17);

    // The big engine stays in the layout, so indices are those of the file, but inhibited.
    CHECK(drone->outlet_ids[16] == "Main_01");
    CHECK(drone->is_main[16] != 0);
    CHECK(ship.thrusters[16].availability == js::Availability::Disabled);
    CHECK(ship.thrusters[16].max_thrust == 120000.0);
    for (std::size_t i = 0; i < 16; ++i) {
        INFO("outlet " << drone->outlet_ids[i]);
        CHECK(drone->is_main[i] == 0);
        CHECK(ship.thrusters[i].availability == js::Availability::Nominal);
        CHECK(ship.thrusters[i].throttling == js::Throttling::Continuous);
        CHECK(ship.thrusters[i].min_thrust == 0.0);
        CHECK(ship.thrusters[i].gimbal == js::Gimbal::fixed());
    }
    CHECK(js::validate(ship).ok());

    // Six-axis control on the sixteen small jets alone, far above the scene's 2 m/s^2.
    const js::LayoutReport layout = js::analyze(ship);
    CHECK(layout.controllable_axes == 6);
    double weakest = flightweave::infinity;
    for (const js::AxisPair& axis : layout.linear_acceleration) {
        weakest = std::min({weakest, axis.positive, axis.negative});
    }
    CHECK(weakest == Approx(33800.0 / 4500.0).epsilon(1e-9));
}

TEST_CASE("jetselect example: a bad hardware file is an error, not a drone", "[jetselect][drone]") {
    CHECK_FALSE(parse_drone(parsed("{}")).ok);
    CHECK_FALSE(load_drone(FLIGHTWEAVE_FIXTURE_DIR "/no_such_file.json").ok);
    CHECK_FALSE(parse_drone(parsed(R"({"drone": {"mass_kg": 10, "com_m": [0, 0, 0],
        "inertia_diagonal_kg_m2": [1, 1, 1], "outlets": []}})")).ok);
    // A role nobody knows, an axis that is not a unit vector, a missing cap.
    const char* outlets[] = {
        R"({"id": "a", "role": "sail", "position_m": [0,0,0], "force_axis": [1,0,0], "max_N": 5})",
        R"({"id": "a", "role": "trim", "position_m": [0,0,0], "force_axis": [1,1,0], "max_N": 5})",
        R"({"id": "a", "role": "trim", "position_m": [0,0,0], "force_axis": [1,0,0]})",
    };
    for (const char* outlet : outlets) {
        const std::string file =
            std::string(R"({"drone": {"mass_kg": 10, "com_m": [0, 0, 0],
                "inertia_diagonal_kg_m2": [1, 1, 1], "outlets": [)") + outlet + "]}}";
        const DroneLoad loaded = parse_drone(parsed(file.c_str()));
        INFO(outlet);
        CHECK_FALSE(loaded.ok);
        CHECK_FALSE(loaded.error.empty());
    }
    // What jetselect itself refuses is refused here: a mass of zero.
    const DroneLoad massless = parse_drone(parsed(R"({"drone": {"mass_kg": 0, "com_m": [0, 0, 0],
        "inertia_diagonal_kg_m2": [1, 1, 1], "outlets": [{"id": "a", "role": "trim",
        "position_m": [0,0,0], "force_axis": [1,0,0], "max_N": 5}]}})"));
    CHECK_FALSE(massless.ok);
}

// --- Rigid-body integration --------------------------------------------------------------

TEST_CASE("jetselect example: a held attitude integrates as exact constant acceleration",
          "[jetselect][rigid]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    BodyState body;
    body.position = {3, -4, 5};
    body.velocity = {1, 10, -2};
    const BodyState start = body;
    const js::Wrench wrench{{4500.0 * 0.6, -4500.0 * 1.5, 4500.0 * 0.3}, {}};
    const Vec3 a{0.6, -1.5, 0.3};
    for (int k = 1; k <= 600; ++k) {
        integrate(body, drone->ship.body, wrench, h);
        const double t = k * h;
        REQUIRE(length(body.velocity - (start.velocity + a * t)) < 1e-11);
        REQUIRE(length(body.position - (start.position + start.velocity * t + a * (t * t / 2))) <
                1e-9);
    }
    CHECK(body.orientation == start.orientation);
    CHECK(length(body.angular_velocity) == 0.0);
}

TEST_CASE("jetselect example: a tumbling body keeps its momentum and its centre of mass line",
          "[jetselect][rigid]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const js::MassProperties& mass = drone->ship.body;
    BodyState body;
    body.position = {10, 20, 30};
    body.velocity = {0.5, -0.25, 1.0};
    body.orientation = from_js(js::Quat::from_axis_angle({1, 2, 3}, 0.7));
    body.angular_velocity = {0.8, -0.5, 0.3};  // a real tumble: 1 rad/s

    const auto center = [&](const BodyState& b) {
        return b.position + flightweave::rotate(b.orientation, from_js(mass.center_of_mass));
    };
    const auto center_velocity = [&](const BodyState& b) {
        return b.velocity + flightweave::cross(b.angular_velocity,
                                               flightweave::rotate(b.orientation,
                                                                   from_js(mass.center_of_mass)));
    };
    const auto momentum = [&](const BodyState& b) {
        const flightweave::Quat q = b.orientation;
        const Vec3 w_body = flightweave::rotate(flightweave::conjugate(q), b.angular_velocity);
        return flightweave::rotate(q, from_js(mass.inertia * to_js(w_body)));
    };
    const Vec3 c0 = center(body);
    const Vec3 vc = center_velocity(body);
    const Vec3 l0 = momentum(body);
    const double energy0 = flightweave::dot(body.angular_velocity, l0);
    const Vec3 arm0 = body.position - c0;

    for (int k = 1; k <= 1200; ++k) integrate(body, mass, {}, h);  // 20 s, no forces
    const double t = 1200 * h;
    // The centre of mass flies a straight line although the body origin circles it.
    CHECK(length(center(body) - (c0 + vc * t)) < 1e-9);
    CHECK(length(center_velocity(body) - vc) < 1e-12);
    CHECK(length((body.position - (c0 + vc * t)) - arm0) > 0.01);
    // Angular momentum (reference axes) and rotational energy are conserved.
    CHECK(length(momentum(body) - l0) < 1e-6 * length(l0));
    CHECK(flightweave::dot(body.angular_velocity, momentum(body)) ==
          Approx(energy0).epsilon(1e-8));
    const flightweave::Quat q = body.orientation;
    CHECK(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z == Approx(1.0).epsilon(1e-12));
}

TEST_CASE("jetselect example: a torque about a principal axis spins the body up at torque / I",
          "[jetselect][rigid]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const js::MassProperties& mass = drone->ship.body;
    BodyState body;
    const double torque = 500.0;
    for (int k = 0; k < 120; ++k) integrate(body, mass, {{}, {0, 0, torque}}, h);  // 2 s
    const double rate = torque / 11474.502 * 2.0;
    CHECK(body.angular_velocity.z == Approx(rate).epsilon(1e-10));
    CHECK(angle_between({}, body.orientation) == Approx(rate).epsilon(1e-9));  // 0.5 * a * t^2
    // The centre of mass, 0.12 m up the spin axis, stays where it was; so does the origin.
    CHECK(length(body.position) < 1e-12);
}

TEST_CASE("jetselect example: nozzle forces sum to a force and a torque about the centre of mass",
          "[jetselect][rigid]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const js::Ship& ship = drone->ship;
    js::StepResult result;
    for (std::size_t i = 0; i < ship.thrusters.size(); ++i) {
        js::ThrusterOutput output;
        if (i == 0) output.force = {0, 100, 0};  // Trim_01 at (-1.39, -1.75, 0.21)
        if (i == 4) output.force = {50, 0, 0};   // Trim_05 at (-1.918, -1.04, 0.21)
        REQUIRE(result.thrusters.push_back(output));
    }
    const js::Wrench wrench = sum_of_nozzle_forces(ship, result, ship.body.center_of_mass);
    CHECK(wrench.force == js::Vec3{50, 100, 0});
    // r x F about (0, 0, 0.12): (-1.39, -1.75, 0.09) x (0, 100, 0) + (-1.918, -1.04, 0.09) x (50, 0, 0)
    CHECK(wrench.torque.x == Approx(-0.09 * 100));
    CHECK(wrench.torque.y == Approx(0.09 * 50));
    CHECK(wrench.torque.z == Approx(-1.39 * 100 + 1.04 * 50));
}

// --- The pilot -----------------------------------------------------------------------------

TEST_CASE("jetselect example: a Velocity order is flown as its reference, within the cap",
          "[jetselect][pilot]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(drone, log);
    BodyState body;
    body.position = {1, 2, 3};
    body.velocity = {0.5, 4.0, -1.0};
    const BodyState start = body;
    const Vec3 a = Vec3{0.6, 1.5, -0.3} * (1.8 / length(Vec3{0.6, 1.5, -0.3}));
    const Guidance order = velocity_order(body.velocity, a);

    // The commit: three physics ticks at the ordered acceleration.
    const Flight commit = fly(pilot, &order, body, 3);
    CHECK(length(body.velocity - (start.velocity + a * cdt)) < 1e-12);
    CHECK(length(body.position - (start.position + start.velocity * cdt + a * (cdt * cdt / 2))) <
          1e-12);
    CHECK(commit.peak_acceleration == Approx(1.8).epsilon(1e-9));
    CHECK(commit.saturated_ticks == 0);
    CHECK(commit.peak_tracking_error < 1e-12);

    // Then it holds the velocity reached until the order runs out.
    const Vec3 reached = body.velocity;
    const Flight held = fly(pilot, &order, body, 3, 3);
    CHECK(length(body.velocity - reached) < 1e-12);
    CHECK(held.peak_acceleration < 1e-9);

    CHECK(log->ticks == 6);
    CHECK(log->steps == 6);  // one jetselect::step per physics tick
    CHECK(log->limiter_ticks == 0);
    CHECK(log->thruster_saturated_ticks == 0);
    CHECK(log->max_main_thrust == 0.0);
    CHECK(log->max_trim_throttle > 0.0);
    CHECK(log->max_attitude_error < 1e-12);
    CHECK(body.orientation.w == Approx(1.0).epsilon(1e-15));
}

TEST_CASE("jetselect example: an order that runs out is braked to its rest velocity",
          "[jetselect][pilot]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(drone, log);
    BodyState body;
    body.velocity = {3.0, 9.0, -2.0};
    Guidance order = velocity_order(body.velocity, {});
    order.rest_velocity = {0.0, 1.0, 0.0};
    const double excess = length(body.velocity - order.rest_velocity);

    // Nobody renews it: commit, grace, then the certified stop at fallback_brake.
    const int steps = static_cast<int>((2 * cdt + excess / order.fallback_brake) / h) + 30;
    const Flight flight = fly(pilot, &order, body, steps);
    CHECK(length(body.velocity - order.rest_velocity) < 1e-9);
    CHECK(flight.peak_acceleration <= order.fallback_brake * (1.0 + 1e-9));
    CHECK(flight.peak_acceleration == Approx(order.fallback_brake).epsilon(1e-9));
    CHECK(flight.peak_tracking_error < 1e-9);
    CHECK(log->limiter_ticks == 0);
    CHECK(log->max_main_thrust == 0.0);

    // A Stop order is that branch from second 0.
    JetSelectPilot stopper(drone);
    BodyState second;
    second.velocity = {0.0, 6.0, 0.0};
    Guidance stop = velocity_order(second.velocity, {});
    stop.kind = OrderKind::Stop;
    stop.commit_time = 0;
    const Flight stopping = fly(stopper, &stop, second, 60);
    CHECK(length(second.velocity - Vec3{0.0, 6.0 - 1.7, 0.0}) < 1e-9);
    CHECK(stopping.peak_acceleration == Approx(1.7).epsilon(1e-9));
}

// The setpoint of a body faster than Ability::max_speed used to be put on the speed limit in
// one tick (7 m/s of setpoint change in 1/60 s), and jetselect was asked for all of it.
TEST_CASE("jetselect example: speed above max_speed is braked off within the order's cap",
          "[jetselect][pilot]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(drone, log);
    BodyState body;
    body.velocity = {0.0, 16.0, 0.0};  // school_ability(): max_speed 14
    Guidance stop = velocity_order(body.velocity, {});
    stop.kind = OrderKind::Stop;
    stop.commit_time = 0;
    const Flight first = fly(pilot, &stop, body, 1);
    INFO("velocity after one step " << body.velocity.y << " m/s");
    CHECK(first.peak_acceleration <= stop.acceleration_cap * (1.0 + 1e-9));
    CHECK(first.saturated_ticks == 1);
    const Flight rest = fly(pilot, &stop, body, 59, 1);
    CHECK(rest.peak_acceleration <= stop.acceleration_cap * (1.0 + 1e-9));
    CHECK(body.velocity.y > 16.0 - 1.8 - 1e-9);
    CHECK(body.velocity.y < 16.0 - 1.7 + 1e-9);
    CHECK(log->thruster_saturated_ticks == 0);
}

TEST_CASE("jetselect example: what jetselect would do unshaped, and what the pilot asks instead",
          "[jetselect][pilot]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const js::Ship& ship = drone->ship;

    // The known fact: a jetselect goal has no acceleration limit. A velocity goal 5 m/s away
    // is taken with everything the trim jets have, far above the scene's 2 m/s^2.
    {
        BodyState body;
        js::Memory memory;
        js::VelocityGoal goal;
        goal.velocity = {0, 5, 0};
        goal.control_point = js::Vec3{};
        js::OrientationGoal keep;
        const js::Command command{js::Attitude::orientation(keep), js::Translation::velocity(goal)};
        double peak = 0;
        for (int k = 0; k < 120; ++k) {
            const js::StepResult result = js::step(ship, to_js(body), command, memory, h);
            memory = result.memory;
            const Vec3 before = body.velocity;
            integrate(body, ship.body, sum_of_nozzle_forces(ship, result, ship.body.center_of_mass),
                      h);
            peak = std::max(peak, length(body.velocity - before) / h);
        }
        CHECK(peak > 9.0);
    }

    // The same demand reaching the pilot as an order whose reference is 5 m/s away from the
    // realised velocity (a late or foreign order): the limiter shapes it to the cap, says so,
    // and the body gets there at 1.8 m/s^2.
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(drone, log);
    BodyState body;
    Guidance order = velocity_order({0, 5, 0}, {});
    order.valid_until_tick = order.issued_tick + 200;
    const Flight flight = fly(pilot, &order, body, 240);
    CHECK(flight.peak_acceleration == Approx(1.8).epsilon(1e-9));
    CHECK(flight.peak_acceleration <= 1.8 * (1.0 + 1e-9));
    CHECK(length(body.velocity - Vec3{0, 5, 0}) < 1e-9);
    CHECK(log->limiter_ticks > 0);
    CHECK(flight.saturated_ticks == static_cast<int>(log->limiter_ticks));
    CHECK(log->thruster_saturated_ticks == 0);
    CHECK(log->max_velocity_error < 1e-9);

    // Ability binds as well as the order's cap: with no cap in the order, 2 m/s^2.
    JetSelectPilot uncapped(drone);
    BodyState third;
    Guidance loose = order;
    loose.acceleration_cap = 0;
    const Flight free_flight = fly(uncapped, &loose, third, 60);
    CHECK(free_flight.peak_acceleration == Approx(2.0).epsilon(1e-9));
}

TEST_CASE("jetselect example: Hold closes on the point gently and stays there", "[jetselect][pilot]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(drone, log);
    BodyState body;
    body.position = {0.2, 0.3, -0.1};  // 0.37 m from the point, inside the arrival tolerance
    body.velocity = {0.02, -0.05, 0.0};
    Guidance order;
    order.id = 1;
    order.kind = OrderKind::Hold;
    order.target_position = {0, 0, 0};
    order.position_tolerance = 0.5;
    order.velocity_tolerance = 0.1;
    order.speed_cap = 13.3;
    order.acceleration_cap = 1.8;
    order.fallback_brake = 1.7;
    order.issued_tick = 0;

    double peak_acceleration = 0;
    double peak_speed_late = 0;
    for (int tick = 0; tick < 400; ++tick) {  // 20 s, a fresh Hold every coordination tick
        order.issued_tick = static_cast<flightweave::Tick>(tick);
        order.valid_until_tick = order.issued_tick + 2;
        const Flight flight = fly(pilot, &order, body, 3);
        peak_acceleration = std::max(peak_acceleration, flight.peak_acceleration);
        if (tick >= 40) peak_speed_late = std::max(peak_speed_late, flight.peak_speed);
    }
    CHECK(length(body.position) < 0.01);
    CHECK(length(body.velocity) < 0.005);
    CHECK(peak_acceleration <= 1.8 * (1.0 + 1e-9));
    // After the first two seconds the closing speed is what the pilot allows itself: half
    // the velocity tolerance, so station keeping cannot itself break the arrival condition.
    CHECK(peak_speed_late <= 0.05 * (1.0 + 1e-6));
    CHECK(log->max_station_error == Approx(length(Vec3{0.2, 0.3, -0.1})).epsilon(1e-9));
    CHECK(log->max_station_error_ratio < 1.5);
    CHECK(log->max_reference_error == 0.0);
    CHECK(log->thruster_saturated_ticks == 0);
    CHECK(log->max_main_thrust == 0.0);
}

TEST_CASE("jetselect example: Coast and no order ask for no force; None is not flown at all",
          "[jetselect][pilot]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(drone, log);
    BodyState body;
    body.velocity = {1, 10, -2};
    const Vec3 v = body.velocity;

    fly(pilot, nullptr, body, 6);
    CHECK(body.velocity == v);
    CHECK(log->steps == 6);  // attitude is still held, so jetselect is still asked

    Guidance coast = velocity_order(v, {});
    coast.kind = OrderKind::Coast;
    coast.commit_time = 0;
    fly(pilot, &coast, body, 6);
    CHECK(body.velocity == v);
    CHECK(log->steps == 12);
    CHECK(log->max_trim_throttle == 0.0);

    Guidance none;
    none.id = 1;
    none.kind = OrderKind::None;
    none.issued_tick = 11;
    const Vec3 before = body.position;
    fly(pilot, &none, body, 6);
    CHECK(log->steps == 12);  // no step on the library's behalf
    CHECK(log->idle_ticks == 6);
    CHECK(body.velocity == v);
    CHECK(length(body.position - (before + v * (6 * h))) < 1e-12);
}

TEST_CASE("jetselect example: thrusters that cannot deliver are reported as saturation",
          "[jetselect][pilot]") {
    // Caps cut to a twentieth: 0.38 to 0.66 m/s^2 along the body axes, under an order for 1.8.
    const std::shared_ptr<const Drone> weak =
        std::make_shared<const Drone>(with_thrust_scaled(*provided_drone(), 0.05));
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(weak, log);
    BodyState body;
    const Guidance order = velocity_order({}, {1.8, 0, 0});
    const Flight flight = fly(pilot, &order, body, 3);
    CHECK(flight.saturated_ticks == 3);
    CHECK(log->thruster_saturated_ticks == 3);
    CHECK(log->limiter_ticks == 0);
    CHECK(log->max_shortfall == Approx(1.8 - 0.05 * 33800.0 / 4500.0).epsilon(1e-6));
    // jetselect's own report would have missed the first tick, and never shows a fraction
    // below 1: it cut its request back to what the jets can do before allocating. That is
    // why the pilot compares for itself.
    CHECK(log->status[static_cast<std::size_t>(js::Status::Ok)] == 1);
    CHECK(log->status[static_cast<std::size_t>(js::Status::Saturated)] == 2);
    CHECK(log->min_force_fraction == Approx(1.0));
    // It did what the jets could, and reports that rather than what was asked.
    CHECK(flight.peak_acceleration == Approx(0.05 * 33800.0 / 4500.0).epsilon(1e-6));
    CHECK(log->max_velocity_error > 0.05);
    CHECK(log->max_main_thrust == 0.0);
}

TEST_CASE("jetselect example: a wrong mass shows as achieved acceleration, not as a velocity write",
          "[jetselect][pilot]") {
    // The real drone is a quarter heavier than jetselect is told.
    const std::shared_ptr<const Drone> heavy =
        std::make_shared<const Drone>(with_true_mass_scaled(*provided_drone(), 1.25));
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(heavy, log);
    BodyState body;
    const Guidance order = velocity_order({}, {0, 1.8, 0});
    const Flight flight = fly(pilot, &order, body, 3);
    // The first tick is pure feedforward: force for 4500 kg on 5625 kg. Afterwards
    // jetselect's own velocity loop adds a little for the lag.
    CHECK(flight.peak_acceleration > 1.8 / 1.25);
    CHECK(flight.peak_acceleration < 1.8);
    CHECK(body.velocity.y < 1.8 * cdt);
    CHECK(log->max_velocity_error > 0.0);
    CHECK(log->thruster_saturated_ticks == 0);
}

TEST_CASE("jetselect example: a spin it starts with is taken out and the order still flown",
          "[jetselect][pilot]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const auto log = std::make_shared<PilotLog>();
    JetSelectPilot pilot(drone, log);
    BodyState body;
    body.angular_velocity = {0.05, -0.03, 0.02};
    Guidance order = velocity_order({}, {0, 1.8, 0});
    double peak_acceleration = 0;
    double peak_tracking_error = 0;
    for (int tick = 0; tick < 200; ++tick) {  // 10 s: 5 s of ramp, 5 s of holding the velocity
        order.issued_tick = static_cast<flightweave::Tick>(tick);
        order.valid_until_tick = order.issued_tick + 2;
        order.velocity = body.velocity;  // each order starts from the realised velocity
        order.acceleration = tick < 100 ? Vec3{0, 1.8, 0} : Vec3{};
        const Flight flight = fly(pilot, &order, body, 3);
        peak_acceleration = std::max(peak_acceleration, flight.peak_acceleration);
        peak_tracking_error = std::max(peak_tracking_error, flight.peak_tracking_error);
    }
    // Back at the attitude it had on its first tick, at rest in rotation.
    CHECK(angle_between({}, body.orientation) < 1e-3);
    CHECK(length(body.angular_velocity) < 1e-4);
    // The body origin (0.12 m from the centre of mass) is what was steered.
    CHECK(body.velocity.y == Approx(9.0).epsilon(1e-3));
    CHECK(peak_tracking_error < 0.01);
    CHECK(peak_acceleration < 2.0);
    CHECK(log->max_main_thrust == 0.0);
    INFO("largest attitude excursion " << log->max_attitude_error << " rad");
    CHECK(log->max_attitude_error < 0.1);
}

TEST_CASE("jetselect example: a cloned pilot carries on bit for bit", "[jetselect][pilot]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    JetSelectPilot pilot(drone);
    BodyState body;
    body.angular_velocity = {0.01, 0.0, -0.02};  // so that solver memory matters
    const Guidance order = velocity_order({}, {0.9, 1.2, -0.6});
    fly(pilot, &order, body, 2);

    const std::unique_ptr<Pilot> copy = pilot.clone();
    BodyState other = body;
    fly(pilot, &order, body, 40, 2);
    fly(*copy, &order, other, 40, 2);
    CHECK(body.position == other.position);
    CHECK(body.velocity == other.velocity);
    CHECK(body.angular_velocity == other.angular_velocity);
    CHECK(body.orientation.w == other.orientation.w);
    CHECK(body.orientation.x == other.orientation.x);
    CHECK(pilot.memory() == static_cast<const JetSelectPilot&>(*copy).memory());
}

// --- Behind the reference host's seam ------------------------------------------------------

TEST_CASE("jetselect example: two JetSelect bodies fly the head-on case and replay from a save",
          "[jetselect][sim]") {
    const std::shared_ptr<const Drone> drone = provided_drone();
    const Scenario scenario = head_on_pair();
    std::vector<std::shared_ptr<PilotLog>> logs;
    SimOptions options;
    options.pilot_factory = [&](const AgentSpec&) {
        logs.push_back(std::make_shared<PilotLog>());
        return std::unique_ptr<Pilot>(std::make_unique<JetSelectPilot>(drone, logs.back()));
    };

    CoreCoordinator coordinator(scenario_config(scenario), scenario_limits(scenario));
    Simulator simulator(scenario, coordinator, options);
    REQUIRE(simulator.valid());
    simulator.run_until(6.0);
    const Checkpoint checkpoint = simulator.save();
    simulator.run();

    // The same checker and evaluation as any other run of the host.
    const Recording& recording = simulator.recording();
    const ClearanceReport clearance = check_clearance(scenario, recording);
    const Summary summary = evaluate(scenario, recording, clearance);
    for (const Failure& failure : summary.failures) {
        FAIL_CHECK("[" << failure.check << "] " << failure.detail);
    }
    CHECK(summary.arrived == 2);
    CHECK(clearance.overall.gap >= scenario.min_surface_gap);
    CHECK(summary.peak_acceleration <= 2.0 * (1.0 + 1e-6));
    REQUIRE(logs.size() == 2);
    for (const std::shared_ptr<PilotLog>& log : logs) {
        CHECK(log->steps == log->ticks);
        CHECK(log->max_main_thrust == 0.0);
        CHECK(log->thruster_saturated_ticks == 0);
        CHECK(log->max_reference_error < 1e-6);
        CHECK(log->max_attitude_error < 1e-9);
    }

    // Restored into a second host, pilots and their jetselect::Memory included.
    CoreCoordinator second(scenario_config(scenario), scenario_limits(scenario));
    Simulator restored(scenario, second, options);
    REQUIRE(restored.restore(checkpoint));
    restored.run();
    const Divergence divergence = first_divergence(recording, restored.recording());
    CHECK(divergence.compared > 100);
    CHECK_FALSE(divergence.diverged);
    CHECK(restored.state_hash() == simulator.state_hash());
}
