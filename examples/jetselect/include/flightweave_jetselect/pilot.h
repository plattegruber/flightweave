// The JetSelect pilot: fwhost::Pilot for a rigid body flown by jetselect::step.
//
// Once per physics tick, for one body:
//
//   1. read the reference motion of the order in force (flightweave::reference), at the
//      start and at the end of the tick;
//   2. shape it into a velocity setpoint that never changes faster than the order's
//      acceleration cap or the body's Ability allow (see SHAPING);
//   3. give jetselect one Command: the attitude the body started with as an explicit
//      Attitude::orientation goal, and a translation goal from the table below;
//   4. call jetselect::step once, with this body's own jetselect::Memory;
//   5. sum the returned nozzle forces into one force and one torque and integrate the rigid
//      body over the tick with them, exactly once (rigid_body.h);
//   6. report what was realised: (v1 - v0) / dt, saturation, tracking error.
//
// SATURATION is reported when the pilot's own limiter cut the demand, or when the jets did
// not deliver the feedforward. The second is the pilot's own comparison of the force that
// came back with the force it asked for; jetselect's Status::Saturated and force fraction
// are counted too but do not suffice (see pilot.cpp, and docs/design.md section 8).
//
// Nothing here writes a velocity. The body's state changes in integrate() only.
//
// ORDER KINDS (docs/design.md, section 8):
//
//   no order yet            Translation::free()
//   None                    jetselect::step is not called; the body drifts
//   Coast (thrust false)    Translation::free()
//   Velocity, Stop, expired Translation::match({velocity = setpoint now,
//                                              acceleration = its change over this tick})
//   Hold                    the same match, the setpoint being steered by a station-keeping
//                           loop on the point to keep (critically damped, closing speed
//                           bounded as in fwhost::ReferencePilot)
//   Approach (release B)    the same match and the same loop, on the position the order has for the
//                           BODY ORIGIN in every stage of its timeline. Where the host says where
//                           the socket is, on that (fwhost::follow_socket)
//
// Once a body turns, the control point given to jetselect is zero for every kind but Hold: the
// velocities of those orders are the body origin's, and the shoe of a turning body has another.
//
// ATTITUDE (release B). Until an order asks for an attitude the body keeps the one it started
// with. From then on Attitude::orientation is given a setpoint of its own: jetselect turns as fast
// as the jets can, so the setpoint moves toward the attitude of the order within
// a part of Ability::turn_rate and turn_acceleration (PilotOptions, fwhost::steer_turn), and goes along with its rate. Under an order without an attitude it comes
// to rest. Never Attitude::point or automatic, never Translation::go_to: the order says all six.
//
// control_point is always given (Guidance::control_point, body axes; zero is the body
// origin), because flightweave positions are body origins and jetselect would otherwise
// steer the centre of mass.
//
// SHAPING. jetselect goals carry no acceleration limit: a velocity error e is taken out at
// 9 e per second at 60 Hz, up to everything the thrusters have (7.5 to 13 m/s^2 for the
// drone of fixtures/hardware.json). The limit therefore lives in what the pilot asks for.
// The setpoint s starts at the realised velocity when an order is received and moves toward
// the reference by at most (limit * dt) per tick, where limit is the smaller of
// Guidance::acceleration_cap and what Ability allows along that direction; its speed
// relative to the order's rest velocity stays within Ability::max_speed (a setpoint that starts
// above it is brought down at that limit, not in one tick). jetselect is asked
// to have velocity s now and to change it by exactly the setpoint's change over the tick
// (the feedforward), so a body that is on its setpoint gets force = mass x that change and
// nothing from jetselect's own velocity loop. For a Velocity order the reference itself
// obeys the cap, so the setpoint IS the reference and the limiter does not act; when it
// does act, the tick is counted (PilotLog::limiter_ticks) and reported as saturated.
#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include "flightweave_host/pilot.h"
#include "flightweave_jetselect/drone.h"
#include "jetselect/jetselect.h"

namespace fwjet {

struct PilotOptions {
    // rad/s. Natural frequency of the station-keeping loop (Hold).
    double hold_frequency = 2.0;
    // The position term of a Hold closes at no more than this fraction of the order's
    // velocity tolerance (and never above its speed cap).
    double hold_closing_fraction = 0.5;
    // The attitude setpoint: how it is steered, and what part of the body's turn rate and turn
    // acceleration it uses. jetselect's own loop follows it and overshoots a step of the turn
    // acceleration by an eighth: from full one way to full the other way that is a quarter.
    fwhost::TurnOptions turn{};
    double turn_rate_fraction = 0.95;
    double turn_acceleration_fraction = 0.8;
};

inline constexpr std::size_t jetselect_status_count = 5;  // values of jetselect::Status

// What one pilot saw over a run. Written by the pilot, read by the runner; it takes no
// part in any decision, and it is not part of a pilot's state (a clone shares it).
struct PilotLog {
    std::uint64_t ticks = 0;       // physics ticks advanced
    std::uint64_t steps = 0;       // jetselect::step calls
    std::uint64_t idle_ticks = 0;  // OrderKind::None: no step, the body drifted
    std::array<std::uint64_t, jetselect_status_count> status{};  // by jetselect::Status
    // Ticks on which the jets did not deliver what was asked of them: a jet at its cap and
    // less force along the feedforward than the feedforward (the pilot's own test), or
    // jetselect's Status::Saturated or Underactuated, or a force or torque fraction below 1.
    std::uint64_t thruster_saturated_ticks = 0;
    // m/s^2. Largest part of a feedforward that the jets, at their caps, did not deliver.
    double max_shortfall = 0;
    // Ticks on which the pilot's own limiter cut the demand back.
    std::uint64_t limiter_ticks = 0;
    double min_force_fraction = 1.0;
    double min_torque_fraction = 1.0;
    // m/s. Largest distance between the realised velocity and the setpoint at the end of a
    // tick: what jetselect's tracking left over.
    double max_velocity_error = 0;
    // m. Largest distance of the body from the reference motion integrated since its order
    // was received (Velocity, Stop and expired orders): what Config::safety's
    // tracking_tolerance is about.
    double max_reference_error = 0;
    // m. Largest distance of the control point from the point to keep (Hold), and the
    // largest of those distances in units of the order's position tolerance. The library
    // certifies a holding agent within hold_allowance_factor position tolerances.
    double max_station_error = 0;
    double max_station_error_ratio = 0;
    // m. Largest distance of the body origin from the path of an Approach order.
    double max_approach_error = 0;
    // m/s^2. Largest feedforward asked of jetselect, and largest realised (v1 - v0) / dt.
    double max_commanded_acceleration = 0;
    double max_acceleration = 0;
    // N. Largest |achieved - requested| force of jetselect's own report.
    double max_force_error = 0;
    // rad, rad/s. Largest rotation away from the attitude to keep, or from its setpoint while an
    // order turns the body; largest angular speed.
    double max_attitude_error = 0;
    double max_angular_speed = 0;
    // N. Largest thrust of any outlet of role "main". Must stay zero: it is inhibited.
    double max_main_thrust = 0;
    // Largest throttle (thrust / max thrust) of any trim jet.
    double max_trim_throttle = 0;
    double impulse = 0;     // N s, thrust summed over outlets and ticks
    double propellant = 0;  // kg, from jetselect's propellant flow
    double step_seconds = 0;  // s of wall time spent inside jetselect::step
};

class JetSelectPilot final : public fwhost::Pilot {
public:
    // `drone` is shared and never changed. `log` may be null.
    explicit JetSelectPilot(std::shared_ptr<const Drone> drone,
                            std::shared_ptr<PilotLog> log = nullptr,
                            fwhost::ReferenceFn reference = flightweave::reference,
                            PilotOptions options = {});

    fwhost::PilotOutput advance(const fwhost::PilotInput& input, fwhost::BodyState& body) override;
    // Forgets the solver memory and both setpoints: they start from `body` again.
    void wake(const fwhost::BodyState& body) override;
    // A copy with the solver memory and the tracker state. It writes to the same log.
    std::unique_ptr<fwhost::Pilot> clone() const override;

    const jetselect::Memory& memory() const { return memory_; }

private:
    std::shared_ptr<const Drone> drone_;
    std::shared_ptr<PilotLog> log_;
    fwhost::ReferenceFn reference_;
    PilotOptions options_;

    // One per body, carried from tick to tick.
    jetselect::Memory memory_{};
    // The attitude to keep: the one the body had on its first tick, or, once `turning_`, a
    // setpoint that turns at `turn_rate_` (rad/s, reference axes).
    bool has_attitude_ = false;
    jetselect::Quat attitude_{};
    bool turning_ = false;
    flightweave::Vec3 turn_rate_{};
    // Tracker state for the order in force.
    bool tracking_ = false;
    flightweave::Tick tracked_tick_ = 0;
    flightweave::Vec3 setpoint_{};            // m/s, shaped velocity to have now
    flightweave::Vec3 reference_position_{};  // m, reference integrated since the order came
};

}  // namespace fwjet
