// The pilot seam: what turns an order into motion, once per physics tick.
//
// THE SEAM. A Pilot owns the integration of its body. Each physics tick the simulator hands
// it the order in force and the body state, and the pilot ADVANCES THAT STATE BY ONE STEP
// with whatever physics it has, then reports what it actually achieved. The simulator never
// writes a position or a velocity itself; it only reads the state back, feeds it to the next
// snapshot, and checks afterwards that the trajectory is continuous and inside its limits.
//
// That is deliberate. The reference pilot below is a point mass with a bounded acceleration.
// A JetSelect pilot is a rigid body: it calls jetselect::step with a command derived from
// the same reference motion, applies the returned nozzle forces and torques to mass and
// inertia exactly once, integrates position, velocity, orientation and angular velocity, and
// reports (v1 - v0) / dt as the realised acceleration together with jetselect's saturation
// flag. Both fit advance(); neither lets the host "set" a velocity. Per-body solver memory
// (jetselect::Memory) lives in the Pilot object, which is why pilots are cloneable: a saved
// run restores its pilots along with everything else.
#pragma once

#include <functional>
#include <memory>

#include "flightweave/guidance.h"
#include "flightweave/math.h"
#include "flightweave/pilot.h"
#include "flightweave/snapshot.h"

namespace fwhost {

using flightweave::Vec3;

// Truth state of one body, reference frame. The reference pilot moves the first two, and the
// attitude only where a scene asks for it (ReferencePilotOptions::turns).
struct BodyState {
    Vec3 position{};                 // m, body origin
    Vec3 velocity{};                 // m/s
    flightweave::Quat orientation{};  // body axes to reference axes
    Vec3 angular_velocity{};         // rad/s, reference axes
};

struct PilotInput {
    // The order in force, or nullptr before the first order (the pilot coasts).
    const flightweave::Guidance* order = nullptr;
    double coordination_dt = 0;  // s, Clock::dt of the order
    double seconds = 0;          // s since the order was received, at the START of this step
    double dt = 0;               // s, the physics step to advance by
    flightweave::Ability ability{};  // the body's real limits; the pilot must stay inside
    // --- Release B.
    // The socket of an Approach order as the pilot itself sees it at the START of this step, if
    // it does: it then flies to where the socket is and not to where the order expected it
    // (follow_socket). nullptr: the order as it came.
    const flightweave::SocketTrack* socket = nullptr;
    // m/s^2, reference axes. What pushes the body and is nobody's order. The pilot does not know
    // it; the physics adds it.
    Vec3 push{};
};

struct PilotOutput {
    // m/s^2: (velocity after - velocity before) / dt, as realised.
    Vec3 acceleration{};
    // The demand exceeded what the body may do and was cut back.
    bool saturated = false;
    // m/s^2: by how much. A clamp that takes off a hair is `saturated` too.
    double shortfall = 0;
    // m/s: the reference velocity the pilot steered to at the end of the step (the body's
    // own velocity when there was nothing to track).
    Vec3 reference_velocity{};
    // m: distance between the body and the reference motion integrated from the moment the
    // order was received (for a Hold, between the control point and the point to keep).
    double tracking_error = 0;
};

class Pilot {
public:
    virtual ~Pilot() = default;
    // Advances `body` by input.dt and reports what happened.
    virtual PilotOutput advance(const PilotInput& input, BodyState& body) = 0;
    // A copy with all internal state, for save and restore.
    virtual std::unique_ptr<Pilot> clone() const = 0;
    // The reference origin moved: every position the pilot remembers becomes
    // position - translation (the convention of flightweave::FrameShift).
    virtual void rebase(Vec3 translation) { static_cast<void>(translation); }
    // The body was carried by somebody else, latched to another one, and is let go in state
    // `body`: whatever the pilot remembers of the time before is void.
    virtual void wake(const BodyState& body) { static_cast<void>(body); }
};

// The function that says what an order means. flightweave::reference is the definition;
// tests may substitute reference_model() below.
using ReferenceFn =
    std::function<flightweave::Reference(const flightweave::Guidance&, double, double)>;

// An independent re-implementation of the timeline documented in flightweave/guidance.h and
// pilot.h, written from those comments alone. It lets the host run (and be tested) without
// the core, and it is the cross-check for flightweave::reference. The stages of an Approach order
// are superposed (each acceleration contributes a * its time to the velocity and a * the time
// integral of that to the position) where the core walks them one after the other, and the
// attitude is turned with sin and cos where the core uses its series.
flightweave::Reference reference_model(const flightweave::Guidance& order,
                                       double coordination_dt, double seconds);

// The same for flightweave::reference_tracking: `reference`, the motion `order` stands for at
// `seconds`, moved to where the socket is seen `now`, by no more than the two tolerances of the
// order. Unchanged for every kind but Approach and after expiry.
flightweave::Reference follow_socket(const flightweave::Reference& reference,
                                     const flightweave::Guidance& order, double seconds,
                                     const flightweave::SocketTrack& now);

// Largest acceleration magnitude `ability` allows along unit direction `direction` for a
// body moving at `relative_velocity` with respect to its rest velocity: max_acceleration
// when not opposing the motion, otherwise the ellipse through max_braking; scaled by
// authority; the body-axis box is applied on top when has_axis_limits is set (identity
// attitude assumed by the reference host).
double attainable_acceleration(const flightweave::Ability& ability, Vec3 direction,
                               Vec3 relative_velocity);

// --- Attitude (release B) ----------------------------------------------------------------

// The rotation by |v| radians about v, and back: the shortest rotation vector, |v| <= pi, whose
// rotation takes attitude `from` to attitude `to`. Both in reference axes, exact (sin, cos, atan2).
flightweave::Quat rotation(Vec3 v);
Vec3 rotation_between(const flightweave::Quat& from, const flightweave::Quat& to);
// `orientation` after turning by `v`, unit length.
flightweave::Quat turned_by(const flightweave::Quat& orientation, Vec3 v);

struct TurnOptions {
    double gain = 1.5;            // 1/s, of the attitude error
    double brake_fraction = 0.7;  // of the turn acceleration, for the rate that can still be stopped
};

// The angular velocity a body has one step later when it steers to attitude `target` that itself
// turns at `target_rate`. With e the rotation still to be made, the wanted rate is
//
//     target_rate + unit(e) * min(gain |e|, sqrt(2 brake_fraction max_acceleration |e|))
//
// shortened, along e, until the WHOLE of it is within max_rate: a body that has 0.3 rad/s has them
// in all, also beside an owner that turns. The rate then moves toward the wanted one by at most
// max_acceleration * h. Over the step it changes evenly, so the attitude turns by the mean of the
// rates at its two ends.
Vec3 steer_turn(const flightweave::Quat& orientation, Vec3 rate, const flightweave::Quat& target,
                Vec3 target_rate, double max_rate, double max_acceleration, double h,
                const TurnOptions& options = {});

struct ReferencePilotOptions {
    // rad/s. Natural frequency of the critically damped station-keeping loop (Hold).
    double hold_frequency = 2.0;
    // The position term of a Hold closes at no more than this fraction of the order's
    // velocity tolerance (and never above its speed cap), so station-keeping cannot itself
    // break the arrival condition.
    double hold_closing_fraction = 0.5;
    // 1/s. Gain of the velocity loop; 0 (default) means 1/dt, a deadbeat loop that
    // reproduces a feasible reference exactly at every physics tick.
    double velocity_gain = 0.0;
    // Velocity orders by feed-forward, and a gain of 2 hold_frequency on the error instead of
    // velocity_gain: for a body whose thrust answers late, or whose orders come from measurements
    // that jump about. Always so with a thrust_lag.
    bool feed_forward = false;

    // --- Release B. Off, the attitude of the body is left alone, as release A does.
    // The body turns: to the attitude an order asks for (Reference::has_orientation), within
    // Ability::turn_rate and turn_acceleration; under an order without one it stops turning;
    // without an order and under OrderKind::None it goes on as it does. The body-axis box of
    // Ability is then taken at the attitude the body has.
    bool turns = false;
    TurnOptions turn{};
    // What is wrong with this body, and unknown to the library unless the scene declares it.
    double thrust_lag = 0;    // s, first order, demand to acceleration
    double thrust_gain = 1;   // what comes of a demand of 1
    double retreat_delay = 0;  // s: it begins the expiry branch of an Approach this much late, and
                               // flies on with the coast until then
    Vec3 attitude_bias{};     // rad, body axes: how far the attitude it steers to is off
};

// A point mass that tracks reference(order, coordination_dt, seconds).
//
//   Coast, None, no order   no force.
//   Velocity, Stop, expired acceleration = (reference velocity at the end of the step -
//                           velocity) * gain, the discrete critically damped (deadbeat)
//                           velocity loop.
//   Hold                    a_ref + 2 w (v_ref + sat(w/2 * position error) - v): critically
//                           damped at natural frequency w, with a bounded closing speed.
//                           Position and velocity are those of the control point,
//                           position + R * Guidance::control_point, which is what the point
//                           of a Hold is for; the pilot translates the body and leaves its
//                           attitude alone.
//   Approach                the same loop on the position the reference has in every stage of the
//                           timeline, for the BODY ORIGIN: the shoe is where the attitude puts
//                           it, and steering by it would make every attitude error a force. The
//                           closing speed is bounded by the tolerance alone, not by the speed cap.
//
// Whatever the loop asks for, the acceleration magnitude is clamped to what Ability allows
// in that direction (and to the order's acceleration_cap), and the speed relative to the
// order's rest velocity is never taken above Ability::max_speed. A body that is already
// above it (moved to a group on another frame, or started too fast) is braked toward that
// speed within the same clamp, never faster on the way, and reported as saturated until it
// is there. Velocity only ever changes through that acceleration.
class ReferencePilot final : public Pilot {
public:
    explicit ReferencePilot(ReferenceFn reference = flightweave::reference,
                            ReferencePilotOptions options = {});
    PilotOutput advance(const PilotInput& input, BodyState& body) override;
    std::unique_ptr<Pilot> clone() const override;
    void rebase(Vec3 translation) override {
        reference_position_ = reference_position_ - translation;
    }
    void wake(const BodyState& body) override;

private:
    ReferenceFn reference_;
    ReferencePilotOptions options_;
    // Reference position integrated since the order in force was received.
    bool tracking_ = false;
    flightweave::Tick tracked_tick_ = 0;
    Vec3 reference_position_{};
    Vec3 thrust_{};  // m/s^2, realised at the last step; only with a thrust_lag
};

}  // namespace fwhost
