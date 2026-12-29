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

// Truth state of one body, reference frame. The reference pilot only moves the first two.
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
};

struct PilotOutput {
    // m/s^2: (velocity after - velocity before) / dt, as realised.
    Vec3 acceleration{};
    // The demand exceeded what the body may do and was cut back.
    bool saturated = false;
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
};

// The function that says what an order means. flightweave::reference is the definition;
// tests may substitute reference_model() below.
using ReferenceFn =
    std::function<flightweave::Reference(const flightweave::Guidance&, double, double)>;

// An independent re-implementation of the timeline documented in flightweave/guidance.h and
// pilot.h, written from those comments alone. It lets the host run (and be tested) without
// the core, and it is the cross-check for flightweave::reference.
flightweave::Reference reference_model(const flightweave::Guidance& order,
                                       double coordination_dt, double seconds);

// Largest acceleration magnitude `ability` allows along unit direction `direction` for a
// body moving at `relative_velocity` with respect to its rest velocity: max_acceleration
// when not opposing the motion, otherwise the ellipse through max_braking; scaled by
// authority; the body-axis box is applied on top when has_axis_limits is set (identity
// attitude assumed by the reference host).
double attainable_acceleration(const flightweave::Ability& ability, Vec3 direction,
                               Vec3 relative_velocity);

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

private:
    ReferenceFn reference_;
    ReferencePilotOptions options_;
    // Reference position integrated since the order in force was received.
    bool tracking_ = false;
    flightweave::Tick tracked_tick_ = 0;
    Vec3 reference_position_{};
};

}  // namespace fwhost
